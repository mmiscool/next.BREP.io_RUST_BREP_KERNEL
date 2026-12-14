//! Keep authoritative, independently corroborated STEP edge geometry, then
//! size bounded analytic charts for the edges the importer actually retained.
use super::*;

impl SolidBuilder<'_> {
    /// A trim on each incident carrier corroborates the declared 3D master.
    /// Unreadable, unmatched, or inconsistent representations fall through
    /// to the ordinary reconciliation against the derived trims.
    pub(super) fn corroborated_3d_master(
        &self,
        edge: &EdgeRecord,
        faces: &[PendingFace],
        tolerance: f64,
    ) -> bool {
        let Some(&curve_ref) = self.curve_ref_of_edge.get(&edge.id) else {
            return false;
        };
        let Some(curve) = self.resolver.get(curve_ref).ok()
            .and_then(|entity| entity.find("SURFACE_CURVE"))
        else {
            return false;
        };
        if !curve.get(3).is_some_and(|master| master.enum_is("CURVE_3D")) {
            return false;
        }
        let Some(trims) = curve.get(2).and_then(|value| value.as_list().ok()) else {
            return false;
        };
        let [first, second] = trims else { return false };
        let pcurve = |reference: &Value| self.resolver.pcurve_refs(reference.as_ref_id().ok()?);
        let (Some(first), Some(second)) = (pcurve(first), pcurve(second)) else {
            return false;
        };
        if first.0 == second.0 {
            return false;
        }
        let mut uses = faces.iter().filter_map(|face| {
            let count = face.bounds.iter().flat_map(|(loop_edges, _)| loop_edges)
                .filter(|&&(id, _)| id == edge.id)
                .take(2)
                .count();
            (count > 0).then_some((face, count))
        });
        let (Some((one, 1)), Some((two, 1)), None) = (uses.next(), uses.next(), uses.next()) else {
            return false;
        };
        let witnessed = |face: &PendingFace, (basis, trim)| {
            face.surface_ref == basis && self.resolver
                .master_trim_agrees(basis, trim, &face.surface, edge, tolerance) == Some(true)
        };
        if one.surface_ref == first.0 {
            witnessed(one, first) && witnessed(two, second)
        } else {
            witnessed(one, second) && witnessed(two, first)
        }
    }

    pub(super) fn cover_reconciled_trim_extents(&self, faces: &mut [PendingFace]) {
        if !switch!("BREP_STEP_RECONCILED_TRIM_EXTENT", false) {
            return;
        }
        let mut expanded = 0;
        for face in faces {
            let edges = face.bounds.iter().flat_map(|(loop_edges, _)| loop_edges)
                .filter(|(id, _)| self.reconciled_edges.contains(id))
                .map(|(id, _)| self.edge_record(*id));
            if let Some(surface) = extend_reconciled_chart(&face.surface, edges) {
                face.surface = surface;
                expanded += 1;
            }
        }
        if debug_flag!(live "BREP_DEBUG_STEP_RECONCILED_TRIMS") {
            eprintln!("step.reconciled_trims expanded_charts={expanded}");
        }
    }
}

fn extend_reconciled_chart<'a>(
    surface: &NurbsSurface,
    edges: impl Iterator<Item = &'a EdgeRecord>,
) -> Option<NurbsSurface> {
    let crate::AnalyticSurface::RuledRevolution { frame, rho0, rho1, height } =
        surface.analytic()? else { return None };
    // Set the chart along the existing axis and meridian. A pointed chart has
    // a singular end to keep fixed and continues through the usual pole path.
    if *height <= 0.0 || *rho0 <= 0.0 || *rho1 <= 0.0 {
        return None;
    }
    let placement = Frame { origin: frame.origin, x: frame.x_axis, y: frame.y_axis, z: frame.axis };
    let (base, new_height, start) = axial_trim_extent(&placement, *height, edges)?;
    if rho0 == rho1 {
        return build_cylinder(&placement, *rho0, base, new_height).ok();
    }
    let slope = (rho1 - rho0) / height;
    let bottom = rho0 + slope * start;
    let top = rho0 + slope * (start + new_height);
    if bottom <= 0.0 || top <= 0.0 {
        return None;
    }
    build_cone(&placement, base, bottom, top, new_height).ok()
}

/// Witness an active trim outside the axial chart, then extend across the
/// positive-weight control hull so the whole curve fits, including extrema
/// between the witnesses.
pub(super) fn axial_trim_extent<'a>(
    frame: &Frame,
    height: f64,
    edges: impl Iterator<Item = &'a EdgeRecord>,
) -> Option<(Vec3, f64, f64)> {
    let axial = |point: Vec3| point.sub(frame.origin).dot(frame.z);
    let mut low = 0.0_f64;
    let mut high = height;
    for edge in edges.filter(|edge| !edge.degenerate && edge.curve.control_points.len() > 2) {
        let hits_outside = edge.curve.knots.windows(2).any(|knots| {
            let start = knots[0].max(edge.t0);
            let end = knots[1].min(edge.t1);
            end > start && [start, (start + end) * 0.5, end].into_iter().any(|t| {
                edge.curve.evaluate(t).is_ok_and(|point| {
                    let z = axial(point);
                    z < -brep_geometry::tolerance::DEFAULT_MODEL
                        || z > height + brep_geometry::tolerance::DEFAULT_MODEL
                })
            })
        });
        if !hits_outside {
            continue;
        }
        let [first, last] = edge.curve.domain().ok()?;
        let mut active = edge.curve.clone();
        if edge.t0 > first + crate::curve::KNOT_IDENTITY_TOL {
            active = active.split(edge.t0).ok()?.1;
        }
        if edge.t1 < last - crate::curve::KNOT_IDENTITY_TOL {
            active = active.split(edge.t1).ok()?.0;
        }
        for control in &active.control_points {
            if control.w <= 0.0 {
                return None;
            }
            let z = axial(control.point().ok()?);
            low = low.min(z);
            high = high.max(z);
        }
    }
    if low == 0.0 && high == height {
        return None;
    }
    let extremes = [low, high].map(|z| frame.origin.add(frame.z.scale(z)));
    Some(axial_extent(frame, &extremes))
}
