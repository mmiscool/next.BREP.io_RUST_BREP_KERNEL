//! Rebuild a full spherical chart around a different polar axis, carrying
//! its material loops onto the same sphere and replacing only its own seam
//! and pole edges.

use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};

use crate::{AnalyticSurface, BrepSolid, FaceRecord, KernelRefusal, Vec3};

/// Retry a failed closed fillet on an inward through-bore. Check mode runs
/// the trial and reports its outcome while the caller keeps its old refusal.
pub(super) fn retry_inward(
    solid: &BrepSolid,
    first: &FaceRecord,
    second: &FaceRecord,
    edge_id: u64,
    radius: f64,
    build: impl FnOnce(&BrepSolid) -> Result<BrepSolid, KernelRefusal>,
) -> Option<BrepSolid> {
    use crate::env_read::Mode;
    let mode = crate::mode_switch!("BREP_FILLET_INWARD_SPHERE_CHART_RETRY", true);
    if mode == Mode::Off || !through_bore(solid, first, second, edge_id, radius) {
        return None;
    }

    let notes = crate::blend::blend_notes_mark();
    let reports = crate::blend::blend_approximations_mark();
    let candidate = away_from_cylinder(solid, first, second)
        .and_then(|charted| build(&charted).ok())
        .filter(|built| built.validate().is_empty());
    if mode == Mode::On && candidate.is_some() {
        return candidate;
    }
    crate::blend::blend_notes_truncate(notes);
    crate::blend::blend_approximations_truncate(reports);
    if mode == Mode::Check {
        eprintln!(
            "fillet.inward_sphere_chart_retry edge={edge_id} radius={radius} built={}",
            candidate.is_some(),
        );
    }
    None
}

fn through_bore(
    solid: &BrepSolid,
    first: &FaceRecord,
    second: &FaceRecord,
    edge_id: u64,
    fillet_radius: f64,
) -> bool {
    let [shell] = solid.shells.as_slice() else { return false };
    if shell.faces.len() != 2 {
        return false;
    }
    let (sphere, cylinder) = if matches!(first.surface.analytic(), Some(AnalyticSurface::Sphere { .. })) {
        (first, second)
    } else {
        (second, first)
    };
    let Some(AnalyticSurface::Sphere { frame, radius }) = sphere.surface.analytic() else { return false };
    let Some(AnalyticSurface::RuledRevolution { frame: rod, rho0, rho1, .. }) = cylinder.surface.analytic() else {
        return false;
    };
    if !sphere.same_sense || sphere.loops.len() != 3
        || ![radius, rho0, rho1, &fillet_radius].into_iter().all(|r| r.is_finite() && *r > 0.0)
        || (rho0 - rho1).abs() > 1e-10 * rho0
    {
        return false;
    }

    let Ok(d) = cylinder.surface.derivatives(0.5, 0.5, 1) else { return false };
    let offset = d[0][0].sub(rod.origin);
    let radial = offset.sub(rod.axis.scale(offset.dot(rod.axis)));
    let normal = d[1][0].cross(d[0][1]);
    let (Ok(radial), Ok(normal)) = (radial.normalized(), normal.normalized()) else { return false };
    let orientation = if cylinder.same_sense { 1.0 } else { -1.0 };
    if !(orientation * normal.dot(radial) < -1.0 + 1e-8) {
        return false;
    }

    // The rolling centre lies on the contracted sphere and expanded
    // cylinder. Keep both complete offset intersection loops separated
    // from the plane through the sphere centre normal to the bore axis.
    let offset = rod.origin.sub(frame.origin);
    let distance = offset.sub(rod.axis.scale(offset.dot(rod.axis))).length();
    if !(distance + rho0.max(*rho1) + 2.0 * fillet_radius < radius * (1.0 - 1e-9)) {
        return false;
    }

    // The rechart will also verify both rims are whole closed edges and
    // prove their carried pcurves before calling the builder.
    let mut shared = sphere.loops.iter().filter_map(|lp| {
        let [rim] = lp.coedges.as_slice() else { return None };
        cylinder.loops.iter().flat_map(|lp| &lp.coedges)
            .any(|coedge| coedge.edge_id == rim.edge_id)
            .then_some(rim.edge_id)
    });
    let (Some(a), Some(b), None) = (shared.next(), shared.next(), shared.next()) else { return false };
    a != b && [a, b].contains(&edge_id)
}

pub(super) fn away_from_cylinder(
    solid: &BrepSolid,
    first: &FaceRecord,
    second: &FaceRecord,
) -> Option<BrepSolid> {
    let (sphere, cylinder) = if matches!(first.surface.analytic(), Some(AnalyticSurface::Sphere { .. })) {
        (first, second)
    } else {
        (second, first)
    };
    let AnalyticSurface::Sphere { frame, radius } = sphere.surface.analytic()? else { return None };
    let AnalyticSurface::RuledRevolution { frame: rod, rho0, rho1, .. } = cylinder.surface.analytic()? else {
        return None;
    };
    if !sphere.same_sense || (rho0 - rho1).abs() > 1e-10 * rho0.abs() {
        return None;
    }
    let offset = rod.origin.sub(frame.origin);
    let radial = offset.sub(rod.axis.scale(offset.dot(rod.axis)));
    if radial.length() <= 1e-9 * radius {
        return None;
    }
    let axis = rod.axis.cross(radial).normalized().ok()?;
    if axis.dot(frame.axis).abs() >= 1.0 - 1e-10 {
        return None;
    }
    // Pass the carrier's centre and radius through unchanged. Recognition
    // recovers them from the new control net, where rotating the poles and
    // equator changes the rounding of the sums used to recover the centre.
    let mut chart = crate::make_sphere_brep_framed(frame.origin, *radius, axis, Some(radial.scale(-1.0))).ok()?;
    let target = chart.shells.first_mut()?.faces.first_mut()?;
    let analytic = target.surface.analytic()?;
    let AnalyticSurface::Sphere { frame: new_frame, radius: new_radius } = analytic else { return None };
    let scale = [frame.origin.x, frame.origin.y, frame.origin.z].into_iter().map(f64::abs).fold(*radius, f64::max);
    let roundoff = 16.0 * f64::EPSILON * scale;
    let shift = new_frame.origin.sub(frame.origin);
    if [shift.x, shift.y, shift.z, new_radius - radius].into_iter().any(|d| !d.is_finite() || d.abs() > roundoff) {
        return None;
    }
    let boundary_area = crate::blend::chain::signed_area(&target.loops.first()?.coedges).ok()?;
    let mut cut_edges = HashSet::default();
    let mut domain_cut = false;
    for source_loop in &sphere.loops {
        let mut carried = source_loop.clone();
        carried.coedges.retain(|coedge| {
            let shared = solid.shells.iter().flat_map(|shell| &shell.faces).any(|face| {
                face.id != sphere.id && face.loops.iter().flat_map(|lp| &lp.coedges).any(|c| c.edge_id == coedge.edge_id)
            });
            if !shared {
                cut_edges.insert(coedge.edge_id);
            }
            shared
        });
        if carried.coedges.is_empty() {
            if domain_cut || source_loop.coedges.len() != 4 {
                return None;
            }
            // This branch owns only a complete sphere chart rectangle. A
            // separate material boundary, for example a slit, must stand.
            for coedge in &source_loop.coedges {
                let [a, b] = coedge.pcurve.domain().ok()?;
                let first = coedge.pcurve.evaluate(a).ok()?;
                let last = coedge.pcurve.evaluate(b).ok()?;
                let on = |p: Vec3, i: usize, level: f64| ([p.x, p.y][i] - level).abs() <= 1e-9;
                if !(0..2).any(|i| [0.0, 1.0].into_iter().any(|level| {
                    on(first, i, level) && on(last, i, level)
                        && coedge.pcurve.evaluate(0.5 * (a + b)).is_ok_and(|mid| on(mid, i, level))
                })) {
                    return None;
                }
            }
            domain_cut = true;
            continue;
        }
        let [coedge] = carried.coedges.as_mut_slice() else { return None };
        if source_loop.coedges.len() != 1 {
            return None;
        }
        let edge = solid.edges.iter().find(|e| e.id == coedge.edge_id)?;
        let [a, b] = edge.curve.domain().ok()?;
        if edge.start_vertex_id != edge.end_vertex_id || edge.degenerate || [edge.t0, edge.t1] != [a, b] {
            return None;
        }
        let track = |fraction: f64| {
            let p = edge.curve.evaluate(a + (b - a) * fraction).ok()?;
            let foot = target.surface.analytic()?.project(&target.surface, p)?;
            Some([foot.u, foot.v])
        };
        let pcurve = crate::blend::chain::project_piece_pcurve_within_knot_retry(
            &edge.curve, &target.surface, false, false, Some(&track), &[],
        ).ok()?;
        // A hole must stay inside the new chart. Positive weights put the
        // whole chart curve inside the bounds of its control points.
        if !pcurve.control_points.iter().all(|p| p.w > 0.0 && p.point().is_ok_and(|p| {
            p.x > 1e-7 && p.x < 1.0 - 1e-7 && p.y > 1e-7 && p.y < 1.0 - 1e-7
        })) {
            return None;
        }
        let (miss, rail_offset, _, _) = crate::blend::track_fit::read_shipped_pcurve(
            &target.surface, &|t| edge.curve.evaluate(t), &pcurve, a, b,
        ).ok()?;
        if miss + rail_offset > crate::KernelTolerances::for_solid(solid, crate::tolerance::DEFAULT_MODEL).pcurve_consistency {
            return None;
        }
        coedge.pcurve = if coedge.forward { pcurve } else { pcurve.reversed().ok()? };
        // A material hole must remain the interior of this chart loop.
        // Its opposite winding from the chart boundary proves it has not
        // become the complementary spherical patch by moving the seam.
        let hole_area = crate::blend::chain::signed_area(&carried.coedges).ok()?;
        if hole_area * boundary_area >= -1e-10 {
            return None;
        }
        target.loops.push(carried);
    }
    if !domain_cut || target.loops.len() == 1 {
        return None;
    }
    let mut next_id = crate::blend::edge::fresh_id_source(solid);
    let mut vertices = HashMap::default();
    for vertex in &mut chart.vertices {
        let old = vertex.id;
        vertex.id = next_id();
        vertices.insert(old, vertex.id);
    }
    let mut edges = HashMap::default();
    for edge in &mut chart.edges {
        let old = edge.id;
        edge.start_vertex_id = *vertices.get(&edge.start_vertex_id)?;
        edge.end_vertex_id = *vertices.get(&edge.end_vertex_id)?;
        edge.id = next_id();
        edges.insert(old, edge.id);
    }
    let domain = target.loops.first_mut()?;
    domain.id = next_id();
    for coedge in &mut domain.coedges {
        coedge.edge_id = *edges.get(&coedge.edge_id)?;
        coedge.id = next_id();
    }
    target.id = sphere.id;
    target.name.clone_from(&sphere.name);
    let mut rebuilt = solid.clone();
    rebuilt.mass_properties_cache = Default::default();
    let old = rebuilt.shells.iter_mut().flat_map(|shell| &mut shell.faces).find(|f| f.id == sphere.id)?;
    *old = target.clone();
    rebuilt.edges.retain(|edge| !cut_edges.contains(&edge.id));
    rebuilt.edges.extend(chart.edges);
    rebuilt.vertices.extend(chart.vertices);
    super::super::prune_orphan_vertices(&mut rebuilt);
    rebuilt.validate().is_empty().then_some(rebuilt)
}

