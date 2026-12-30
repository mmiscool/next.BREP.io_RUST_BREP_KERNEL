use super::*;

/// Uniform sampling can step over a narrow axial extremum of a spline
/// trim. An unbounded STEP cylinder must cover those extrema before the
/// pcurve projection fixes any of the trim's coordinates to a chart end.
fn cover_cylindrical_trims<'a>(
    surface: &NurbsSurface,
    edges: impl Iterator<Item = &'a EdgeRecord>,
) -> Option<NurbsSurface> {
    let crate::AnalyticSurface::RuledRevolution { frame, rho0, rho1, height } =
        surface.analytic()? else { return None };
    if (rho0 - rho1).abs() > 1e-12 * rho0.abs().max(1.0) || *height <= 0.0 {
        return None;
    }
    let placement = Frame { origin: frame.origin, x: frame.x_axis, y: frame.y_axis, z: frame.axis };
    let (base, new_height, _) = super::reconciled_trims::axial_trim_extent(&placement, *height, edges)?;
    build_cylinder(&placement, *rho0, base, new_height).ok()
}

impl<'a> SolidBuilder<'a> {
    pub(super) fn fresh(&mut self) -> u64 {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    /// Append a vertex and record its id -> index. Vertices are only ever
    /// appended, so the index stays valid for the record's lifetime.
    pub(super) fn push_vertex(&mut self, vertex: VertexRecord) {
        self.vertex_index.insert(vertex.id, self.vertices.len());
        self.vertices.push(vertex);
    }

    /// Append an edge and record its id -> index.
    pub(super) fn push_edge(&mut self, edge: EdgeRecord) {
        self.edge_index.insert(edge.id, self.edges.len());
        self.edges.push(edge);
    }

    /// Rebuild the edge id -> index map from scratch. Called after the one place
    /// that shifts edge positions (`split_edge_at`'s in-place reassign + insert).
    pub(super) fn rebuild_edge_index(&mut self) {
        self.edge_index.clear();
        for (index, edge) in self.edges.iter().enumerate() {
            self.edge_index.insert(edge.id, index);
        }
    }

    fn vertex(&mut self, vertex_ref: usize) -> Result<u64, String> {
        if let Some(id) = self.vertex_of_ref.get(&vertex_ref) {
            return Ok(*id);
        }
        let entity = self.resolver.get(vertex_ref)?;
        let point_ref = entity
            .find("VERTEX_POINT")
            .and_then(|args| args.get(1))
            .ok_or("step_import: VERTEX_POINT missing geometry")?
            .as_ref_id()?;
        let point = self.resolver.point(point_ref)?;
        // Some writers emit ref-distinct duplicate VERTEX_POINTs at the same
        // location (across sub-shells and reused curves). Weld them: loops
        // chain by kernel vertex identity, so coordinate-equal duplicates
        // tear otherwise-closed loops apart at validation.
        let weld_tolerance = if brep_geometry::env_read::var("BREP_STEP_NO_WELD").is_ok() {
            -1.0
        } else {
            IMPORT_IDENTITY_TOLERANCE
        };
        if let Some(existing) = self
            .vertices
            .iter()
            .find(|vertex| vertex.point.sub(point).length() <= weld_tolerance)
        {
            let id = existing.id;
            self.vertex_of_ref.insert(vertex_ref, id);
            return Ok(id);
        }
        let id = self.fresh();
        self.push_vertex(VertexRecord { id, point });
        self.vertex_of_ref.insert(vertex_ref, id);
        Ok(id)
    }

    pub(super) fn edge(&mut self, edge_ref: usize) -> Result<u64, String> {
        if let Some(id) = self.edge_of_ref.get(&edge_ref) {
            return Ok(*id);
        }
        let entity = self.resolver.get(edge_ref)?;
        let args = entity
            .find("EDGE_CURVE")
            .ok_or_else(|| format!("step_import: #{edge_ref} is not an EDGE_CURVE"))?;
        let start_ref = arg(args, 1, "EDGE_CURVE")?.as_ref_id()?;
        let end_ref = arg(args, 2, "EDGE_CURVE")?.as_ref_id()?;
        let curve_ref = arg(args, 3, "EDGE_CURVE")?.as_ref_id()?;
        let same_sense = args.get(4).map(|value| !value.enum_is("F")).unwrap_or(true);

        let start_vertex_id = self.vertex(start_ref)?;
        let end_vertex_id = self.vertex(end_ref)?;
        // Curve trimming follows the raw STEP endpoint geometry. Vertex welding
        // is a separate topology repair and must not erase a real microscopic
        // arc between ref-distinct, coordinate-close VERTEX_POINTs.
        let p_start = self.resolver.step_vertex_point(start_ref)?;
        let p_end = self.resolver.step_vertex_point(end_ref)?;
        let curve = self.resolver.resolve_edge_curve(
            curve_ref,
            p_start,
            p_end,
            same_sense,
            start_ref == end_ref,
        )?;
        let written = curve;
        let curve = heal_imported_edge_endpoints(&written, p_start, p_end)?;
        let [t0, t1] = curve.domain()?;
        // A zero-length edge on one vertex is a POLE loop (e.g. a countersink
        // cone apex written as a real EDGE_CURVE instead of a VERTEX_LOOP —
        // boxy_with_diamsize). Every pole/rim path keys on `degenerate`;
        // leaving it false strands the wall with an unstitched point "rim"
        // and its triangulation sprays across the periodic domain.
        let degenerate = start_vertex_id == end_vertex_id && {
            let welded_point = self.vertex_point(start_vertex_id);
            let tolerance = IMPORT_IDENTITY_TOLERANCE;
            let mut collapsed = true;
            for index in 1..8 {
                let t = t0 + (t1 - t0) * index as f64 / 8.0;
                if curve.evaluate(t)?.sub(welded_point).length() > tolerance {
                    collapsed = false;
                    break;
                }
            }
            collapsed
        };
        let id = self.fresh();
        self.push_edge(EdgeRecord {
            id,
            curve,
            t0,
            t1,
            start_vertex_id,
            end_vertex_id,
            degenerate,
            name: None,
        });
        self.edge_of_ref.insert(edge_ref, id);
        self.curve_ref_of_edge.insert(id, curve_ref);
        self.edge_ref_of_edge.insert(id, edge_ref);
        if self.readings.is_some() {
            self.capture_written(id, Some(curve_ref), &written)?;
            let [w0, w1] = written.domain()?;
            let edge = self.edge_record(id);
            let moved = written.evaluate(w0)?.sub(edge.curve.evaluate(t0)?).length()
                + written.evaluate(w1)?.sub(edge.curve.evaluate(t1)?).length();
            if moved > 0.0 {
                self.capture_stage(id, || {
                    format!("endpoints healed onto the vertices ({moved:.3e})")
                });
            }
        }
        Ok(id)
    }

    /// Seat a vertex on its curves where the curves agree and only the vertex
    /// is off them. [`heal_imported_edge_endpoints`] moves a curve's end onto
    /// its vertex, but never an exact conic's (a rational quadratic would
    /// deform); a vertex that every incident conic misses by the same few
    /// microns (a tolerant vertex of a Parasolid sheet: two circles meeting
    /// within 1e-4 mm of each other, 0.011 mm from the vertex written between
    /// them) is moved to their common end instead. Taken only when at least
    /// one incident curve is such a conic, every incident end agrees with
    /// the others within [`crate::VERTEX_MATCH_FLOOR`], and the vertex moves
    /// no further than [`VENDOR_ENDPOINT_HEAL_CEILING`].
    pub(super) fn seat_vertices_on_conic_ends(&mut self) -> Result<(), String> {
        // Per vertex: every incident end, and each end's conic flag.
        let mut ends: HashMap<u64, Vec<(Vec3, bool)>> = HashMap::default();
        for edge in &self.edges {
            if edge.degenerate {
                continue;
            }
            let conic = edge.curve.degree == 2
                && edge.curve.control_points.iter().any(|control| (control.w - 1.0).abs() > 1e-12);
            for (vertex, t) in [(edge.start_vertex_id, edge.t0), (edge.end_vertex_id, edge.t1)] {
                ends.entry(vertex).or_default().push((edge.curve.evaluate(t)?, conic));
            }
        }
        let mean_of = |points: &mut dyn Iterator<Item = Vec3>| {
            let (sum, count) = points.fold((Vec3::new(0.0, 0.0, 0.0), 0usize), |(sum, count), point| (sum.add(point), count + 1));
            (count > 0).then(|| sum.scale(1.0 / count as f64))
        };
        let mut moves = Vec::new();
        // Vertices moved under the unstated-precision band, whose incident
        // non-conic curves are re-healed onto the new point below.
        let mut reseated: Vec<(u64, Vec3)> = Vec::new();
        // A degenerate edge collapses onto its vertex's written point and is
        // not re-healed, so a vertex carrying one is never reseated.
        let collapsed: std::collections::HashSet<u64> =
            self.edges.iter().filter(|edge| edge.degenerate).flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id]).collect();
        for vertex in &self.vertices {
            let Some(points) = ends.get(&vertex.id) else { continue };
            if !points.iter().any(|(_, conic)| *conic) {
                continue;
            }
            let Some(mean) = mean_of(&mut points.iter().map(|(point, _)| *point)) else { continue };
            let agree = points.iter().all(|(point, _)| point.sub(mean).length() <= crate::VERTEX_MATCH_FLOOR);
            let miss = mean.sub(vertex.point).length();
            if agree && miss > crate::VERTEX_MATCH_FLOOR && miss <= VENDOR_ENDPOINT_HEAL_CEILING {
                moves.push((vertex.id, mean, miss));
                continue;
            }
            // UNSTATED PRECISION (`Resolver::unstated_identity_band`): in a file
            // that states no usable precision, a vertex that misses its conics'
            // common end by more than the floor but within the model-size band
            // is seated on that end, the conics being exact and the rest of its
            // curves healable: every other incident end must lie within the band
            // of the vertex too, and is re-healed onto the seat below.
            // abc_00000196 (an Onshape file stating 1e-17 m) writes both ends of an
            // r 9.3 mm arc 8.17e-3 mm off the circle, between two lines that
            // meet it there.
            let conic_mean = mean_of(&mut points.iter().filter(|(_, conic)| *conic).map(|(point, _)| *point));
            let Some(conic_mean) = conic_mean else { continue };
            let conics_agree = points
                .iter()
                .filter(|(_, conic)| *conic)
                .all(|(point, _)| point.sub(conic_mean).length() <= crate::VERTEX_MATCH_FLOOR);
            let conic_miss = conic_mean.sub(vertex.point).length();
            if !conics_agree || conic_miss <= crate::VERTEX_MATCH_FLOOR {
                continue;
            }
            if collapsed.contains(&vertex.id) {
                continue;
            }
            let Some(band) = self.resolver.unstated_identity_band() else { continue };
            let others_near = points
                .iter()
                .filter(|(_, conic)| !*conic)
                .all(|(point, _)| point.sub(vertex.point).length() <= band);
            if conic_miss <= band && others_near {
                moves.push((vertex.id, conic_mean, conic_miss));
                reseated.push((vertex.id, vertex.point));
            }
        }
        for (id, point, miss) in moves {
            if let Some(vertex) = self.vertices.iter_mut().find(|vertex| vertex.id == id) {
                vertex.point = point;
            }
            if self.readings.is_some() {
                for edge_id in self.edges.iter().filter(|e| e.start_vertex_id == id || e.end_vertex_id == id).map(|e| e.id).collect::<Vec<_>>() {
                    self.capture_stage(edge_id, || format!("its vertex seated on the conic ends ({miss:.3e})"));
                }
            }
        }
        // Re-heal each reseated vertex's other curves onto the seat. The seat
        // stands only if every incident end then meets it within the floor;
        // a heal its own guards decline (a closed curve, a gap past half the
        // chord, a folding leg) undoes the seat and every curve it changed,
        // so the vertex is left as written for validation to judge.
        for (id, original) in reseated {
            let mut changed: Vec<(usize, NurbsCurve)> = Vec::new();
            for index in 0..self.edges.len() {
                let edge = &self.edges[index];
                if edge.degenerate || (edge.start_vertex_id != id && edge.end_vertex_id != id) {
                    continue;
                }
                let (start, end) = (self.vertex_point(edge.start_vertex_id), self.vertex_point(edge.end_vertex_id));
                let healed = heal_imported_edge_endpoints(&edge.curve, start, end)?;
                changed.push((index, std::mem::replace(&mut self.edges[index].curve, healed)));
            }
            let seat = self.vertex_point(id);
            let mut meets = true;
            for edge in self.edges.iter().filter(|edge| edge.start_vertex_id == id || edge.end_vertex_id == id) {
                for (vertex, t) in [(edge.start_vertex_id, edge.t0), (edge.end_vertex_id, edge.t1)] {
                    if vertex == id && edge.curve.evaluate(t)?.sub(seat).length() > crate::VERTEX_MATCH_FLOOR {
                        meets = false;
                    }
                }
            }
            if !meets {
                for (index, curve) in changed {
                    self.edges[index].curve = curve;
                }
                if let Some(vertex) = self.vertices.iter_mut().find(|vertex| vertex.id == id) {
                    vertex.point = original;
                }
            }
        }
        Ok(())
    }

    pub(super) fn edge_record(&self, edge_id: u64) -> &EdgeRecord {
        let index = *self.edge_index.get(&edge_id).expect("edge id must exist");
        &self.edges[index]
    }

    pub(super) fn vertex_point(&self, vertex_id: u64) -> Vec3 {
        let index = *self
            .vertex_index
            .get(&vertex_id)
            .expect("vertex id must exist");
        self.vertices[index].point
    }

    /// The tolerance (mm) the file gives vertex `vertex_id`, by the name the
    /// Parasolid translator writes on a tolerant vertex
    /// ([`crate::step_import::VERTEX_TOLERANCE_NAME`]); the loosest of the
    /// VERTEX_POINTs welded into it. `None` for any other vertex. Read only on
    /// a loop's refusal path, so the scan stays off every ordinary import.
    pub(super) fn stated_vertex_tolerance(&self, vertex_id: u64) -> Option<f64> {
        self.vertex_of_ref
            .iter()
            .filter(|(_, id)| **id == vertex_id)
            .filter_map(|(vertex_ref, _)| {
                let name = self.resolver.get(*vertex_ref).ok()?.find("VERTEX_POINT")?.first()?;
                let Value::Str(text) = name else { return None };
                text.strip_prefix(crate::step_import::VERTEX_TOLERANCE_NAME)?.trim().parse::<f64>().ok()
            })
            .filter(|tolerance| tolerance.is_finite() && *tolerance > 0.0)
            .reduce(f64::max)
    }

    /// A FACETED_BREP vertex reference (an entry of a POLY_LOOP): either a
    /// VERTEX_POINT or, per ISO 10303-42, a bare CARTESIAN_POINT. Welded by the
    /// entity id so every polygon sharing that point reuses one `VertexRecord`,
    /// which is what makes the faceted shell watertight.
    fn faceted_vertex(&mut self, point_ref: usize) -> Result<u64, String> {
        if let Some(id) = self.vertex_of_ref.get(&point_ref) {
            return Ok(*id);
        }
        let entity = self.resolver.get(point_ref)?;
        let point = if entity.has("VERTEX_POINT") {
            let geom = entity
                .find("VERTEX_POINT")
                .and_then(|args| args.get(1))
                .ok_or("step_import: VERTEX_POINT missing geometry")?
                .as_ref_id()?;
            self.resolver.point(geom)?
        } else if entity.has("CARTESIAN_POINT") {
            self.resolver.point(point_ref)?
        } else {
            return Err(format!(
                "step_import: POLY_LOOP entry #{point_ref} is not a VERTEX_POINT/CARTESIAN_POINT"
            ));
        };
        let id = self.fresh();
        self.push_vertex(VertexRecord { id, point });
        self.vertex_of_ref.insert(point_ref, id);
        Ok(id)
    }

    /// Get (or synthesize) the implicit straight edge between two welded polygon
    /// vertices, returning `(edge_id, forward)` where `forward` is true iff the
    /// stored edge runs `a -> b`. The first face to touch the pair defines the
    /// edge's direction; the neighbouring face, walking it the other way, reuses
    /// the same edge with `forward = false` — giving each edge exactly two
    /// opposite-sense coedges (the manifold shell the validator requires).
    pub(super) fn faceted_edge(&mut self, a: u64, b: u64) -> Result<(u64, bool), String> {
        let key = (a.min(b), a.max(b));
        if let Some(&edge_id) = self.edge_of_vertex_pair.get(&key) {
            let forward = self.edge_record(edge_id).start_vertex_id == a;
            return Ok((edge_id, forward));
        }
        let p_start = self.vertex_point(a);
        let p_end = self.vertex_point(b);
        let curve = make_line(p_start, p_end)?;
        let [t0, t1] = curve.domain()?;
        let id = self.fresh();
        self.push_edge(EdgeRecord {
            id,
            curve,
            t0,
            t1,
            start_vertex_id: a,
            end_vertex_id: b,
            degenerate: false,
            name: None,
        });
        self.edge_of_vertex_pair.insert(key, id);
        let line = self.edge_record(id).curve.clone();
        self.capture_written(id, None, &line)?;
        Ok((id, true))
    }

    /// Resolve a POLY_LOOP (an ordered CARTESIAN_POINT/VERTEX_POINT polygon whose
    /// edges are the implicit straight lines between consecutive points, closing
    /// pn -> p1) into ordered `(edge_id, forward)` coedge specs over welded,
    /// shared edges.
    fn faceted_loop_specs(&mut self, loop_ref: usize) -> Result<Vec<(u64, bool)>, String> {
        let entity = self.resolver.get(loop_ref)?;
        let point_refs = entity
            .find("POLY_LOOP")
            .and_then(|args| args.get(1))
            .ok_or("step_import: POLY_LOOP missing point list")?
            .as_list()?
            .to_vec();
        let mut vertices: Vec<u64> = Vec::with_capacity(point_refs.len());
        for value in &point_refs {
            let vertex_id = self.faceted_vertex(value.as_ref_id()?)?;
            // Drop consecutive duplicate points defensively (a repeated vertex
            // would otherwise make a zero-length edge).
            if vertices.last() != Some(&vertex_id) {
                vertices.push(vertex_id);
            }
        }
        // Close the ring: also drop a trailing point equal to the first.
        if vertices.len() > 1 && vertices.first() == vertices.last() {
            vertices.pop();
        }
        if vertices.len() < 3 {
            return Err(format!(
                "step_import: degenerate POLY_LOOP #{loop_ref} ({} distinct points)",
                vertices.len()
            ));
        }
        let count = vertices.len();
        let mut specs = Vec::with_capacity(count);
        for index in 0..count {
            let a = vertices[index];
            let b = vertices[(index + 1) % count];
            specs.push(self.faceted_edge(a, b)?);
        }
        Ok(specs)
    }

    /// Resolve an EDGE_LOOP or POLY_LOOP into ordered `(edge_id, forward)` coedge
    /// specs. POLY_LOOP (FACETED_BREP) polygons are handled by the faceted path
    /// (implicit straight edges, welded across faces); EDGE_LOOP uses the
    /// ORIENTED_EDGE/EDGE_CURVE topology.
    fn loop_specs(&mut self, loop_ref: usize) -> Result<Vec<(u64, bool)>, String> {
        let entity = self.resolver.get(loop_ref)?;
        if entity.has("POLY_LOOP") {
            return self.faceted_loop_specs(loop_ref);
        }
        // A VERTEX_LOOP is the STEP representation of a boundary collapsed to
        // one point (most commonly the apex of a cone).  The kernel models the
        // same topology as a single-use degenerate edge so it can retain a
        // pcurve and participate in the face's loop like synthesized pole
        // boundaries do.
        if let Some(args) = entity.find("VERTEX_LOOP") {
            let vertex_ref = args
                .get(1)
                .ok_or("step_import: VERTEX_LOOP missing loop vertex")?
                .as_ref_id()?;
            let vertex_id = self.vertex(vertex_ref)?;
            let point = self.vertex_point(vertex_id);
            let curve = make_line(point, point)?;
            let [t0, t1] = curve.domain()?;
            let edge_id = self.fresh();
            self.push_edge(EdgeRecord {
                id: edge_id,
                curve,
                t0,
                t1,
                start_vertex_id: vertex_id,
                end_vertex_id: vertex_id,
                degenerate: true,
                name: None,
            });
            return Ok(vec![(edge_id, true)]);
        }
        let oriented = entity
            .find("EDGE_LOOP")
            .and_then(|args| args.get(1))
            .ok_or_else(|| {
                format!("step_import: loop #{loop_ref} is not an EDGE_LOOP/POLY_LOOP/VERTEX_LOOP")
            })?
            .as_list()?;
        let mut specs = Vec::with_capacity(oriented.len());
        for value in oriented {
            let oe = self.resolver.get(value.as_ref_id()?)?;
            let args = oe
                .find("ORIENTED_EDGE")
                .ok_or("step_import: expected ORIENTED_EDGE")?;
            let edge_ref = arg(args, 3, "ORIENTED_EDGE")?.as_ref_id()?;
            let forward = !arg(args, 4, "ORIENTED_EDGE")?.enum_is("F");
            let edge_id = self.edge(edge_ref)?;
            specs.push((edge_id, forward));
        }
        Ok(specs)
    }

    /// Phase 1 of face construction: resolve the ADVANCED_FACE's carrier
    /// surface and its ordered coedge bounds, but defer pcurve/loop assembly.
    /// Deferring lets a global pre-pass (`relocate_periodic_rim_seams`) first
    /// re-seat full-cylinder rim circles onto the surface seam meridian —
    /// a mutation of shared edges/vertices that must happen before any face
    /// derives a pcurve from them (caps can precede their walls in the shell).
    pub(super) fn collect_face(&mut self, face_ref: usize) -> Result<PendingFace, String> {
        let entity = self.resolver.get(face_ref)?;
        // ADVANCED_FACE is a subtype of FACE_SURFACE with the identical instance
        // layout — (name, bounds, face_geometry, same_sense) — so both resolve
        // through the same coedge/surface path. SHELL_BASED_SURFACE_MODEL bodies
        // routinely carry plain FACE_SURFACE faces; any face whose bounds or
        // geometry aren't the shapes below still fails downstream (and is caught).
        let args = entity
            .find("ADVANCED_FACE")
            .or_else(|| entity.find("FACE_SURFACE"))
            .ok_or_else(|| {
                format!("step_import: #{face_ref} is not an ADVANCED_FACE/FACE_SURFACE")
            })?;
        let bound_refs = arg(args, 1, "face")?.as_list()?.to_vec();
        let surface_ref = arg(args, 2, "face")?.as_ref_id()?;
        let face_same_sense = !arg(args, 3, "face")?.enum_is("F");

        // Build the edge topology first so analytic surfaces (whose STEP form
        // is unbounded) can be sized from the face's actual edge geometry.
        let mut bounds: Vec<(Vec<(u64, bool)>, bool)> = Vec::new();
        let mut samples: Vec<Vec3> = Vec::new();
        for bound_value in &bound_refs {
            let bound_ref = bound_value.as_ref_id()?;
            let bound = self.resolver.get(bound_ref)?;
            let (bargs, outer) = if let Some(a) = bound.find("FACE_OUTER_BOUND") {
                (a, true)
            } else if let Some(a) = bound.find("FACE_BOUND") {
                (a, false)
            } else {
                return Err(format!(
                    "step_import: face bound #{bound_ref} is not FACE_(OUTER_)BOUND"
                ));
            };
            let loop_ref = arg(bargs, 1, "FACE_BOUND")?.as_ref_id()?;
            let orientation = !arg(bargs, 2, "FACE_BOUND")?.enum_is("F");
            let mut specs = self.loop_specs(loop_ref)?;
            if !orientation {
                specs.reverse();
                for spec in &mut specs {
                    spec.1 = !spec.1;
                }
            }
            for (edge_id, _) in &specs {
                let edge = self.edge_record(*edge_id);
                // Dense sampling: a rational conic's parameter is non-uniform
                // and a vendor spline can DIP sharply between stations (a
                // pocket-bottom arc's low point sags ~quadratically between
                // samples), so sparse sampling undersizes an analytic
                // surface's covering domain and projections clamp at the
                // domain edge. 128 spans keep the worst sag well inside the
                // axial-extent margin.
                for index in 0..=128 {
                    let t = edge.t0 + (edge.t1 - edge.t0) * index as f64 / 128.0;
                    if let Ok(point) = edge.curve.evaluate(t) {
                        samples.push(point);
                    }
                }
            }
            bounds.push((specs, outer));
        }
        bounds.sort_by_key(|(_, outer)| !*outer); // outer bound(s) first

        // A pole-to-pole great circle divides a sphere into two exactly equal
        // angular gaps. Geometry-only reseaming cannot distinguish them: the
        // historical largest-gap tie picked whichever half happened to sort
        // first, which can put the carrier seam INSIDE the authored material
        // and make every downstream region consumer select the complementary
        // hemisphere. In this exact, standards-unambiguous case derive the
        // excluded half from the oriented STEP boundary. Material is left of
        // the coedge traversal on the oriented face, so `tangent × normal`
        // points into the excluded hemisphere; seating the periodic seam there
        // makes the authored half one ordinary in-domain trim for tessellation,
        // mass properties, and point classification alike.
        let sphere_seam = match self.authored_sphere_seam(surface_ref, &bounds)? {
            Some(seam) => Some(seam),
            None => self.equal_gap_sphere_seam(surface_ref, &bounds, face_same_sense)?,
        };
        // A cap whose boundary circles a carrier pole, with no edge at the
        // pole, has no closed trim in the carrier's chart. Choose an axis whose
        // poles lie off the face instead.
        let sphere_axis = match sphere_seam {
            Some(_) => None,
            None => self.pole_free_sphere_axis(surface_ref, &bounds, face_same_sense)?,
        };
        let surface = self
            .resolver
            .surface_for_face(surface_ref, &samples, sphere_seam, sphere_axis)?;
        let surface = if switch!("BREP_STEP_CYLINDER_TRIM_EXTENT", true)
            && self.resolver.get(surface_ref)?.has("CYLINDRICAL_SURFACE")
        {
            let edges = bounds.iter().flat_map(|(specs, _)| specs.iter())
                .map(|(edge_id, _)| self.edge_record(*edge_id));
            cover_cylindrical_trims(&surface, edges).unwrap_or(surface)
        } else {
            surface
        };
        // Route a vendor v-periodic POLE-CAP surface of revolution (angle on v,
        // meridian on u, capped by a degenerate VERTEX_LOOP apex) through the
        // kernel's universal u-periodic convention so the rim/apex loops stitch
        // and the face integrates its polar cap (not the base-side complement).
        // Gated on the apex loop: a v-periodic BAND between two rims (no pole)
        // is already handled by the general seam paths, and re-seating its
        // shared rims here would perturb neighbour pcurves (ABC 00000010).
        let has_apex_loop = bounds
            .iter()
            .any(|(specs, _)| specs.len() == 1 && self.edge_record(specs[0].0).degenerate);
        let surface = if has_apex_loop {
            u_periodic_normalized(surface)?
        } else {
            surface
        };

        Ok(PendingFace {
            face_ref,
            surface,
            surface_ref,
            same_sense: face_same_sense,
            bounds,
        })
    }

    /// A supplied spherical SEAM_CURVE fixes the periodic cut. Moving that
    /// cut into a geometry-only largest angular gap turns its two coedges
    /// into an interior doubled meridian: the outer domain then has zero UV
    /// area and a sphere-minus-hole imports as the hole's complementary cap.
    /// Preserve the placement only when an opposed pair and both supplied
    /// branches name this sphere and the 3D edge actually rides its seam.
    fn authored_sphere_seam(
        &self,
        surface_ref: usize,
        bounds: &[(Vec<(u64, bool)>, bool)],
    ) -> Result<Option<Vec3>, String> {
        let entity = self.resolver.get(surface_ref)?;
        let Some(args) = entity.find("SPHERICAL_SURFACE") else {
            return Ok(None);
        };
        let frame = self.resolver.placement(arg(args, 1, "SPHERICAL_SURFACE")?.as_ref_id()?)?;
        let radius = self.resolver.length(arg(args, 2, "SPHERICAL_SURFACE")?.as_real()?.abs());
        let bar = (radius * 1e-7).max(1e-12);
        for (specs, _) in bounds {
            for &(edge_id, forward) in specs {
                if !specs.iter().any(|&(id, sense)| id == edge_id && sense != forward) {
                    continue;
                }
                let Some(&curve_ref) = self.curve_ref_of_edge.get(&edge_id) else {
                    continue;
                };
                if self.resolver.get(curve_ref)?.find("SEAM_CURVE").is_none()
                    || self
                        .resolver
                        .supplied_pcurves(curve_ref)
                        .iter()
                        .filter(|p| p.basis_ref == surface_ref)
                        .count()
                        != 2
                {
                    continue;
                }
                let edge = self.edge_record(edge_id);
                if edge.degenerate {
                    continue;
                }
                let mut on_seam = true;
                for i in 0..=16 {
                    let p = edge
                        .curve
                        .evaluate(edge.t0 + (edge.t1 - edge.t0) * i as f64 / 16.)?
                        .sub(frame.origin);
                    if p.dot(frame.y).abs() > bar
                        || p.dot(frame.x) < -bar
                        || (p.length() - radius).abs() > bar
                    {
                        on_seam = false;
                        break;
                    }
                }
                if on_seam {
                    return Ok(Some(frame.x));
                }
            }
        }
        Ok(None)
    }

    /// Preferred periodic seam for the sole ambiguous spherical trim: one
    /// oriented, closed great circle whose plane contains both carrier poles.
    /// All gates are geometric/topological; a partial small circle, multi-loop
    /// sphere, non-outer bound, off-sphere curve, or non-pole-to-pole circle
    /// retains the historical geometry-only reseaming unchanged.
    fn equal_gap_sphere_seam(
        &self,
        surface_ref: usize,
        bounds: &[(Vec<(u64, bool)>, bool)],
        face_same_sense: bool,
    ) -> Result<Option<Vec3>, String> {
        let entity = self.resolver.get(surface_ref)?;
        let Some(args) = entity.find("SPHERICAL_SURFACE") else {
            return Ok(None);
        };
        let frame = self.resolver.placement(arg(args, 1, "SPHERICAL_SURFACE")?.as_ref_id()?)?;
        // mm, like the sample geometry this seam derivation is compared with
        // (a raw native-unit radius here silently flipped the hemisphere pick
        // for metre-authored files once coordinates were converted).
        let radius = self.resolver.length(arg(args, 2, "SPHERICAL_SURFACE")?.as_real()?.abs());
        if radius <= 1e-12 || bounds.len() != 1 || !bounds[0].1 {
            return Ok(None);
        }
        if bounds[0].0.len() == 1 {
            let (edge_id, forward) = bounds[0].0[0];
            let edge = self.edge_record(edge_id);
            if !edge.degenerate && edge.start_vertex_id == edge.end_vertex_id {
                if let Some(seam) =
                    equal_gap_great_circle_seam(&frame, radius, edge, forward, face_same_sense)?
                {
                    return Ok(Some(seam));
                }
            }
        }
        let edges = bounds[0]
            .0
            .iter()
            .map(|(edge_id, forward)| (self.edge_record(*edge_id), *forward))
            .collect::<Vec<_>>();
        interior_pole_loop_seam(&frame, radius, &edges, face_same_sense)
    }

    /// See [`pole_free_axis`]. `None` for anything but a spherical carrier.
    fn pole_free_sphere_axis(
        &self,
        surface_ref: usize,
        bounds: &[(Vec<(u64, bool)>, bool)],
        face_same_sense: bool,
    ) -> Result<Option<Vec3>, String> {
        if brep_geometry::env_read::var("BREP_STEP_SPHERE_POLE_REFRAME").as_deref() == Ok("0") {
            return Ok(None);
        }
        let entity = self.resolver.get(surface_ref)?;
        let Some(args) = entity.find("SPHERICAL_SURFACE") else {
            return Ok(None);
        };
        let frame = self.resolver.placement(arg(args, 1, "SPHERICAL_SURFACE")?.as_ref_id()?)?;
        let loops = bounds
            .iter()
            .map(|(specs, _)| {
                specs
                    .iter()
                    .map(|(edge_id, forward)| (self.edge_record(*edge_id), *forward))
                    .collect::<Vec<_>>()
            })
            .collect::<Vec<_>>();
        Ok(pole_free_axis(&frame, &loops, face_same_sense))
    }

    /// Phase 2 of face construction: stitch full-cylinder rim loops and
    /// derive each loop's pcurves. Runs after `relocate_periodic_rim_seams`,
    /// so any misaligned rim circles have already been re-seated onto the seam
    /// and the (existing) aligned stitch path applies uniformly.
    pub(super) fn finish_face(&mut self, pending: PendingFace) -> Result<FaceRecord, String> {
        let _held = crate::pcurve::HeldPoleEnds::open(self.resolver.balls.holds(pending.face_ref));
        let PendingFace {
            face_ref,
            surface,
            surface_ref,
            same_sense,
            mut bounds,
        } = pending;

        // Many files represent a full cylinder wall as TWO separate full-circle
        // loops (top + bottom) with no seam ruling; the kernel needs ONE loop
        // with explicit seam edges. Stitch them before building pcurves.
        self.stitch_seam_circle_loops(&surface, face_ref, surface_ref, &mut bounds)?;

        let mut loops = Vec::with_capacity(bounds.len());
        let outer: Vec<bool> = bounds.iter().map(|(_, is_outer)| *is_outer).collect();
        for (specs, _) in bounds {
            let loop_record = self.build_loop(&surface, face_ref, surface_ref, &specs)?;
            loops.push(loop_record);
        }
        self.seat_fold_lens_loops(face_ref, &surface, same_sense, &outer, &mut loops)?;

        let id = self.fresh();
        self.capture_face(id, face_ref, surface_ref);
        self.face_refs.insert(id, (face_ref, surface_ref));
        let mut face = FaceRecord {
            id,
            surface,
            same_sense,
            loops,
            name: None,
        };
        if face.loops.len() == 1 {
            if let Some(turned) = self.seam_lune_turned(&face)? {
                face.loops[0] = turned;
            }
        }
        if let Some(outer) = face.loops.first() {
            let mut uses: HashMap<u64, usize> = HashMap::default();
            for coedge in &outer.coedges {
                *uses.entry(coedge.edge_id).or_default() += 1;
            }
            // Two point bounds carry no UV winding. Their synthetic meridian
            // pair must orient the full-domain outer boundary with the face;
            // otherwise real hole loops can add to it instead of subtracting.
            // This loop has no ordinary shared rim whose sense we could alter:
            // every non-pole edge is the doubled, face-local seam.
            let poles = outer
                .coedges
                .iter()
                .filter(|c| self.edge_record(c.edge_id).degenerate)
                .count();
            if poles >= 2
                && outer.coedges.iter().all(|c| {
                    self.edge_record(c.edge_id).degenerate || uses[&c.edge_id] == 2
                })
            {
                let mut outer_face = face.clone();
                outer_face.loops.truncate(1);
                let area = crate::parameter_space_area(&outer_face)?;
                if area != 0.0 && (area > 0.0) != same_sense {
                    let outer = &mut face.loops[0];
                    outer.coedges.reverse();
                    for coedge in &mut outer.coedges {
                        if !self.edge_record(coedge.edge_id).degenerate {
                            coedge.forward = !coedge.forward;
                        }
                        coedge.pcurve = coedge.pcurve.reversed()?;
                    }
                }
            }
        }
        Ok(face)
    }

    /// A lune between two meridians of a surface closed in one direction, one
    /// meridian on the seam, closes at both poles by bridges of half a period:
    /// the seam meridian's two copies (both domain ends) each close the loop,
    /// once round each half. The copy is then the one whose loop winds with
    /// the face (positive parameter area for a face along its surface), as a
    /// pole-only loop is oriented below. ABC 00006536 and 00006537, Ragnarok:
    /// half a spheroid on a spun surface, taken as the lower half (a pocket)
    /// where the part has the upper (a bump); 00006537 read 770,703 mm3 for
    /// the twin's 775,174, and both meshed the pocket.
    /// `None` unless the loop is exactly that and turning it fixes the winding.
    fn seam_lune_turned(&self, face: &FaceRecord) -> Result<Option<LoopRecord>, String> {
        let surface = &face.surface;
        let (closed_u, closed_v) = surface.closed_directions()?;
        if closed_u == closed_v {
            return Ok(None);
        }
        let axis = usize::from(closed_v);
        let [low, high] = if axis == 0 { surface.domain_u()? } else { surface.domain_v()? };
        let span = high - low;
        if span <= 1e-12 {
            return Ok(None);
        }
        let tol = 1e-6 * span;
        let along = |p: Vec3| if axis == 0 { p.x } else { p.y };
        let across = |p: Vec3| if axis == 0 { p.y } else { p.x };
        let lp = &face.loops[0];
        let mut uses: HashMap<u64, usize> = HashMap::default();
        for coedge in &lp.coedges {
            *uses.entry(coedge.edge_id).or_default() += 1;
        }
        let mut seam = None;
        let mut bridges = Vec::new();
        for (i, coedge) in lp.coedges.iter().enumerate() {
            let [t0, t1] = coedge.pcurve.domain()?;
            let (a, b) = (coedge.pcurve.evaluate(t0)?, coedge.pcurve.evaluate(t1)?);
            if self.edge_record(coedge.edge_id).degenerate {
                // A pole bridge along the closed direction, half a period long.
                if (across(a) - across(b)).abs() > tol || ((along(b) - along(a)).abs() - 0.5 * span).abs() > tol {
                    return Ok(None);
                }
                bridges.push(i);
                continue;
            }
            let (u_lo, u_hi, v_lo, v_hi) = pcurve_extent(&coedge.pcurve)?;
            let (lo, hi) = if axis == 0 { (u_lo, u_hi) } else { (v_lo, v_hi) };
            if uses[&coedge.edge_id] == 1 && hi - lo <= tol && ((lo - low).abs() <= tol || (hi - high).abs() <= tol) {
                if seam.is_some() {
                    return Ok(None);
                }
                seam = Some((i, if (lo - low).abs() <= tol { span } else { -span }));
            }
        }
        let Some((index, shift)) = seam else {
            return Ok(None);
        };
        if bridges.is_empty() {
            return Ok(None);
        }
        let area_of = |lp: &LoopRecord| -> Result<f64, String> {
            let mut one = face.clone();
            one.loops = vec![lp.clone()];
            crate::parameter_space_area(&one)
        };
        let area = area_of(lp)?;
        if area == 0.0 || (area > 0.0) == face.same_sense {
            return Ok(None);
        }
        let mut turned = lp.clone();
        let (du, dv) = if axis == 0 { (shift, 0.0) } else { (0.0, shift) };
        turned.coedges[index].pcurve = shift_pcurve(&turned.coedges[index].pcurve, du, dv)?;
        let n = turned.coedges.len();
        for &i in &bridges {
            let before = &turned.coedges[(i + n - 1) % n].pcurve;
            let after = &turned.coedges[(i + 1) % n].pcurve;
            let from = before.evaluate(before.domain()?[1])?;
            let to = after.evaluate(after.domain()?[0])?;
            if (across(from) - across(to)).abs() > tol {
                return Ok(None);
            }
            turned.coedges[i].pcurve = make_line(Vec3::new(from.x, from.y, 0.0), Vec3::new(to.x, to.y, 0.0))?;
        }
        let turned_area = area_of(&turned)?;
        Ok((turned_area != 0.0 && (turned_area > 0.0) == face.same_sense).then_some(turned))
    }
}

