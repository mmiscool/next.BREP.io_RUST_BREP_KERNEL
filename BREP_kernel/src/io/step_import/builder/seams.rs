use super::*;

pub(super) fn reconciliation_limit(scale: f64) -> f64 {
    brep_geometry::env_read::var("BREP_RECONCILE_MAX")
        .ok()
        .and_then(|s| s.parse::<f64>().ok())
        .unwrap_or(2e-3) * scale
}

/// The most spans a reconciled edge is given.
const MOST_RECONCILED_SPANS: usize = 1024;

/// The interpolant of a trim's image that rides the surface between its
/// stations too. A fixed 33 cut the corners of a trim with short spans: the
/// edge left the surface by more than the importer itself accepts, and the
/// body's own export was refused. The spans are halved until the interpolant
/// is within `bar` of the image halfway along each. The first and last do not
/// count: they carry the ends back to the vertices, which may stand off it.
fn reconciled_between_stations(
    surface: &NurbsSurface,
    trim: &NurbsCurve,
    forward: bool,
    mut points: Vec<Vec3>,
    mut parameters: Vec<f64>,
    bar: f64,
) -> Result<NurbsCurve, String> {
    let [p0, p1] = trim.domain()?;
    let (t0, t1) = (parameters[0], parameters[parameters.len() - 1]);
    let mut curve = crate::interpolate_curve(&points, 3, &parameters)?;
    while points.len() <= MOST_RECONCILED_SPANS / 2 + 1 {
        let spans = points.len() - 1;
        let mut worst = 0.0f64;
        let (mut finer, mut finer_parameters) = (vec![points[0]], vec![t0]);
        for index in 1..=spans {
            let t = 0.5 * (parameters[index - 1] + parameters[index]);
            let along = (t - t0) / (t1 - t0);
            let uv = trim.evaluate(p0 + (p1 - p0) * if forward { along } else { 1.0 - along })?;
            let image = surface.evaluate(uv.x, uv.y)?;
            if index > 1 && index < spans {
                worst = worst.max(curve.evaluate(t)?.sub(image).length());
            }
            finer.extend([image, points[index]]);
            finer_parameters.extend([t, parameters[index]]);
        }
        if worst <= bar {
            break;
        }
        (points, parameters) = (finer, finer_parameters);
        curve = crate::interpolate_curve(&points, 3, &parameters)?;
    }
    Ok(curve)
}

impl<'a> SolidBuilder<'a> {
    /// A face on a surface closed in BOTH directions (a whole torus) whose
    /// only bound is a VERTEX_LOOP becomes the torus our own primitive builds:
    /// the two iso circles through that vertex (the u = u0 tube circle and the
    /// v = v0 major circle) as seam edges, each used twice by one loop around
    /// the chart's rectangle. Read as written, the one degenerate edge left the
    /// face with V − E + F = 1, an impossible characteristic for a closed
    /// surface: ABC 00002089 has a whole ring torus (a one-face solid, radii
    /// 1.07 .. 2.33 from its centre) refused at validation. Only a vertex at a
    /// corner of the chart is handled (where the two seams cross); anything
    /// else is left as read.
    pub(super) fn close_vertex_loop_tori(&mut self, faces: &mut [PendingFace]) -> Result<(), String> {
        let mut replaced: Vec<u64> = Vec::new();
        for face in faces.iter_mut() {
            if face.bounds.len() != 1 || face.bounds[0].0.len() != 1 {
                continue;
            }
            let degenerate_id = face.bounds[0].0[0].0;
            let edge = self.edge_record(degenerate_id).clone();
            if !edge.degenerate || edge.start_vertex_id != edge.end_vertex_id {
                continue;
            }
            let surface = &face.surface;
            if surface.closed_directions()? != (true, true) {
                continue;
            }
            let [u0, _] = surface.domain_u()?;
            let [v0, _] = surface.domain_v()?;
            let point = self.vertex_point(edge.start_vertex_id);
            let corner = surface.evaluate(u0, v0)?;
            let band = 1e-6 * (1.0 + point.length());
            if corner.sub(point).length() > band {
                continue;
            }
            let tube = surface.iso_curve_u(u0)?;
            let major = surface.iso_curve_v(v0)?;
            let [tube_t0, tube_t1] = tube.domain()?;
            let [major_t0, major_t1] = major.domain()?;
            let (tube_id, major_id) = (self.fresh(), self.fresh());
            let vertex = edge.start_vertex_id;
            self.edges.push(EdgeRecord { id: major_id, curve: major, t0: major_t0, t1: major_t1, start_vertex_id: vertex, end_vertex_id: vertex, degenerate: false, name: None });
            self.edges.push(EdgeRecord { id: tube_id, curve: tube, t0: tube_t0, t1: tube_t1, start_vertex_id: vertex, end_vertex_id: vertex, degenerate: false, name: None });
            self.rebuild_edge_index();
            // Around the chart's rectangle from (u0, v0): along u on the major
            // circle, up v on the tube at u1, back along u, down v at u0.
            face.bounds[0].0 = vec![(major_id, true), (tube_id, true), (major_id, false), (tube_id, false)];
            replaced.push(degenerate_id);
        }
        // The vertex loops' degenerate edges, now bounding nothing.
        let still_used: std::collections::HashSet<u64> =
            faces.iter().flat_map(|face| &face.bounds).flat_map(|(specs, _)| specs.iter().map(|(id, _)| *id)).collect();
        let before = self.edges.len();
        self.edges.retain(|edge| !replaced.contains(&edge.id) || still_used.contains(&edge.id));
        if self.edges.len() != before {
            self.rebuild_edge_index();
        }
        Ok(())
    }

    /// A face whose only bound is a `VERTEX_LOOP`, on a spline surface closed
    /// one way round that runs from pole to pole the other way, is all of that
    /// surface (our own writer states a spheroid's skin so). It becomes the
    /// face the kernel builds: the seam meridian from pole to pole, run out and
    /// back. Only a vertex at one of the two poles is handled; anything else is
    /// left as read.
    pub(super) fn close_vertex_loops_between_poles(&mut self, faces: &mut [PendingFace]) -> Result<(), String> {
        for face in faces.iter_mut() {
            let [(specs, _)] = face.bounds.as_slice() else {
                continue;
            };
            let [(point_id, _)] = specs[..] else {
                continue;
            };
            let point = self.edge_record(point_id).clone();
            if !point.degenerate || point.start_vertex_id != point.end_vertex_id {
                continue;
            }
            let surface = &face.surface;
            let seam = match crate::step::whole_surface::closed_between_poles(surface)? {
                Some(true) => surface.iso_curve_u(surface.domain_u()?[0])?,
                Some(false) => surface.iso_curve_v(surface.domain_v()?[0])?,
                None => continue,
            };
            let [t0, t1] = seam.domain()?;
            let (first, last) = (seam.evaluate(t0)?, seam.evaluate(t1)?);
            let at = self.vertex_point(point.start_vertex_id);
            let band = 1e-6 * (1.0 + at.length());
            let near = |pole: Vec3| pole.sub(at).length() <= band;
            if near(first) == near(last) {
                continue;
            }
            let other = self.fresh();
            let (start, end) = if near(first) { (point.start_vertex_id, other) } else { (other, point.start_vertex_id) };
            self.push_vertex(VertexRecord { id: other, point: if near(first) { last } else { first } });
            let seam_id = self.fresh();
            self.push_edge(EdgeRecord { id: seam_id, curve: seam, t0, t1, start_vertex_id: start, end_vertex_id: end, degenerate: false, name: None });
            face.bounds[0].0 = vec![(seam_id, true), (seam_id, false)];
            self.edges.retain(|edge| edge.id != point_id);
            self.rebuild_edge_index();
        }
        Ok(())
    }

    /// A face on a ring torus whose every loop runs clockwise about the
    /// face's normal is the torus OUTSIDE those loops, not the patches inside
    /// them: material lies to the left of a bound, and on a surface closed
    /// both ways the left of a clockwise loop is everything else. Parasolid
    /// states such a face by its hole alone, and Onshape's STEP export adds a
    /// `VERTEX_LOOP` on the torus to say "all of it" (ABC 00000978: a closed
    /// spring's end ring, less the sliver where the coil runs into it; read
    /// as the sliver, the part came in at 59.9 mm³ for 339.4, its integral
    /// and its tessellation on opposite sides of the two faces).
    ///
    /// Such a face is given the bound our own writer gives a torus with a
    /// hole in it: the carrier's two seam circles, each run both ways, as its
    /// outer loop, the file's loops as the holes they are. The carrier is
    /// rebuilt with its seam round the axis in the middle of the widest
    /// stretch the holes leave free, and, where a hole runs across the outer
    /// equator (a ring is most often holed where it is joined to something:
    /// ABC 00004426, a ring through a pin), its tube started clear of the
    /// holes too.
    ///
    /// Left as read: a loop some bound calls the outer one (unless a
    /// `VERTEX_LOOP` says the whole torus), a loop that winds round the hole
    /// or the tube, a loop counter-clockwise about the normal (a patch), and
    /// holes that leave no stretch of either angle free.
    pub(super) fn bound_tori_outside_their_loops(&mut self, faces: &mut [PendingFace]) -> Result<(), String> {
        use std::f64::consts::{PI, TAU};
        // The middle of the widest stretch of the circle `angles` leave
        // free, and its width.
        fn widest_gap(mut angles: Vec<f64>) -> (f64, f64) {
            for angle in &mut angles {
                *angle = angle.rem_euclid(TAU);
            }
            angles.sort_by(f64::total_cmp);
            let mut best = (0.0, 0.0);
            for (index, &from) in angles.iter().enumerate() {
                let to = if index + 1 < angles.len() { angles[index + 1] } else { angles[0] + TAU };
                if to - from > best.1 {
                    best = (from + 0.5 * (to - from), to - from);
                }
            }
            best
        }
        let mut replaced: Vec<u64> = Vec::new();
        for face in faces.iter_mut() {
            let (placement, major, minor) = {
                let entity = self.resolver.get(face.surface_ref)?;
                let Some(args) = entity.find("TOROIDAL_SURFACE") else {
                    continue;
                };
                (self.resolver.placement(arg(args, 1, "TOROIDAL_SURFACE")?.as_ref_id()?)?, self.resolver.length(arg(args, 2, "TOROIDAL_SURFACE")?.as_real()?), self.resolver.length(arg(args, 3, "TOROIDAL_SURFACE")?.as_real()?))
            };
            if !(minor > 0.0 && major > minor * (1.0 + 1e-6)) {
                continue;
            }
            let is_point = |builder: &Self, specs: &[(u64, bool)]| specs.len() == 1 && builder.edge_record(specs[0].0).degenerate;
            let points: Vec<u64> = face.bounds.iter().filter(|(specs, _)| is_point(self, specs)).map(|(specs, _)| specs[0].0).collect();
            let loops: Vec<Vec<(u64, bool)>> = face.bounds.iter().filter(|(specs, _)| !is_point(self, specs)).map(|(specs, _)| specs.clone()).collect();
            if loops.is_empty() || (points.is_empty() && face.bounds.iter().any(|(_, outer)| *outer)) {
                continue;
            }
            // A point's two angles on the torus as the file places it: round
            // the axis, and round the tube from its outer equator.
            let angles = |point: Vec3| {
                let delta = point.sub(placement.origin);
                let height = delta.dot(placement.z);
                let radial = delta.sub(placement.z.scale(height));
                (radial.dot(placement.y).atan2(radial.dot(placement.x)), height.atan2(radial.length() - major))
            };
            let short_way = |step: f64| step - TAU * (step / TAU).round();
            let mut holes = true;
            let mut on_the_equator = false;
            let (mut all_u, mut all_v) = (Vec::new(), Vec::new());
            for specs in &loops {
                // The loop as it runs, unrolled in the two angles from its
                // first point, each step taken the short way.
                let mut unrolled: Vec<(f64, f64)> = Vec::new();
                for &(edge_id, forward) in specs {
                    let edge = self.edge_record(edge_id);
                    for index in 0..32 {
                        let fraction = index as f64 / 32.0;
                        let t = if forward { edge.t0 + (edge.t1 - edge.t0) * fraction } else { edge.t1 - (edge.t1 - edge.t0) * fraction };
                        let (u, v) = angles(edge.curve.evaluate(t)?);
                        match unrolled.last().copied() {
                            None => unrolled.push((u, v)),
                            Some(last) => unrolled.push((last.0 + short_way(u - last.0), last.1 + short_way(v - last.1))),
                        }
                    }
                }
                let Some(&from) = unrolled.first() else {
                    holes = false;
                    break;
                };
                let last = unrolled[unrolled.len() - 1];
                let to = (last.0 + short_way(from.0 - last.0), last.1 + short_way(from.1 - last.1));
                unrolled.push(to);
                // Round neither the hole nor the tube.
                if (to.0 - from.0).abs() > PI || (to.1 - from.1).abs() > PI {
                    holes = false;
                    break;
                }
                let area = 0.5
                    * unrolled
                        .windows(2)
                        .map(|pair| (pair[0].0 - from.0) * (pair[1].1 - from.1) - (pair[1].0 - from.0) * (pair[0].1 - from.1))
                        .sum::<f64>();
                // The two angles turn counter-clockwise about the torus's own
                // normal, and so does a patch about the face's.
                if area.abs() < 1e-9 || (area > 0.0) == face.same_sense {
                    holes = false;
                    break;
                }
                // Whether the hole runs across the outer equator, where the
                // tube's angle starts (it may touch it).
                let (low, high) = unrolled.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), at| (low.min(at.1), high.max(at.1)));
                on_the_equator |= ((low + 1e-6) / TAU).ceil() <= ((high - 1e-6) / TAU).floor();
                all_u.extend(unrolled.iter().map(|at| at.0));
                all_v.extend(unrolled.iter().map(|at| at.1));
            }
            if !holes {
                continue;
            }
            let (seam_u, free_u) = widest_gap(all_u);
            let (seam_v, free_v) = widest_gap(all_v);
            if free_u < 1e-3 || free_v < 1e-3 {
                continue;
            }
            let x = placement.x.scale(seam_u.cos()).add(placement.y.scale(seam_u.sin()));
            let frame = Frame { origin: placement.origin, x, y: placement.z.cross(x).normalized()?, z: placement.z };
            // The tube's seam moves only for a hole across it: started
            // anywhere but its outer equator the carrier is no longer the
            // torus the kernel knows in closed form, only the same surface
            // as a revolution.
            let surface = build_torus_from(&frame, major, minor, if on_the_equator { seam_v } else { 0.0 })?;
            // Around the chart's rectangle from (u0, v0), as
            // `close_vertex_loop_tori` runs it; the other way for a face
            // that reverses its carrier.
            let ([u0, _], [v0, _]) = (surface.domain_u()?, surface.domain_v()?);
            let corner_point = surface.evaluate(u0, v0)?;
            let tube = surface.iso_curve_u(u0)?;
            let around = surface.iso_curve_v(v0)?;
            let [tube_t0, tube_t1] = tube.domain()?;
            let [around_t0, around_t1] = around.domain()?;
            let (corner, tube_id, around_id) = (self.fresh(), self.fresh(), self.fresh());
            self.push_vertex(VertexRecord { id: corner, point: corner_point });
            self.edges.push(EdgeRecord { id: around_id, curve: around, t0: around_t0, t1: around_t1, start_vertex_id: corner, end_vertex_id: corner, degenerate: false, name: None });
            self.edges.push(EdgeRecord { id: tube_id, curve: tube, t0: tube_t0, t1: tube_t1, start_vertex_id: corner, end_vertex_id: corner, degenerate: false, name: None });
            self.rebuild_edge_index();
            let mut outer = vec![(around_id, true), (tube_id, true), (around_id, false), (tube_id, false)];
            if !face.same_sense {
                outer.reverse();
                for member in &mut outer {
                    member.1 = !member.1;
                }
            }
            face.surface = surface;
            face.bounds = std::iter::once((outer, true)).chain(loops.into_iter().map(|specs| (specs, false))).collect();
            replaced.extend(points);
        }
        // The vertex loops that said "all of it": their point edges bound
        // nothing now.
        if !replaced.is_empty() {
            self.edges.retain(|edge| !replaced.contains(&edge.id));
            self.rebuild_edge_index();
        }
        Ok(())
    }

    /// Pre-pass over all faces: re-seat full-cylinder/cone rim circles onto
    /// the surface seam meridian.
    ///
    /// Many files represent a full periodic wall as TWO rim loops, each a single full
    /// CIRCLE edge with no seam ruling. When the two rim circles' seam vertices
    /// sit at DIFFERENT azimuths (e.g. 0° vs 180°), one circle crosses the
    /// surface u-seam and its loop cannot close in parameter space — the aligned
    /// `stitch_seam_circle_loops` cannot merge them, so the body fails to import.
    ///
    /// The fix (standard periodic-surface loop handling): split each off-seam
    /// rim circle at the seam meridian — equivalently, re-seat its start/end
    /// vertex onto the u=0 iso-meridian and rebuild the edge as the surface's
    /// v-iso circle through it. Because a full circle meets the seam half-plane
    /// exactly once, this "split" is a single edge whose coincident endpoints
    /// now lie on the seam. With both rims on the seam, the pair reduces to the
    /// already-working aligned case and `stitch_seam_circle_loops` merges it.
    ///
    /// Run as a global pre-pass (before any pcurve is derived) because a rim
    /// circle is shared with its planar cap, and caps can precede walls in the
    /// shell — re-seating in place mid-wall would leave the cap's pcurve stale.
    pub(super) fn relocate_periodic_rim_seams(&mut self, faces: &[PendingFace]) -> Result<(), String> {
        for face in faces {
            self.relocate_face_rim_seams(face)?;
        }
        Ok(())
    }

    /// Pre-pass over all faces: split any OPEN edge that CROSSES a periodic
    /// surface's seam (full rim circles are re-seated by the pass above).
    ///
    /// A point-by-point projected pcurve for a seam-crossing arc jumps the
    /// branch cut mid-span, so the fitted trim folds onto the wrong side of
    /// the domain and the loop cannot close (files carry such arcs freely —
    /// STEP does not require boundary edges to respect a carrier's seam).
    /// Splitting the EDGE at the seam meridian gives each piece a clean
    /// in-domain pcurve; the loop then closes across the seam through the
    /// existing periodic connection.
    ///
    /// The split is GLOBAL — the edge store and every face's bound specs —
    /// because the edge is shared with an adjacent face, which must reference
    /// the same two pieces or the shell's edge-use counts break.
    pub(super) fn split_seam_crossing_edges(&mut self, faces: &mut [PendingFace]) -> Result<(), String> {
        // With the file's edges kept whole at a seam, an edge through a pole
        // is still cut there (`pole_passage_parameter`). Within r of the pole:
        // 1e-7 of the model's size, or the band the file is read at.
        let pole_band = super::equator_tori::enabled().then(|| {
            let scale = 1.0 + solid_like_scale(&self.vertices);
            let read_at = self.resolver.unstated_identity_band().or_else(|| self.resolver.stated_precision_mm()).unwrap_or(0.0);
            (1e-7 * scale).max(IMPORT_IDENTITY_TOLERANCE).max(read_at.min(1e-4 * scale))
        });
        loop {
            let mut split = None;
            'search: for face in faces.iter() {
                let surface = &face.surface;
                let (closed_u, closed_v) = surface.closed_directions()?;
                if !closed_u && !closed_v {
                    continue;
                }
                for (specs, _) in &face.bounds {
                    for (edge_id, _) in specs {
                        let edge = self.edge_record(*edge_id);
                        // Anchored rim circles never cross (the relocation
                        // pre-pass seats them ON the seam), but a closed edge
                        // shared by TWO periodic walls whose seam meridians
                        // differ cannot be anchored for both — the un-anchored
                        // wall sees a mid-span crossing and the edge must split
                        // exactly like an open arc.
                        if edge.degenerate {
                            continue;
                        }
                        if let Some(band) = pole_band {
                            if let Some(t) = pole_passage_parameter(surface, edge, band)? {
                                split = Some((*edge_id, t));
                                break 'search;
                            }
                        }
                        if closed_u {
                            if let Some(t) = seam_crossing_parameter(surface, edge, true)? {
                                split = Some((*edge_id, t));
                                break 'search;
                            }
                        }
                        if closed_v {
                            if let Some(t) = seam_crossing_parameter(surface, edge, false)? {
                                split = Some((*edge_id, t));
                                break 'search;
                            }
                        }
                    }
                }
            }
            let Some((edge_id, t)) = split else {
                break;
            };
            self.split_edge_at(edge_id, t, faces)?;
        }
        Ok(())
    }

    /// Pre-pass over all faces: pull edges whose 3D curves have drifted OFF a
    /// carrier surface back onto it.
    ///
    /// Many files' SURFACE_CURVEs declare `.PCURVE_S1.` as the MASTER representation:
    /// the written 3D curve is an approximation within the writer's edge tolerance
    /// (near 1e-2 on real exports), while the true edge is the pcurve mapped
    /// through the surface. Our model keeps exact 3D edges, so re-derive the
    /// 3D curve by projecting it onto the surface it should ride. Endpoints
    /// stay EXACTLY at the existing vertices (vendor vertices are accurate;
    /// the drift is mid-span) so shared topology and loop chaining are
    /// untouched. A straight line whose projected locus collapses to a point
    /// on an affine carrier retains its authored curve when that point cannot
    /// reach its endpoints within the reconciliation band; pinning the ends
    /// back into that collapsed locus would fold the interpolant. Endpoint
    /// displacement alone does not prevent other edges from reconciling.
    /// Runs before any pcurve is fitted, so every face fits
    /// against the corrected curve.
    ///
    /// **"Off the carrier" is read off the trim the face will be given, not
    /// off the closest-point projector.** A projector answer is SOME point of
    /// the surface, so its distance is an upper bound: a pass is conclusive and
    /// a fail is not. On a general patch nearly closed in one direction it
    /// returns the far end's local minimum — on `abc_00000026`'s thread flanks
    /// at alternate stations of an edge lying on the flank to 1e-13, and along
    /// the whole of another, reading 2.2e-2 .. 4.2e-2 for an edge that is on
    /// its carrier. This pass used to believe that reading and interpolate a
    /// replacement through those feet, which moved 89 edges by up to 4.4e-2
    /// off the carriers the file had put them on and produced every one of
    /// that file's 73 loop self-crossings and 16 face-pair crossings.
    /// `build_loop` already decides the branch correctly — jointly around the
    /// loop where the carrier aliases (`joint_branch_pcurves`), per coedge
    /// with the fitter's jump repair elsewhere — so a screened edge is measured
    /// against exactly that trim's image, and a reconciled edge rides that
    /// image: a continuous branch, not a sequence of independent projector
    /// answers.
    pub(super) fn reconcile_edges_onto_surfaces(&mut self, faces: &[PendingFace]) -> Result<(), String> {
        let scale = 1.0 + solid_like_scale(&self.vertices);
        // Reconcile anything that would trip the validator's pcurve band —
        // the band has an ABSOLUTE floor (4e-3), so a scale-proportional
        // screen misses exactly the vendor near-misses on large (BIM-sized)
        // parts.
        let tolerances = crate::KernelTolerances::for_scale(scale, 1e-7);
        let band = 0.5 * tolerances.pcurve_consistency;
        // In-band curves keep their exact representation; wildly off curves (a
        // mismatched carrier) are left alone too — forcing those onto the
        // surface would corrupt geometry that a later stage may still refuse
        // honestly. The upper guard is scale-proportional: vendor 3D
        // approximations reach ~1e-3 of model size (PCURVE_S1 master
        // semantics), anything well beyond that is a wrong carrier, not drift.
        //
        // A tolerant edge stands a little further off: one 3D curve for two
        // faces that meet only within the edge's tolerance. At 1e-3 of model
        // size, edges 0.33 mm off a blend on a part of 270 mm half-diagonal
        // were left where they stood, and the two faces' trims along them
        // stayed 0.33 mm apart. At 2e-3 the face-to-face trim gap (summed
        // over each body's two-face edges, a reading with no cancellation
        // between edges) narrows on seven of a 2000-file Parasolid sample's
        // bodies and widens on none, there or over the 1026 step-import
        // fixture solids. At 1e-2 two fixture bodies widen.
        let upper = reconciliation_limit(scale);
        const SAMPLES: usize = 32;
        let mut master_edges = HashSet::default();
        let mut replaced = 0usize;
        for face in faces {
            let surface = &face.surface;
            for (specs, _) in &face.bounds {
                // Cheap screen first: most edges ride their surfaces exactly,
                // and the full sweep on a high-degree carrier is what dominates
                // import time. The projector's distance never under-reads, so
                // an edge that passes here is on the carrier.
                let mut screened = Vec::new();
                for (index, (edge_id, _)) in specs.iter().enumerate() {
                    let edge = self.edge_record(*edge_id);
                    if edge.degenerate || master_edges.contains(edge_id) {
                        continue;
                    }
                    let mut screen_worst = 0.0f64;
                    for station in 0..=4 {
                        let t = edge.t0 + (edge.t1 - edge.t0) * (0.1 + 0.2 * station as f64);
                        let point = edge.curve.evaluate(t)?;
                        let projection = crate::project_point_to_surface(surface, point)?;
                        let on_surface = surface.evaluate(projection.u, projection.v)?;
                        screen_worst = screen_worst.max(on_surface.sub(point).length());
                    }
                    if screen_worst > band {
                        screened.push(index);
                    }
                }
                if screened.is_empty() {
                    continue;
                }
                let trims = self.derived_loop_trims(surface, specs, &screened)?;
                for index in screened {
                    let (edge_id, forward) = specs[index];
                    let Some(trim) = trims[index].as_ref() else {
                        continue;
                    };
                    let edge = self.edge_record(edge_id).clone();
                    let [p0, p1] = trim.domain()?;
                    let mut worst = 0.0f64;
                    let mut projected = Vec::with_capacity(SAMPLES + 1);
                    let mut parameters = Vec::with_capacity(SAMPLES + 1);
                    for station in 0..=SAMPLES {
                        let along = station as f64 / SAMPLES as f64;
                        let t = edge.t0 + (edge.t1 - edge.t0) * along;
                        let point = edge.curve.evaluate(t)?;
                        // A trim runs in its COEDGE's direction.
                        let fraction = if forward { along } else { 1.0 - along };
                        let uv = trim.evaluate(p0 + (p1 - p0) * fraction)?;
                        let on_surface = surface.evaluate(uv.x, uv.y)?;
                        worst = worst.max(on_surface.sub(point).length());
                        projected.push(on_surface);
                        parameters.push(t);
                    }
                    if worst <= band || worst > upper {
                        continue;
                    }
                    if self.corroborated_3d_master(&edge, faces, tolerances.export_knit) {
                        master_edges.insert(edge_id);
                        continue;
                    }
                    // A LINE normal to a plane projects to a point. If that
                    // point misses an endpoint, pinning the endpoint back into
                    // a cubic interpolant folds it. Retain the authored line
                    // when its entire projected locus collapses within the
                    // existing reconciliation band on an affine carrier.
                    // Endpoint displacement ALONE must not decline repair:
                    // curved vendor edges can need this reconciliation even
                    // at their endpoints (ABC 00000023 otherwise gains a loop
                    // crossing). Resolved projected loci keep the legacy path.
                    let start = edge.curve.evaluate(edge.t0)?;
                    let end = edge.curve.evaluate(edge.t1)?;
                    let endpoint_miss = projected[0].sub(start).length() > band
                        || projected[SAMPLES].sub(end).length() > band;
                    if endpoint_miss
                        && edge.curve.degree == 1
                        && edge.curve.control_points.len() == 2
                        && surface.is_affine()?
                        && projected.iter().all(|point| point.sub(projected[0]).length() <= band)
                    {
                        continue;
                    }
                    // The replacement rides the surface at every interior
                    // sample; only the endpoints are forced back onto the
                    // existing vertices, confining their correction to the
                    // first/last spans. A partial blend is NOT an
                    // option: any residual off-surface stretch gives the
                    // pcurve fitter an unrepresentable target and its
                    // refinement degenerates into max-insertion every round.
                    let mut reconciled = projected;
                    reconciled[0] = start;
                    reconciled[SAMPLES] = end;
                    let section = if crate::step_import::clamped_boundary_mode() != crate::env_read::Mode::Off
                        && !self.reconciled_edges.contains(&edge_id)
                    {
                        super::clamped_boundary::shared_row(face, faces, &edge)
                    } else {
                        None
                    };
                    let shared_row = section.is_some();
                    let (replacement, domain) = match section {
                        Some(row) => {
                            let domain = row.domain()?;
                            (row, domain)
                        }
                        None => (
                            if switch!("BREP_STEP_RECONCILE_BETWEEN_STATIONS", false) {
                                reconciled_between_stations(surface, trim, forward, reconciled, parameters.clone(), 0.1 * band)?
                            } else {
                                crate::interpolate_curve(&reconciled, 3, &parameters)?
                            },
                            [parameters[0], parameters[SAMPLES]],
                        ),
                    };
                    if !shared_row && self.two_face.keep_source(faces, face, &edge, &replacement, band)? {
                        continue;
                    }
                    if switch!("BREP_STEP_RECONCILE_BOTH_CARRIERS", false) {
                        let accepted = self.replacement_fits_both_carriers(faces, face, &edge, &replacement, shared_row);
                        if debug_flag!(live "BREP_DEBUG_STEP_RECONCILED_TRIMS") {
                            let source = self.edge_ref_of_edge.get(&edge_id);
                            eprintln!("step.reconciled_trims edge={edge_id} source={source:?} face=#{} accepted={accepted}", face.face_ref);
                        }
                        if !accepted {
                            continue;
                        }
                    }
                    if let Some(record) =
                        self.edges.iter_mut().find(|record| record.id == edge_id)
                    {
                        record.curve = replacement;
                        [record.t0, record.t1] = domain;
                        replaced += 1;
                        // Named by the closure gate: a standoff this edge now has
                        // from another carrier is this pass's, not the file's
                        // (`builder/closure.rs`, `EdgeOrigin::Reconciled`). Three
                        // bounded rules for declining a replacement that leaves
                        // another carrier were measured on 2026-09-30 and none
                        // landed: every one raised the shell residual of at least
                        // two corpus bodies.
                        self.reconciled_edges.insert(edge_id);
                    }
                    self.capture_stage(edge_id, || {
                        format!(
                            "reconciled onto face #{} (surface #{}): its trim reads {worst:.3e} off it",
                            face.face_ref, face.surface_ref
                        )
                    });
                }
            }
        }
        if brep_geometry::env_read::var("BREP_DEBUG_STEP_LOOP").is_ok() {
            eprintln!("RECONCILE replaced {replaced} edge curves (band {band:.6})");
        }
        if debug_flag!(live "BREP_DEBUG_STEP_RECONCILED_TRIMS") {
            eprintln!("step.reconciled_trims retained_master_edges={}", master_edges.len());
        }
        Ok(())
    }

    /// The trims `build_loop` derives for one loop, for the coedges in
    /// `wanted`: the joint branch assignment where the loop takes it, the
    /// per-coedge fit otherwise. Neither the supplied-pcurve lane nor seam
    /// pinning is repeated — the first is off by default and the second moves
    /// a trim along its own seam, not off it.
    ///
    /// The per-coedge fit is also the lane that lands on the wrong end of a
    /// nearly closed patch (edge 438 of `abc_00000026` reads 2.163e-2 through
    /// it). Where `joint_branch_pcurves` declines a loop on such a carrier,
    /// this pass inherits that answer and can move an edge that is on its
    /// carrier; `abc_00000026` escapes only because all 48 of its aliased loops
    /// are adopted.
    fn derived_loop_trims(
        &self,
        surface: &NurbsSurface,
        specs: &[(u64, bool)],
        wanted: &[usize],
    ) -> Result<Vec<Option<NurbsCurve>>, String> {
        let pcurve_tol = loop_pcurve_tolerance(surface)?;
        if let Some(joint) = self.joint_branch_pcurves(surface, specs, pcurve_tol)? {
            return Ok(joint.into_iter().map(Some).collect());
        }
        let mut trims = vec![None; specs.len()];
        for &index in wanted {
            let (edge_id, forward) = specs[index];
            let edge = self.edge_record(edge_id);
            trims[index] = Some(build_pcurve_on_surface_range(
                surface,
                &edge.curve,
                edge.t0,
                edge.t1,
                forward,
                pcurve_tol,
            )?);
        }
        Ok(trims)
    }

    /// Split one kernel edge at parameter `t` into two pieces sharing a new
    /// vertex, replacing every face's bound references so traversal order is
    /// preserved on both sides.
    fn split_edge_at(
        &mut self,
        edge_id: u64,
        t: f64,
        faces: &mut [PendingFace],
    ) -> Result<(), String> {
        let index = self
            .edges
            .iter()
            .position(|edge| edge.id == edge_id)
            .ok_or_else(|| format!("step_import: split target edge {edge_id} vanished"))?;
        let edge = self.edges[index].clone();
        let mid_point = edge.curve.evaluate(t)?;
        let mid_vertex = self.fresh();
        self.push_vertex(VertexRecord {
            id: mid_vertex,
            point: mid_point,
        });
        let (left, right) = edge.curve.split(t)?;
        let [left_t0, left_t1] = left.domain()?;
        let [right_t0, right_t1] = right.domain()?;
        let left_id = self.fresh();
        let right_id = self.fresh();
        // The pieces are the same file curve over their own spans: the
        // closure gate names them by it.
        if let Some(curve_ref) = self.curve_ref_of_edge.get(&edge_id).copied() {
            self.curve_ref_of_edge.insert(left_id, curve_ref);
            self.curve_ref_of_edge.insert(right_id, curve_ref);
        }
        if let Some(edge_ref) = self.edge_ref_of_edge.get(&edge_id).copied() {
            self.edge_ref_of_edge.insert(left_id, edge_ref);
            self.edge_ref_of_edge.insert(right_id, edge_ref);
        }
        self.edges[index] = EdgeRecord {
            id: left_id,
            curve: left,
            t0: left_t0,
            t1: left_t1,
            start_vertex_id: edge.start_vertex_id,
            end_vertex_id: mid_vertex,
            degenerate: false,
            name: edge.name.clone(),
        };
        self.edges.insert(
            index + 1,
            EdgeRecord {
                id: right_id,
                curve: right,
                t0: right_t0,
                t1: right_t1,
                start_vertex_id: mid_vertex,
                end_vertex_id: edge.end_vertex_id,
                degenerate: false,
                name: edge.name,
            },
        );
        // The in-place reassign above changed the id at `index` and this insert
        // shifted every following edge's position, so rebuild the id -> index
        // map. Splits are bounded by seam-crossing edges (rare), not O(E).
        self.rebuild_edge_index();
        self.capture_split(edge_id, t, left_id, right_id);
        for face in faces.iter_mut() {
            for (specs, _) in &mut face.bounds {
                let mut rebuilt = Vec::with_capacity(specs.len() + 1);
                for (id, forward) in specs.iter() {
                    if *id == edge_id {
                        if *forward {
                            rebuilt.push((left_id, true));
                            rebuilt.push((right_id, true));
                        } else {
                            rebuilt.push((right_id, false));
                            rebuilt.push((left_id, false));
                        }
                    } else {
                        rebuilt.push((*id, *forward));
                    }
                }
                *specs = rebuilt;
            }
        }
        // Drop the stale STEP-ref cache entry so nothing resolves the old id.
        self.edge_of_ref.retain(|_, id| *id != edge_id);
        Ok(())
    }

    /// Re-seat the two rim circles of one candidate wall face (see
    /// [`relocate_periodic_rim_seams`]). A no-op unless the face is a genuine
    /// full-periodic cylindrical/conical wall (closed surface, exactly two
    /// single full-circle rim loops) with at least one rim off the seam.
    fn relocate_face_rim_seams(&mut self, face: &PendingFace) -> Result<(), String> {
        let surface = &face.surface;
        let (closed_u, closed_v) = surface.closed_directions()?;
        // Imported full walls are u-periodic (angle = u, generatrix = v); the rim
        // circles are v-iso curves. A v-only-periodic wall does not occur in the
        // supported inputs, so leave it to the existing paths.
        if !closed_u || closed_v {
            return Ok(());
        }
        let [u0, u1] = surface.domain_u()?;

        // Rim loops: a single coedge whose edge is a non-degenerate CLOSED curve
        // (a cross-section circle that wraps the periodic u direction).
        let rims: Vec<u64> = face
            .bounds
            .iter()
            .filter_map(|(specs, _)| {
                if specs.len() != 1 {
                    return None;
                }
                let edge = self.edge_record(specs[0].0);
                (!edge.degenerate && edge.start_vertex_id == edge.end_vertex_id)
                    .then_some(specs[0].0)
            })
            .collect();
        let has_vertex_loop = face
            .bounds
            .iter()
            .any(|(specs, _)| specs.len() == 1 && self.edge_record(specs[0].0).degenerate);
        let pointed_cone = rims.len() == 1 && has_vertex_loop;
        if rims.len() != 2 && !pointed_cone {
            // Handle ordinary two-rim walls and pointed cones represented by
            // one circular rim plus a VERTEX_LOOP at the apex. Other layouts
            // fall through to the general periodic paths.
            if brep_geometry::env_read::var("BREP_DEBUG_RIMS").is_ok() {
                eprintln!("RIMS bail: rims={} pointed={}", rims.len(), pointed_cone);
                for (specs, _) in &face.bounds {
                    if specs.len() != 1 {
                        continue;
                    }
                    let edge = self.edge_record(specs[0].0);
                    let gap = self
                        .vertex_point(edge.start_vertex_id)
                        .sub(self.vertex_point(edge.end_vertex_id))
                        .length();
                    eprintln!(
                        "   single-coedge loop edge {}: start={} end={} gap={gap:.3e} degen={}",
                        edge.id, edge.start_vertex_id, edge.end_vertex_id, edge.degenerate
                    );
                }
            }
            return Ok(());
        }

        // Project each rim's seam vertex to find its (u, v): u tells us whether
        // the rim already sits on the seam (u≈u0 or u≈u1, the same meridian on a
        // periodic surface); v is the rim's axial station for the iso circle.
        let on_seam_tol = 0.05 * (u1 - u0).abs().max(1e-9);
        // How far an iso circle may stand from the rim it replaces: the
        // reconciliation band (`reconcile_edges_onto_surfaces`).
        let iso_band = 0.5
            * crate::KernelTolerances::for_scale(1.0 + solid_like_scale(&self.vertices), 1e-7).pcurve_consistency;
        let [v_lo, v_hi] = surface.domain_v()?;
        // (edge_id, Some(v_rim) = true iso rim to rebuild | None = general
        // closed girdling curve to rotate onto the seam, geometry preserved)
        let mut plan: Vec<(u64, Option<f64>)> = Vec::new();
        let mut any_off_seam = false;
        for &edge_id in &rims {
            let vertex_id = self.edge_record(edge_id).start_vertex_id;
            let point = self.vertex_point(vertex_id);
            let projection = crate::project_point_to_surface(surface, point)?;
            let on_seam = (projection.u - u0).abs() <= on_seam_tol
                || (projection.u - u1).abs() <= on_seam_tol;
            if !on_seam {
                any_off_seam = true;
                // Guard: only re-seat a rim vertex that belongs solely to this
                // one circle. If another edge shares it, moving it would break
                // that edge — leave the whole pair for the clear error path.
                if self.vertex_incident_edge_count(vertex_id) != 1 {
                    if brep_geometry::env_read::var("BREP_DEBUG_RIMS").is_ok() {
                        eprintln!(
                            "RIMS bail: shared vertex {} ({} incident edges)",
                            vertex_id,
                            self.vertex_incident_edge_count(vertex_id)
                        );
                    }
                    return Ok(());
                }
                // A rim may only be REBUILT as the wall's v-iso circle when it
                // actually IS one — constant v along its whole span. A closed
                // girdling curve at VARYING v (e.g. the saddle where a drilled
                // hole meets a curved face, exported as a closed B-spline) has
                // its geometry preserved: it is rotated so its seam vertex
                // lands on the wall's seam meridian instead (leaving edges up
                // to 0.09 model-units off-surface).
                //
                // The test is in model space too: a parameter band alone
                // admits a rim that wanders well off the iso on a wall with
                // many v spans (an offset B-surface's plane section read as
                // its iso, leaving the plane by 0.18 mm).
                let mut v_min = f64::INFINITY;
                let mut v_max = f64::NEG_INFINITY;
                let mut off_iso = 0.0f64;
                let edge = self.edge_record(edge_id).clone();
                for index in 0..=16 {
                    let t = edge.t0 + (edge.t1 - edge.t0) * index as f64 / 16.0;
                    let point = edge.curve.evaluate(t)?;
                    let sample = crate::project_point_to_surface(surface, point)?;
                    v_min = v_min.min(sample.v);
                    v_max = v_max.max(sample.v);
                    off_iso = off_iso.max(surface.evaluate(sample.u, projection.v)?.sub(point).length());
                }
                let iso = (v_max - v_min) <= 0.02 * (v_hi - v_lo).abs().max(1e-9) && off_iso <= iso_band;
                // The rim of a wall turned to clear its seam keeps its curve, unless it is proven that
                // circle: `split_seam_crossing_edges` cuts it, which joins nothing anew.
                if self.walls.keeps(edge_id) && !(iso && self.is_circle_of(surface, edge_id, point)) {
                    continue;
                }
                plan.push((edge_id, iso.then_some(projection.v)));
            }
        }
        if !any_off_seam {
            // Both rims already on the seam: the aligned stitch handles it.
            return Ok(());
        }

        for (edge_id, v_rim) in plan {
            match v_rim {
                Some(v_rim) => self.reseat_rim_circle_to_seam(surface, edge_id, v_rim, u0, u1)?,
                None => {
                    self.rotate_closed_edge_to_seam(surface, edge_id)?;
                }
            }
        }
        Ok(())
    }

    /// Rotate a CLOSED girdling edge's parameterization so its seam vertex
    /// lands on the wall's seam meridian — geometry untouched (split at the
    /// seam crossing, swap the halves, C0-join at the old vertex azimuth).
    /// Returns false when the edge never crosses the seam (nothing to do).
    pub(super) fn rotate_closed_edge_to_seam(
        &mut self,
        surface: &NurbsSurface,
        edge_id: u64,
    ) -> Result<bool, String> {
        let edge = self.edge_record(edge_id).clone();
        let Some(t_cross) = seam_crossing_parameter(surface, &edge, true)? else {
            return Ok(false);
        };
        let margin = 1e-6 * (edge.t1 - edge.t0).abs();
        if t_cross <= edge.t0 + margin || t_cross >= edge.t1 - margin {
            return Ok(false); // already anchored at the seam
        }
        let (first, second) = edge.curve.split(t_cross)?;
        let vertex = (edge.start_vertex_id == edge.end_vertex_id)
            .then(|| self.vertices.iter().find(|v| v.id == edge.start_vertex_id).map(|v| v.point))
            .flatten();
        let rotated = closed_trim::rotate(&first, &second, vertex)?;
        let [t0, t1] = rotated.domain()?;
        let seam_point = rotated.evaluate(t0)?;
        let vertex_id = edge.start_vertex_id;
        if let Some(vertex) = self
            .vertices
            .iter_mut()
            .find(|vertex| vertex.id == vertex_id)
        {
            vertex.point = seam_point;
        }
        if let Some(record) = self.edges.iter_mut().find(|record| record.id == edge_id) {
            record.curve = rotated;
            record.t0 = t0;
            record.t1 = t1;
        }
        self.capture_stage(edge_id, || "rotated so its vertex sits on the seam".into());
        Ok(true)
    }

    /// Rebuild one rim circle edge as the surface's v-iso circle at `v_rim`
    /// (which starts/ends on the u-seam meridian), preserving the original
    /// edge's rotational sense, and move its shared start/end vertex onto that
    /// seam point. Leaves the edge a single closed circle — its coincident
    /// endpoints just now lie on the seam instead of at an interior azimuth.
    fn reseat_rim_circle_to_seam(
        &mut self,
        surface: &NurbsSurface,
        edge_id: u64,
        v_rim: f64,
        u0: f64,
        u1: f64,
    ) -> Result<(), String> {
        let iso = surface.iso_curve_v(v_rim)?;
        // Match the rebuilt circle's traversal direction to the original edge so
        // the two coedges sharing it (wall + cap) keep their STEP senses and
        // both faces retain their correct loop winding.
        let (edge_curve, edge_t0, edge_t1) = {
            let edge = self.edge_record(edge_id);
            (edge.curve.clone(), edge.t0, edge.t1)
        };
        let forward_in_u =
            original_u_direction(surface, &edge_curve, edge_t0, edge_t1, u0, u1)? >= 0.0;
        let new_curve = if forward_in_u { iso } else { iso.reversed()? };
        let [t0, t1] = new_curve.domain()?;
        let seam_point = new_curve.evaluate(t0)?;

        let vertex_id = self.edge_record(edge_id).start_vertex_id;
        if let Some(vertex) = self
            .vertices
            .iter_mut()
            .find(|vertex| vertex.id == vertex_id)
        {
            vertex.point = seam_point;
        }
        if let Some(edge) = self.edges.iter_mut().find(|edge| edge.id == edge_id) {
            edge.curve = new_curve;
            edge.t0 = t0;
            edge.t1 = t1;
        }
        self.capture_stage(edge_id, || format!("rim re-seated as the iso circle v = {v_rim:.9}"));
        Ok(())
    }

    /// Number of distinct edges that reference `vertex_id` as a start or end.
    fn vertex_incident_edge_count(&self, vertex_id: u64) -> usize {
        self.edges
            .iter()
            .filter(|edge| edge.start_vertex_id == vertex_id || edge.end_vertex_id == vertex_id)
            .count()
    }
}

