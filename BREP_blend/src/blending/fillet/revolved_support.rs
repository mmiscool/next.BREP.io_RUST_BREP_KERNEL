//! Two support faces written on one angular structure (surfaces of revolution
//! about one axis, as a revolve feature leaves them: the same degree, knots
//! and rows around) that meet tangent-continuously along a parallel are one
//! support to the rolling ball. A closed round whose rail leaves the first
//! across that parallel (the media brief's elbow, item C: a tube meeting a
//! turned body's cylinder 1 below the body's top round, rounded at radius 1.5
//! and 2) was marched on the first face's extension and refused. Behind
//! `BREP_FILLET_REVOLVED_SUPPORT_MERGE` (default on; `=0` off), and only for
//! a selection that refuses on the body as it came, such a pair is given ONE
//! carrier, each row around being the two faces' own rows joined at the
//! parallel (C1 in parameter), and merged into one face before the round.
//! Exact: the controls are the faces' own (a straight row raised to degree
//! 2), and every trim keeps its pcurve, moved by an affine map of v.
//!
//! With `BREP_FILLET_CUBIC_RIM` a closed convex rim on a plane and
//! a turned spline can try a single join between cubic pieces before
//! the ordinary round. Otherwise the ordinary round may stop at that
//! parallel and lose tangency to the spline.
use super::*;
use super::edges::resolve_edge_by_point;

/// `BREP_FILLET_REVOLVED_SUPPORT_MERGE` (default on; `=0` off).
pub(super) fn revolved_support_merge_on() -> bool {
    switch!(live "BREP_FILLET_REVOLVED_SUPPORT_MERGE", true)
}

fn faces_of_edge(solid: &BrepSolid, edge_id: u64) -> Vec<&FaceRecord> {
    solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .filter(|face| face.loops.iter().flat_map(|lp| &lp.coedges).any(|coedge| coedge.edge_id == edge_id))
        .collect()
}

/// One face's side of the joined carrier: its rows as curves of common degree in v,
/// oriented to END at the join (`first`) or START there, and the affine map
/// `v -> scale * v + offset` of its own v onto [0, 1] in that orientation.
struct Side {
    rows: Vec<Vec<crate::Vec4>>,
    knots: Vec<f64>,
    reversed: bool,
    scale: f64,
    offset: f64,
}

/// `surface`'s rows with the join column `at_last` (its last v column, else
/// its first) placed at the end (`first`) or the start, on v in [0, 1].
fn side(surface: &crate::NurbsSurface, at_last: bool, first: bool) -> Option<Side> {
    let [v0, v1] = surface.domain_v().ok()?;
    let reversed = at_last != first;
    let mut rows: Vec<Vec<crate::Vec4>> = surface.control_points.clone();
    let mut knots: Vec<f64> = surface.knots_v.iter().map(|t| (t - v0) / (v1 - v0)).collect();
    match surface.degree_v {
        2 | 3 => {}
        1 if rows.iter().all(|row| row.len() == 2) => {
            // A straight row raised to degree 2 (homogeneous midpoint).
            for row in &mut rows {
                let (a, b) = (row[0], row[1]);
                *row = vec![a, crate::Vec4 { x: 0.5 * (a.x + b.x), y: 0.5 * (a.y + b.y), z: 0.5 * (a.z + b.z), w: 0.5 * (a.w + b.w) }, b];
            }
            knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        }
        _ => return None,
    }
    if reversed {
        for row in &mut rows {
            row.reverse();
        }
        knots = knots.iter().rev().map(|t| 1.0 - t).collect();
    }
    let (scale, offset) = if reversed { (-1.0 / (v1 - v0), v1 / (v1 - v0)) } else { (1.0 / (v1 - v0), -v0 / (v1 - v0)) };
    Some(Side { rows, knots, reversed, scale, offset })
}

/// The carrier of `f` and `g` joined along the parallel they share, with each
/// face's map of its own v onto the carrier's (`v -> a * v + b`) and whether
/// its v runs backwards on it.
#[allow(clippy::type_complexity)]
fn merged_carrier(f: &crate::NurbsSurface, g: &crate::NurbsSurface) -> Option<(crate::NurbsSurface, [(f64, f64, bool); 2])> {
    if f.degree_u != g.degree_u || f.knots_u.len() != g.knots_u.len() || f.control_points.len() != g.control_points.len() {
        return None;
    }
    if f.knots_u.iter().zip(&g.knots_u).any(|(a, b)| (a - b).abs() > 1e-12 * (1.0 + a.abs())) {
        return None;
    }
    let size = f.control_points.iter().flatten().filter_map(|c| c.point().ok()).fold(1.0_f64, |m, p| m.max(p.length()));
    // Which v column of each is the shared parallel: every row's control there
    // is one homogeneous point (up to one scale for all rows).
    let column = |surface: &crate::NurbsSurface, last: bool| -> Vec<crate::Vec4> {
        surface.control_points.iter().map(|row| if last { row[row.len() - 1] } else { row[0] }).collect()
    };
    let same = |a: &[crate::Vec4], b: &[crate::Vec4]| -> Option<f64> {
        let scale = a[0].w / b[0].w;
        a.iter()
            .zip(b)
            .all(|(p, q)| {
                (p.w - scale * q.w).abs() <= 1e-12 * p.w.abs().max(1.0)
                    && (p.x - scale * q.x).abs() + (p.y - scale * q.y).abs() + (p.z - scale * q.z).abs() <= 1e-10 * size
            })
            .then_some(scale)
    };
    let (f_last, g_last, weight) = [(true, false), (true, true), (false, false), (false, true)]
        .into_iter()
        .find_map(|(fl, gl)| same(&column(f, fl), &column(g, gl)).map(|scale| (fl, gl, scale)))?;
    let degree = f.degree_v.max(2);
    if degree != g.degree_v.max(2) {
        return None;
    }
    let first = side(f, f_last, true)?;
    let second = side(g, g_last, false)?;
    // One parameter speed across the join for every row: read on the row of
    // the largest weight (a row's own curve is the meridian through it,
    // scaled about the axis, so the ratio is the same on each).
    let row = (0..first.rows.len()).max_by(|a, b| first.rows[*a][0].w.total_cmp(&first.rows[*b][0].w))?;
    let ca = NurbsCurve::new(degree, first.knots.clone(), first.rows[row].clone()).ok()?;
    let cb = NurbsCurve::new(degree, second.knots.clone(), second.rows[row].clone()).ok()?;
    let da = ca.derivatives(1.0, 1).ok()?[1];
    let db = cb.derivatives(0.0, 1).ok()?[1];
    let (speed_a, speed_b) = (da.length(), db.length());
    if !(speed_a > 0.0 && speed_b > 0.0) || da.dot(db) < (1.0 - 1e-9) * speed_a * speed_b {
        return None;
    }
    let la = speed_a / speed_b;
    let mut knots: Vec<f64> = first.knots[..first.knots.len() - 1].iter().map(|t| t * la).collect();
    knots.extend(second.knots[degree + 1..].iter().map(|t| la + t));
    let rows: Vec<Vec<crate::Vec4>> = first
        .rows
        .iter()
        .zip(&second.rows)
        .map(|(a, b)| {
            let mut joined = a.clone();
            joined.extend(b[1..].iter().map(|c| crate::Vec4 { x: c.x * weight, y: c.y * weight, z: c.z * weight, w: c.w * weight }));
            joined
        })
        .collect();
    let carrier = crate::NurbsSurface::new(f.degree_u, degree, f.knots_u.clone(), knots, rows).ok()?;
    Some((carrier, [(first.scale * la, first.offset * la, first.reversed), (second.scale, second.offset + la, second.reversed)]))
}

/// The merged face's seam left in two edges by the parallel that was removed
/// (the two meet at a vertex nothing else reaches) joined into one edge: the
/// carrier's own meridian over the two edges' run, its two coedges straight in
/// the parameter plane. A rail that crosses the seam beyond the first piece
/// then cuts one edge, as it does on a face that was built whole.
fn join_seam(solid: &BrepSolid, face_id: u64) -> Option<BrepSolid> {
    let face = solid.shells.iter().flat_map(|shell| &shell.faces).find(|face| face.id == face_id)?;
    let uses = |edge_id: u64| face.loops.iter().flat_map(|lp| &lp.coedges).filter(|coedge| coedge.edge_id == edge_id).count();
    let ends = |pcurve: &NurbsCurve| -> Option<[(f64, f64); 2]> {
        let [t0, t1] = pcurve.domain().ok()?;
        let (a, b) = (pcurve.evaluate(t0).ok()?, pcurve.evaluate(t1).ok()?);
        Some([(a.x, a.y), (b.x, b.y)])
    };
    for vertex in &solid.vertices {
        let at: Vec<&EdgeRecord> = solid.edges.iter().filter(|e| !e.degenerate && (e.start_vertex_id == vertex.id || e.end_vertex_id == vertex.id)).collect();
        let [a, b] = at.as_slice() else { continue };
        if a.id == b.id || uses(a.id) != 2 || uses(b.id) != 2 || faces_of_edge(solid, a.id).len() != 1 || faces_of_edge(solid, b.id).len() != 1 {
            continue;
        }
        // Every run of the two in a loop: consecutive coedges on one u.
        let mut runs: Vec<(usize, usize, f64, f64, f64)> = Vec::new();
        for (l, lp) in face.loops.iter().enumerate() {
            let n = lp.coedges.len();
            for i in 0..n {
                let (x, y) = (&lp.coedges[i], &lp.coedges[(i + 1) % n]);
                if !((x.edge_id == a.id && y.edge_id == b.id) || (x.edge_id == b.id && y.edge_id == a.id)) {
                    continue;
                }
                let (Some([xs, xe]), Some([ys, ye])) = (ends(&x.pcurve), ends(&y.pcurve)) else { continue };
                let u = xs.0;
                if [xe.0, ys.0, ye.0].iter().any(|other| (other - u).abs() > 1e-10) || (xe.1 - ys.1).abs() > 1e-9 {
                    continue;
                }
                runs.push((l, i, u, xs.1, ye.1));
            }
        }
        let [first, second] = runs.as_slice() else { continue };
        let (low, high) = (first.3.min(first.4), first.3.max(first.4));
        if (second.3.min(second.4) - low).abs() > 1e-9 || (second.3.max(second.4) - high).abs() > 1e-9 || high - low < 1e-9 {
            continue;
        }
        let Ok(meridian) = face.surface.iso_curve_u(first.2) else { continue };
        // The two edges lie on it (the projection's own noise is 1.5e-9 here).
        let on = [a, b].iter().all(|edge| {
            (0..=8).all(|k| {
                edge.curve
                    .evaluate(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 8.0)
                    .ok()
                    .and_then(|point| crate::project_point_to_curve(&meridian, point).ok())
                    .is_some_and(|foot| foot.distance < 1e-7 && foot.u > low - 1e-7 && foot.u < high + 1e-7)
            })
        });
        if !on {
            if brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok() {
                eprintln!("seam join: edges {} and {} are not on the carrier's meridian", a.id, b.id);
            }
            continue;
        }
        let far = |e: &EdgeRecord| if e.start_vertex_id == vertex.id { e.end_vertex_id } else { e.start_vertex_id };
        // The vertex at `low`: the far end of the edge the first run leaves by
        // when it runs downwards, enters by when it runs upwards.
        let lp = &face.loops[first.0];
        let n = lp.coedges.len();
        let (x, y) = (&lp.coedges[first.1], &lp.coedges[(first.1 + 1) % n]);
        let edge_of = |id: u64| if id == a.id { *a } else { *b };
        let (enter, leave) = (far(edge_of(x.edge_id)), far(edge_of(y.edge_id)));
        let (start, end) = if first.3 < first.4 { (enter, leave) } else { (leave, enter) };
        if start == end {
            continue;
        }
        let id = a.id;
        let mut body = solid.clone();
        body.edges.retain(|e| e.id != a.id && e.id != b.id);
        body.edges.push(EdgeRecord { id, curve: meridian, t0: low, t1: high, start_vertex_id: start, end_vertex_id: end, degenerate: false, name: a.name.clone() });
        body.vertices.retain(|v| v.id != vertex.id);
        let target = body.shells.iter_mut().flat_map(|shell| &mut shell.faces).find(|face| face.id == face_id)?;
        // Later positions first, so the earlier ones stay where they were.
        let mut order = [*first, *second];
        order.sort_by(|p, q| (q.0, q.1).cmp(&(p.0, p.1)));
        for (l, i, u, from, to) in order {
            let forward = from < to;
            let point = |v: f64| crate::Vec4 { x: u, y: v, z: 0.0, w: 1.0 };
            let controls = if forward { vec![point(low), point(high)] } else { vec![point(high), point(low)] };
            let pcurve = NurbsCurve::new(1, vec![low, low, high, high], controls).ok()?;
            let coedges = &mut target.loops[l].coedges;
            let n = coedges.len();
            let coedge = crate::topology::CoedgeRecord { id: coedges[i].id, edge_id: id, forward, pcurve };
            let j = (i + 1) % n;
            if j == 0 {
                coedges.remove(0);
                coedges[n - 2] = coedge;
            } else {
                coedges[i] = coedge;
                coedges.remove(j);
            }
        }
        let issues = body.validate();
        if !issues.is_empty() && brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok() {
            eprintln!("seam join: the joined body does not validate: {issues:?}");
        }
        return issues.is_empty().then_some(body);
    }
    None
}

/// `face`'s carrier cut back to the v extent of its loops when it is ruled in
/// v (degree 1, one span) and the face ends inside it, with the map
/// `v -> a * v + b` of the face's v onto the cut carrier's [0, 1]; the carrier
/// itself and the identity otherwise.
fn shrunk(face: &FaceRecord) -> (crate::NurbsSurface, f64, f64) {
    let same = || (face.surface.clone(), 1.0, 0.0);
    let surface = &face.surface;
    if surface.degree_v != 1 || surface.knots_v.len() != 4 || surface.control_points.iter().any(|row| row.len() != 2) {
        return same();
    }
    let (v0, v1) = (surface.knots_v[0], surface.knots_v[3]);
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for control in face.loops.iter().flat_map(|lp| &lp.coedges).flat_map(|coedge| &coedge.pcurve.control_points) {
        if !(control.w > 0.0) {
            return same();
        }
        lo = lo.min(control.y / control.w);
        hi = hi.max(control.y / control.w);
    }
    let span = v1 - v0;
    if !(span > 0.0 && hi - lo > 1e-6 * span && lo >= v0 - 1e-9 * span && hi <= v1 + 1e-9 * span) || (lo - v0 < 1e-9 * span && v1 - hi < 1e-9 * span) {
        return same();
    }
    let (lo, hi) = (lo.max(v0), hi.min(v1));
    let at = |row: &[crate::Vec4], v: f64| {
        let t = (v - v0) / span;
        crate::Vec4 { x: row[0].x + t * (row[1].x - row[0].x), y: row[0].y + t * (row[1].y - row[0].y), z: row[0].z + t * (row[1].z - row[0].z), w: row[0].w + t * (row[1].w - row[0].w) }
    };
    let rows = surface.control_points.iter().map(|row| vec![at(row, lo), at(row, hi)]).collect();
    match crate::NurbsSurface::new(surface.degree_u, 1, surface.knots_u.clone(), vec![0.0, 0.0, 1.0, 1.0], rows) {
        Ok(cut) => (cut, 1.0 / (hi - lo), -lo / (hi - lo)),
        Err(_) => same(),
    }
}

/// The body with every G1 pair of revolved supports the selection's round
/// reaches across merged into one face, or `None` when there is none.
pub(super) fn merge_revolved_supports(solid: &BrepSolid, edge_points: &[Vec3], radius: f64) -> Option<BrepSolid> {
    if !revolved_support_merge_on() {
        return None;
    }

    merge_supports(solid, edge_points, radius, false)
}

/// A closed rim can reach the next piece of a turned spline. Keeping
/// the parallel as an edge can then produce a round ending at the join
/// without tangency. Try the joined meridian before preserving that edge.
pub(super) fn round_across_parallel(
    solid: &BrepSolid,
    picks: &[Vec3],
    names: Option<&[String]>,
    radius: f64,
    name: Option<&str>,
) -> Option<BrepSolid> {
    if picks.is_empty() || !solid.shells.iter().flat_map(|s| &s.faces).any(|f| f.surface.degree_v == 3) {
        return None;
    }
    for &pick in picks {
        let id = resolve_edge_by_point(solid, pick).ok()?;
        let (edge, faces) = analyze::edge_and_faces(solid, id).ok()?;
        if edge.start_vertex_id != edge.end_vertex_id || faces.len() != 2
            || !faces.iter().any(|f| matches!(f.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })))
            || !faces.iter().any(|f| cubic_wall(f)) {
            return None;
        }
        let profile = analyze::scan_dihedral(solid, id).ok()?;
        if !profile.any_convex || profile.any_concave {
            return None;
        }
    }
    let merged = merge_supports(solid, picks, radius, true)?;
    let result = edges::fillet_edges_on_supports(&merged, picks, names, radius, false, name, true).ok()?;
    if crate::debug_flag!("BREP_DEBUG_CUBIC_RIM") {
        eprintln!("cubic rim: {} picks, radius {radius}", picks.len());
    }
    Some(result)
}

fn cubic_wall(face: &FaceRecord) -> bool {
    face.surface.degree_v == 3 && matches!(face.surface.analytic(), Some(crate::AnalyticSurface::Revolution { .. }))
}

pub(super) fn merge_supports(solid: &BrepSolid, edge_points: &[Vec3], radius: f64, cubic: bool) -> Option<BrepSolid> {
    let debug = brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok();
    let selected: Vec<u64> = edge_points.iter().filter_map(|p| resolve_edge_by_point(solid, *p).ok()).collect();
    // Points of the selection, to read how near a parallel runs.
    let mut samples: Vec<Vec3> = Vec::new();
    for edge in solid.edges.iter().filter(|edge| selected.contains(&edge.id)) {
        for k in 0..=16 {
            if let Ok(point) = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 16.0) {
                samples.push(point);
            }
        }
    }
    // A selection that closes on itself has nowhere else to go: every vertex
    // of it carries two of its edges, or its loose ends are joined in pairs by
    // one edge outside it (the floor of a sliver the curve runs under). An
    // open one that ends inside a tangent chain is the feature's to continue
    // along the chain, so its supports are not cut back here.
    let closed = {
        let ends: Vec<u64> = solid.edges.iter().filter(|edge| selected.contains(&edge.id)).flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id]).collect();
        let loose: Vec<u64> = ends.iter().copied().filter(|vertex| ends.iter().filter(|other| *other == vertex).count() != 2).collect();
        !ends.is_empty()
            && loose.iter().all(|vertex| {
                ends.iter().filter(|other| *other == vertex).count() == 1
                    && solid.edges.iter().any(|edge| {
                        !selected.contains(&edge.id)
                            && !edge.degenerate
                            && ((edge.start_vertex_id == *vertex && edge.end_vertex_id != *vertex && loose.contains(&edge.end_vertex_id))
                                || (edge.end_vertex_id == *vertex && edge.start_vertex_id != *vertex && loose.contains(&edge.start_vertex_id)))
                    })
            })
    };
    if debug {
        let ends: Vec<(u64, u64, u64)> = solid.edges.iter().filter(|edge| selected.contains(&edge.id)).map(|edge| (edge.id, edge.start_vertex_id, edge.end_vertex_id)).collect();
        eprintln!("revolved support merge: selection {selected:?} ends {ends:?} closed {closed}");
    }
    let cut_back = |face: &FaceRecord| if closed { shrunk(face) } else { (face.surface.clone(), 1.0, 0.0) };
    let mut body = solid.clone();
    let mut merged_any = false;
    let passes = if cubic { 1 } else { 4 };
    for _pass in 0..passes {
        let mut next: Option<BrepSolid> = None;
        'search: for &selected_id in &selected {
            for mate in faces_of_edge(&body, selected_id) {
                for coedge in mate.loops.iter().flat_map(|lp| &lp.coedges) {
                    let Some(edge) = body.edges.iter().find(|e| e.id == coedge.edge_id) else { continue };
                    if edge.degenerate || selected.contains(&edge.id) {
                        continue;
                    }
                    let both = faces_of_edge(&body, edge.id);
                    let [a, b] = both.as_slice() else { continue };
                    let (f, g) = if a.id == mate.id { (*a, *b) } else { (*b, *a) };
                    if f.id != mate.id || f.id == g.id {
                        continue;
                    }
                    if cubic {
                        if edge.start_vertex_id != edge.end_vertex_id || !cubic_wall(f) || !cubic_wall(g) {
                            continue;
                        }
                    } else if f.surface.degree_v == 3 || g.surface.degree_v == 3 {
                        continue;
                    }
                    // Within reach of the round: a rail stands at most 2r from its edge.
                    let near = samples.iter().any(|point| crate::project_point_to_curve(&edge.curve, *point).is_ok_and(|foot| foot.distance < 2.0 * radius));
                    if !near {
                        continue;
                    }
                    // A ruled face trimmed inside its carrier (a cylinder cut
                    // back by an earlier round at its foot) joins on the
                    // parallel it ends at, not on its carrier's end.
                    let (fs, fa, fb) = cut_back(f);
                    let (gs, ga, gb) = cut_back(g);
                    let Some((carrier, maps)) = merged_carrier(&fs, &gs) else { continue };
                    let maps = [(maps[0].0 * fa, maps[0].0 * fb + maps[0].1, maps[0].2), (maps[1].0 * ga, maps[1].0 * gb + maps[1].1, maps[1].2)];
                    // Tangent across the parallel, read on the faces' own normals.
                    let smooth = (0..8).all(|k| {
                        let t = edge.t0 + (edge.t1 - edge.t0) * (k as f64 + 0.5) / 8.0;
                        let normal = |face: &FaceRecord, point: Vec3| -> Option<Vec3> {
                            let uv = crate::project_point_to_surface(&face.surface, point).ok()?;
                            let n = face.surface.normal(uv.u, uv.v).ok()?;
                            Some(if face.same_sense { n } else { n.scale(-1.0) })
                        };
                        edge.curve.evaluate(t).ok().and_then(|point| Some(normal(f, point)?.dot(normal(g, point)?) > 1.0 - 1e-10)).unwrap_or(false)
                    });
                    if !smooth {
                        continue;
                    }
                    let ids = [f.id, g.id];
                    let mut candidate = body.clone();
                    for face in candidate.shells.iter_mut().flat_map(|shell| &mut shell.faces) {
                        let Some(slot) = ids.iter().position(|id| *id == face.id) else { continue };
                        let (scale, offset, reversed) = maps[slot];
                        face.surface = carrier.clone();
                        if reversed {
                            face.same_sense = !face.same_sense;
                        }
                        for coedge in face.loops.iter_mut().flat_map(|lp| &mut lp.coedges) {
                            for control in coedge.pcurve.control_points_mut() {
                                control.y = scale * control.y + offset * control.w;
                            }
                        }
                    }
                    let Ok((merged, _)) = crate::merge_faces_within(&candidate, 1e-9, &ids) else {
                        if debug {
                            eprintln!("revolved support merge: faces {} and {} share a carrier but do not merge", ids[0], ids[1]);
                        }
                        continue;
                    };
                    let mut merged = merged;
                    for id in ids {
                        while let Some(joined) = join_seam(&merged, id) {
                            if debug {
                                eprintln!("revolved support merge: the seam of face {id} joined into one edge");
                            }
                            merged = joined;
                        }
                    }
                    let faces = |s: &BrepSolid| s.shells.iter().map(|shell| shell.faces.len()).sum::<usize>();
                    if !merged.validate().is_empty() || faces(&merged) + 1 != faces(&body) {
                        continue;
                    }
                    if debug {
                        eprintln!("revolved support merge: faces {} and {} across parallel {} are one face", ids[0], ids[1], edge.id);
                    }
                    next = Some(merged);
                    break 'search;
                }
            }
        }
        match next {
            Some(merged) => {
                body = merged;
                merged_any = true;
            }
            None => break,
        }
    }
    merged_any.then_some(body)
}
