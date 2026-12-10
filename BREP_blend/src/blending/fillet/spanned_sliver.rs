//! A selected concave chain interrupted by a planar SLIVER the ball spans: a
//! tube swept from a start a little outside the body it is united with shows
//! a sliver of its start cap between the body's wall and its own rim (the
//! media brief's elbow, item C: the tube starts 0.43 short of the body's
//! cylinder, two cap slivers stand over 30% of the closed curve). The ball
//! rides the wall and the tube and never touches the sliver, so the round is
//! the round of the body with the gap under the sliver filled; but no edge
//! runs there between the two supports, and the chain refused "support curve
//! does not reach the end boundary edge".
//!
//! Behind `BREP_FILLET_SPANNED_SLIVER` (default on; `=0` off), and only for a
//! selection that refuses on the body as it came, the round is built on a
//! SCRATCH copy in which the sliver is gone (the consumed-strip recipe,
//! `blend/consumed_ring.rs`): each rim edge of the sliver is dropped onto the
//! wall along the sliver's normal and becomes an edge between the wall and
//! the face beyond the rim, whose own coedge is kept (it only seeds the
//! march; the contacts are solved on the carriers). The parts of the scratch
//! that are out of place lie between the two rails, and the surgery replaces
//! them. The result is accepted only as a valid body in which every sliver
//! lies inside the material.
use super::*;
use super::edges::resolve_edge_by_point;
use crate::topology::CoedgeRecord;

/// `BREP_FILLET_SPANNED_SLIVER` (default on; `=0` off).
pub(super) fn spanned_sliver_on() -> bool {
    switch!(live "BREP_FILLET_SPANNED_SLIVER", true)
}

/// The scratch body and the selection on it.
pub(super) struct Spanned {
    pub scratch: BrepSolid,
    pub points: Vec<Vec3>,
    pub names: Option<Vec<String>>,
    /// Per (edge, first face, second face), the signed radii of the dropped
    /// rim edges, read on the selected edge they continue.
    pub radii: rustc_hash::FxHashMap<(u64, u64, u64), (f64, f64)>,
    /// Points the round's body must hold strictly inside: one in the air
    /// between each sliver and the wall, and points of each sliver's rim (a
    /// ball that does not span the sliver leaves the rim on the boundary).
    pub inside: Vec<Vec3>,
}

fn faces_of_edge(solid: &BrepSolid, edge_id: u64) -> Vec<&FaceRecord> {
    solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .filter(|face| face.loops.iter().flat_map(|lp| &lp.coedges).any(|coedge| coedge.edge_id == edge_id))
        .collect()
}

/// `point` moved along `direction` onto `surface`: the distance moved and the foot.
fn drop_onto(surface: &crate::NurbsSurface, point: Vec3, direction: Vec3) -> Option<(f64, Vec3)> {
    let mut reach = 0.0;
    for _ in 0..40 {
        let at = point.add(direction.scale(reach));
        let foot = crate::project_point_to_surface(surface, at).ok()?;
        let gap = foot.point.sub(at);
        if gap.length() < 1e-8 {
            return Some((reach, at));
        }
        let normal = surface.normal(foot.u, foot.v).ok()?;
        let along = direction.dot(normal);
        if along.abs() < 1e-3 {
            return None;
        }
        reach += gap.dot(normal) / along;
    }
    None
}

/// The scratch for `edge_points` on `solid`, or `None` when no sliver
/// interrupts the selection.
pub(super) fn spanned(solid: &BrepSolid, edge_points: &[Vec3], edge_names: Option<&[String]>, radius: f64) -> Option<Spanned> {
    if !spanned_sliver_on() {
        return None;
    }
    let debug = brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok();
    let picked: Vec<u64> = edge_points.iter().map(|p| resolve_edge_by_point(solid, *p).ok()).collect::<Option<Vec<u64>>>()?;
    let edges: rustc_hash::FxHashMap<u64, &EdgeRecord> = solid.edges.iter().map(|edge| (edge.id, edge)).collect();
    let edge_of = |id: u64| edges.get(&id).copied();
    // A floor runs between two vertices of the selection.
    let picked_vertices: rustc_hash::FxHashSet<u64> = picked.iter().filter_map(|id| edge_of(*id)).flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id]).collect();
    let mut scratch = solid.clone();
    let mut dropped_picks: Vec<u64> = Vec::new();
    let mut added: Vec<(u64, usize)> = Vec::new();
    let mut radii = rustc_hash::FxHashMap::default();
    let mut inside = Vec::new();
    for sliver in solid.shells.iter().flat_map(|shell| &shell.faces) {
        if sliver.loops.len() != 1 || !matches!(sliver.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })) {
            continue;
        }
        let coedges = &sliver.loops[0].coedges;
        let n = coedges.len();
        if !(2..=6).contains(&n) {
            continue;
        }
        // The floor: the one edge of the sliver whose other face (the wall)
        // also bounds a selected edge at each of its ends.
        let Some((floor_at, wall, ends)) = (0..n).find_map(|i| {
            let floor = edge_of(coedges[i].edge_id)?;
            if floor.degenerate || floor.start_vertex_id == floor.end_vertex_id || !picked_vertices.contains(&floor.start_vertex_id) || !picked_vertices.contains(&floor.end_vertex_id) {
                return None;
            }
            let both = faces_of_edge(solid, floor.id);
            let [a, b] = both.as_slice() else { return None };
            let wall = if a.id == sliver.id { *b } else { *a };
            if wall.id == sliver.id {
                return None;
            }
            // The selected edge at each end of the floor, on the wall, not on the sliver.
            let at = |vertex: u64| {
                picked.iter().copied().find(|id| {
                    *id != floor.id
                        && edge_of(*id).is_some_and(|edge| edge.start_vertex_id == vertex || edge.end_vertex_id == vertex)
                        && faces_of_edge(solid, *id).iter().any(|face| face.id == wall.id)
                        && !faces_of_edge(solid, *id).iter().any(|face| face.id == sliver.id)
                })
            };
            Some((i, wall, [at(floor.start_vertex_id)?, at(floor.end_vertex_id)?]))
        }) else { continue };
        let floor = edge_of(coedges[floor_at].edge_id)?;
        // The rim: the sliver's other edges, in loop order after the floor.
        let rim: Vec<&CoedgeRecord> = (1..n).map(|k| &coedges[(floor_at + k) % n]).collect();
        // The sliver's normal, towards the wall: the side on which the rim's
        // middle drops onto the wall within the ball's reach.
        let middle = {
            let edge = edge_of(rim[rim.len() / 2].edge_id)?;
            edge.curve.evaluate(if rim.len() % 2 == 1 { 0.5 * (edge.t0 + edge.t1) } else { if rim[rim.len() / 2].forward { edge.t0 } else { edge.t1 } }).ok()?
        };
        let uv = crate::project_point_to_surface(&sliver.surface, middle).ok()?;
        let plane_normal = sliver.surface.normal(uv.u, uv.v).ok()?;
        let Some(direction) = [plane_normal, plane_normal.scale(-1.0)].into_iter().find(|d| drop_onto(&wall.surface, middle, *d).is_some_and(|(reach, _)| reach > 0.0 && reach < radius)) else {
            if debug {
                eprintln!("spanned sliver: face {} is not within the ball's reach of wall {}", sliver.id, wall.id);
            }
            continue;
        };
        // Each rim edge dropped onto the wall.
        const SAMPLES: usize = 32;
        let mut pieces: Vec<(u64, NurbsCurve, u64)> = Vec::new();
        let mut moved: Vec<(u64, Vec3)> = Vec::new();
        let mut ok = true;
        let mut rim_points: Vec<Vec3> = Vec::new();
        for coedge in &rim {
            let Some(edge) = edge_of(coedge.edge_id) else { ok = false; break };
            let both = faces_of_edge(solid, edge.id);
            let [a, b] = both.as_slice() else { ok = false; break };
            let pad = if a.id == sliver.id { *b } else { *a };
            if pad.id == sliver.id || pad.id == wall.id || edge.degenerate {
                ok = false;
                break;
            }
            let mut points = Vec::with_capacity(SAMPLES + 1);
            let mut parameters = Vec::with_capacity(SAMPLES + 1);
            for k in 0..=SAMPLES {
                let t = edge.t0 + (edge.t1 - edge.t0) * k as f64 / SAMPLES as f64;
                let Some((reach, foot)) = edge.curve.evaluate(t).ok().and_then(|point| drop_onto(&wall.surface, point, direction)) else { ok = false; break };
                if !(reach > -1e-7 && reach < radius) {
                    ok = false;
                    break;
                }
                points.push(foot);
                parameters.push(t);
            }
            if !ok {
                break;
            }
            let Ok(plain) = brep_geometry::interpolate_curve(&points, 3, &parameters) else { ok = false; break };
            // Where the piece continues a selected edge its end tangent is
            // that edge's (the body's own curve, not the drop's: the two
            // stripes' vertex sections are one plane only on one tangent).
            let own = |t: f64| plain.derivatives(t, 1).ok().and_then(|d| d.get(1).copied());
            let (Some(mut start), Some(mut end)) = (own(parameters[0]), own(parameters[SAMPLES])) else { ok = false; break };
            for (vertex, tangent) in [(edge.start_vertex_id, &mut start), (edge.end_vertex_id, &mut end)] {
                let like = if vertex == floor.start_vertex_id { ends[0] } else if vertex == floor.end_vertex_id { ends[1] } else { continue };
                let Some(like) = edge_of(like) else { continue };
                let at = if like.start_vertex_id == vertex { like.t0 } else { like.t1 };
                let Some(theirs) = like.curve.derivatives(at, 1).ok().and_then(|d| d.get(1).copied()).and_then(|d| d.normalized().ok()) else { continue };
                let length = tangent.length();
                *tangent = theirs.scale(if theirs.dot(*tangent) < 0.0 { -length } else { length });
            }
            let Ok(curve) = brep_geometry::interpolate_curve_with_end_tangents(&points, &parameters, start, end) else { ok = false; break };
            for (vertex, point) in [(edge.start_vertex_id, points[0]), (edge.end_vertex_id, points[SAMPLES])] {
                if vertex != floor.start_vertex_id && vertex != floor.end_vertex_id {
                    moved.push((vertex, point));
                }
            }
            // The rim itself: its quarter points and each end that is not on
            // the floor (the ball leaves the pad last at the rim's far point).
            for (k, vertex) in [(0, Some(edge.start_vertex_id)), (SAMPLES / 4, None), (SAMPLES / 2, None), (3 * SAMPLES / 4, None), (SAMPLES, Some(edge.end_vertex_id))] {
                if vertex.is_some_and(|vertex| vertex == floor.start_vertex_id || vertex == floor.end_vertex_id) {
                    continue;
                }
                let Ok(point) = edge.curve.evaluate(parameters[k]) else { ok = false; break };
                rim_points.push(point);
            }
            pieces.push((edge.id, curve, pad.id));
        }
        if !ok || pieces.is_empty() {
            if debug {
                eprintln!("spanned sliver: the rim of face {} does not drop onto wall {} within the ball's reach", sliver.id, wall.id);
            }
            continue;
        }
        // Signed radii of each piece: those of a selected edge on the same wall and pad.
        for (piece, _, pad) in &pieces {
            let Some(like) = ends.iter().copied().chain(picked.iter().copied()).find(|id| {
                let on = faces_of_edge(solid, *id);
                on.len() == 2 && on.iter().any(|f| f.id == wall.id) && on.iter().any(|f| f.id == *pad)
            }) else {
                ok = false;
                break;
            };
            let Some(edge) = edge_of(like) else { ok = false; break };
            let Ok(first) = crate::blend::stations::locate_mate(solid, like, None) else { ok = false; break };
            let Ok(second) = crate::blend::stations::locate_mate(solid, like, Some((first.0.id, first.1))) else { ok = false; break };
            let Ok((rho_first, rho_second)) = crate::blend::stations::signed_radii(edge, first.0, first.2, second.0, second.2, radius) else { ok = false; break };
            radii.insert((*piece, first.0.id, second.0.id), (rho_first, rho_second));
            radii.insert((*piece, second.0.id, first.0.id), (rho_second, rho_first));
        }
        if !ok {
            if debug {
                eprintln!("spanned sliver: a rim edge of face {} has no selected edge on its wall and pad", sliver.id);
            }
            continue;
        }
        // The scratch: the sliver and its floor out, the rim on the wall.
        let mut wall_coedges: Vec<CoedgeRecord> = Vec::new();
        for coedge in &rim {
            let Some((_, curve, _)) = pieces.iter().find(|(id, _, _)| *id == coedge.edge_id) else { ok = false; break };
            let traversal = if coedge.forward { Some(curve.clone()) } else { curve.reversed().ok() };
            let Some(pcurve) = traversal.and_then(|traversal| crate::build_pcurve_on_surface(&wall.surface, &traversal).ok()) else { ok = false; break };
            wall_coedges.push(CoedgeRecord { id: coedge.id, edge_id: coedge.edge_id, forward: coedge.forward, pcurve });
        }
        if !ok {
            continue;
        }
        for shell in &mut scratch.shells {
            shell.faces.retain(|face| face.id != sliver.id);
            for face in shell.faces.iter_mut().filter(|face| face.id == wall.id) {
                for lp in &mut face.loops {
                    if let Some(i) = lp.coedges.iter().position(|coedge| coedge.edge_id == floor.id) {
                        lp.coedges.splice(i..=i, wall_coedges.iter().cloned());
                    }
                }
            }
        }
        scratch.edges.retain(|edge| edge.id != floor.id);
        for (id, curve, _) in &pieces {
            if let Some(edge) = scratch.edges.iter_mut().find(|edge| edge.id == *id) {
                edge.curve = curve.clone();
            }
        }
        for (vertex, point) in moved {
            if let Some(record) = scratch.vertices.iter_mut().find(|record| record.id == vertex) {
                record.point = point;
            }
        }
        // A point in the air between the sliver and the wall, and the rim.
        let on_sliver = middle.add(floor.curve.evaluate(0.5 * (floor.t0 + floor.t1)).ok()?).scale(0.5);
        let (reach, _) = drop_onto(&wall.surface, on_sliver, direction)?;
        inside.push(on_sliver.add(direction.scale(0.5 * reach)));
        inside.extend(rim_points);
        dropped_picks.push(floor.id);
        let like = picked.iter().position(|id| *id == ends[0])?;
        added.extend(pieces.iter().map(|(id, _, _)| (*id, like)));
        if debug {
            eprintln!("spanned sliver: face {} between wall {} and {} rim edge(s) is spanned; floor edge {} out", sliver.id, wall.id, pieces.len(), floor.id);
        }
    }
    if added.is_empty() {
        return None;
    }
    let mut points = Vec::new();
    let mut names = edge_names.map(|_| Vec::new());
    for (k, id) in picked.iter().enumerate() {
        if dropped_picks.contains(id) {
            continue;
        }
        points.push(edge_points[k]);
        if let (Some(names), Some(given)) = (names.as_mut(), edge_names) {
            names.push(given.get(k).cloned().unwrap_or_default());
        }
    }
    // A dropped piece's wall takes the name of the pick it continues, numbered
    // (`_1`, `_2`, ...) as split pieces are: no two walls share a name.
    let mut pieces_of: rustc_hash::FxHashMap<usize, usize> = rustc_hash::FxHashMap::default();
    for (id, like) in added {
        let edge = scratch.edges.iter().find(|edge| edge.id == id)?;
        points.push(edge.curve.evaluate(0.5 * (edge.t0 + edge.t1)).ok()?);
        if let (Some(names), Some(given)) = (names.as_mut(), edge_names) {
            let count = pieces_of.entry(like).or_insert(0);
            *count += 1;
            names.push(given.get(like).map(|name| format!("{name}_{count}")).unwrap_or_default());
        }
    }
    Some(Spanned { scratch, points, names, radii, inside })
}

/// The round of a selection a sliver interrupts, built on the scratch: `None`
/// when there is no such sliver, the scratch round refuses, or its body is
/// not one in which the ball spans every sliver.
pub(super) fn round_over(solid: &BrepSolid, edge_points: &[Vec3], edge_names: Option<&[String]>, radius: f64, name: Option<&str>) -> Option<BrepSolid> {
    let debug = brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok();
    let found = {
        let _timing = crate::blend::BlendTimer::start("timing.spanned_sliver_scan_ms");
        spanned(solid, edge_points, edge_names, radius)
    };
    let Spanned { scratch, points, names, radii, inside } = found?;
    let _timing = crate::blend::BlendTimer::start("timing.spanned_sliver_round_ms");
    let (built, hits) = crate::blend::with_signed_radii(radii, || super::edges::fillet_edges_on_supports(&scratch, &points, names.as_deref(), radius, false, name, true));
    let built = match built {
        Ok(built) => built,
        Err(refusal) => {
            if debug {
                eprintln!("spanned sliver: the scratch round refused ({refusal}); supplied radii taken {hits} time(s)");
            }
            return None;
        }
    };
    if hits == 0 {
        if debug {
            eprintln!("spanned sliver: the supplied radii were never taken");
        }
        return None;
    }
    let issues = built.validate();
    if !issues.is_empty() {
        if debug {
            eprintln!("spanned sliver: the built body does not validate: {issues:?}");
        }
        return None;
    }
    for point in &inside {
        let class = crate::classify_point(*point, &built, 1e-7).ok().map(|found| found.class);
        if class != Some(crate::PointClass::In) {
            if debug {
                eprintln!("spanned sliver: ({:.6},{:.6},{:.6}) is {class:?} in the round's body: the ball does not span the sliver", point.x, point.y, point.z);
            }
            return None;
        }
    }
    crate::blend::record_count("count.fillet.spanned_sliver", 1);
    Some(built)
}
