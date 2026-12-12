//! A selected edge that an earlier blend of the same selection consumed
//! (`BREP_FILLET_CONSUMED_EDGE_TRIM`, default on since
//! 0.38.0).
//!
//! The sequential build blends the selection one edge at a time and finds
//! each edge again on the evolving body by its pick point. On a cylinder
//! and sphere union (a cylinder r 5 united with a
//! sphere r 5 at (3.77, 0, 0); the bottom/sphere arc and the short rim piece
//! from the arc's end to the cylinder's seam vertex, wrap off) the arc's
//! concave blend comes first, and its contact on the bottom face (the circle
//! of radius sqrt((5 + r)^2 - r^2) about the sphere's foot) takes the part of
//! the bottom face the rim blend would stand on along the whole selected
//! piece. The rim's pick point then lies inside that blend, and the edge that
//! does the rim's work there is the crease between the wall and the arc
//! blend, joined smoothly to what is left of the rim. Filleting those edges
//! rolls the ball on the wall and the arc blend, as it must, but the network
//! cannot end that blend inside the selection: the join where the ball's
//! contact passes from the arc blend back onto the bottom face lies past the
//! selection's end (about 9 degrees past the seam at r 1.0), so it runs the
//! blend round the whole rim.
//!
//! Here the edges that replaced the consumed one are filleted as the kernel
//! builds them, and only the material that blend removes on the selection's
//! side of the plane through the selection's end, normal to the original
//! edge there, is taken from the evolving body: the blend ends on that plane
//! with a flat cap, as a fillet of the rim piece alone ends at the seam
//! vertex. The result is accepted only if it validates, the volumes agree and
//! the one new face is the cap on that plane; anything else keeps the
//! refusal.

use crate::topology::EdgeRecord;
use crate::{BooleanOperation, BooleanOptions, BrepSolid, Vec3};

/// `BREP_FILLET_CONSUMED_EDGE_TRIM` (default on): see the module note.
pub(super) fn enabled() -> bool {
    switch!(live "BREP_FILLET_CONSUMED_EDGE_TRIM", true)
}

/// `BREP_FILLET_CONSUMED_EDGE_RESEAM` (default on since 0.38.0;
/// `=0` restores the old path): the consumed-edge trim
/// at the radii where the earlier blend reaches past the selection's end.
///
/// On the cylinder and sphere union of the module note, from r 1.4 the arc
/// blend's footprint on the bottom face reaches the cylinder's seam vertex
/// (it meets the rim at x = (14.2129 - 10 r) / 7.54, the seam at r 1.421):
/// - the trimmed body can expose a patch of a face the blend's whole round
///   shaved back to (the sphere, under the arc blend near the arc's end),
///   cut from that face as a separate face on its surface. The trim merges it
///   back into its same-surface neighbour before it counts the new faces.
/// - above r 1.421 the arc blend alone runs over the seam vertex and builds
///   only on the re-seamed body, whose seam move re-cuts the rim; the
///   selection holds one of the two pieces. The re-seam then keeps the
///   selection's pick point and gives this trim the selection's extent: its
///   end at the old seam vertex is the stop, whether or not a vertex there
///   survives the earlier blend.
///
/// Anything that does not fit keeps today's refusal.
pub(super) fn reseam_enabled() -> bool {
    switch!(live "BREP_FILLET_CONSUMED_EDGE_RESEAM", true)
}

thread_local! {
    static ACTIVE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// Per pick point (its bits): the selection's end the trim stops at and
    /// its other end, set by the re-seam for the round on its scratch body.
    static EXTENTS: std::cell::RefCell<Vec<([u64; 3], Vec3, Vec3)>> = const { std::cell::RefCell::new(Vec::new()) };
}

fn key(point: Vec3) -> [u64; 3] {
    [point.x.to_bits(), point.y.to_bits(), point.z.to_bits()]
}

/// Runs `round` with `extents` (pick point, stop, other end) registered.
pub(super) fn with_extents<T>(extents: &[(Vec3, Vec3, Vec3)], round: impl FnOnce() -> T) -> T {
    let entries: Vec<_> = extents.iter().map(|(pick, stop, far)| (key(*pick), *stop, *far)).collect();
    let previous = EXTENTS.with(|cell| cell.replace(entries));
    let out = round();
    EXTENTS.with(|cell| cell.replace(previous));
    out
}

/// The registered (stop, other end) of the selection picked at `point`.
pub(super) fn extent_for(point: Vec3) -> Option<(Vec3, Vec3)> {
    let wanted = key(point);
    EXTENTS.with(|cell| cell.borrow().iter().find(|entry| entry.0 == wanted).map(|entry| (entry.1, entry.2)))
}

/// The parameter of `edge` nearest `point`: dense samples, then a bracketed
/// golden-section refinement.
fn parameter_of(edge: &EdgeRecord, point: Vec3) -> Option<f64> {
    const COUNT: usize = 2000;
    let distance = |t: f64| edge.curve.evaluate(t).ok().map(|p| p.sub(point).length()).unwrap_or(f64::INFINITY);
    let step = (edge.t1 - edge.t0) / COUNT as f64;
    let best = (0..=COUNT).min_by(|a, b| distance(edge.t0 + *a as f64 * step).total_cmp(&distance(edge.t0 + *b as f64 * step)))?;
    let (mut low, mut high) = ((edge.t0 + (best as f64 - 1.0) * step).max(edge.t0), (edge.t0 + (best as f64 + 1.0) * step).min(edge.t1));
    let ratio = 0.5 * (5.0_f64.sqrt() - 1.0);
    for _ in 0..80 {
        let (a, b) = (high - ratio * (high - low), low + ratio * (high - low));
        if distance(a) <= distance(b) {
            high = b;
        } else {
            low = a;
        }
    }
    Some(0.5 * (low + high))
}

/// Of `candidates` (faces of `result` with no known name), those still in
/// `result` that carry, bit for bit and in the same sense, the surface of a
/// known face they share an edge with.
fn cosurface_pieces(result: &BrepSolid, known: &[String], candidates: &[u64]) -> Vec<u64> {
    let faces: Vec<_> = result.shells.iter().flat_map(|s| &s.faces).collect();
    let edge_ids = |face: &crate::topology::FaceRecord| -> Vec<u64> { face.loops.iter().flat_map(|lp| &lp.coedges).map(|c| c.edge_id).collect() };
    candidates
        .iter()
        .copied()
        .filter(|id| {
            faces.iter().find(|f| f.id == *id).is_some_and(|face| {
                let own = edge_ids(face);
                faces.iter().any(|other| {
                    other.id != face.id
                        && other.name.as_ref().is_some_and(|n| known.iter().any(|k| k == n))
                        && other.same_sense == face.same_sense
                        && crate::blend::same_surface(&other.surface, &face.surface)
                        && edge_ids(other).iter().any(|e| own.contains(e))
                })
            })
        })
        .collect()
}

/// `result` with each of its faces that carry no known name and do not lie
/// on the stop plane offered for merging with its known neighbours (faces
/// sharing an edge with it); `merge_faces_within` joins only those on the
/// same surface. `None` when a merge refuses.
fn merge_split_faces(result: &BrepSolid, known: &[String], off_plane: &[u64], say: &dyn Fn(String)) -> Option<BrepSolid> {
    let faces: Vec<_> = result.shells.iter().flat_map(|s| &s.faces).collect();
    let edge_ids = |face: &crate::topology::FaceRecord| -> Vec<u64> { face.loops.iter().flat_map(|lp| &lp.coedges).map(|c| c.edge_id).collect() };
    let mut merged = result.clone();
    for id in off_plane {
        let face = faces.iter().find(|f| f.id == *id)?;
        let own = edge_ids(face);
        let mates: Vec<u64> = faces
            .iter()
            .filter(|other| other.id != face.id && other.name.as_ref().is_some_and(|n| known.iter().any(|k| k == n)))
            .filter(|other| edge_ids(other).iter().any(|e| own.contains(e)))
            .map(|other| other.id)
            .collect();
        if mates.is_empty() {
            say(format!("new face {:?} has no known neighbour", face.name));
            return None;
        }
        let mut group = mates;
        group.push(face.id);
        match crate::merge_faces_within(&merged, 1e-9, &group) {
            Ok((body, _)) => merged = body,
            Err(refusal) => {
                say(format!("merging new face {:?} refused: {}", face.name, refusal.message));
                return None;
            }
        }
    }
    Some(merged)
}

fn debug() -> bool {
    brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok()
}

fn faces_of(solid: &BrepSolid, edge_id: u64) -> Vec<(u64, Option<String>)> {
    solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .filter(|face| face.loops.iter().any(|lp| lp.coedges.iter().any(|c| c.edge_id == edge_id)))
        .map(|face| (face.id, face.name.clone()))
        .collect()
}

fn samples(edge: &EdgeRecord, count: usize) -> Option<Vec<Vec3>> {
    (0..=count)
        .map(|i| edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * i as f64 / count as f64).ok())
        .collect()
}

fn volume(solid: &BrepSolid) -> Option<f64> {
    crate::solid_mass_properties(solid).ok().map(|m| m.volume)
}

fn vertex_point(solid: &BrepSolid, id: u64) -> Option<Vec3> {
    solid.vertices.iter().find(|v| v.id == id).map(|v| v.point)
}

/// The sequential step for a selected edge `original_edge` (an edge of
/// `original`, picked at `pick`) whose pick point no longer finds an edge on
/// `evolved`. `None` when this is not that case or the result fails its
/// checks.
#[allow(clippy::too_many_arguments)]
pub(super) fn round_consumed(
    original: &BrepSolid,
    evolved: &BrepSolid,
    original_edge: u64,
    pick: Vec3,
    radius: f64,
    edge_name: Option<&str>,
    name: Option<&str>,
) -> Option<BrepSolid> {
    if ACTIVE.with(|a| a.get()) {
        return None;
    }
    // The selection's extent, when the re-seam registered one for this pick.
    let extent = if reseam_enabled() { extent_for(pick) } else { None };
    ACTIVE.with(|a| a.set(true));
    let built = round_consumed_inner(original, evolved, original_edge, extent, radius, edge_name, name);
    ACTIVE.with(|a| a.set(false));
    built
}

fn round_consumed_inner(
    original: &BrepSolid,
    evolved: &BrepSolid,
    original_edge: u64,
    extent: Option<(Vec3, Vec3)>,
    radius: f64,
    edge_name: Option<&str>,
    name: Option<&str>,
) -> Option<BrepSolid> {
    let say = |text: String| {
        if debug() {
            eprintln!("consumed edge trim: {text}");
        }
    };
    let edge = original.edges.iter().find(|e| e.id == original_edge)?;
    let mates = faces_of(original, original_edge);
    let [(_, Some(name_a)), (_, Some(name_b))] = mates.as_slice() else {
        say(format!("edge {original_edge} has no two named faces"));
        return None;
    };
    const N: usize = 200;
    // With a registered extent the path is the edge between its two ends,
    // starting at the other end and ending at the stop.
    let path = match extent {
        Some((stop, far)) => {
            let (ts, tf) = (parameter_of(edge, stop)?, parameter_of(edge, far)?);
            (0..=N).map(|i| edge.curve.evaluate(tf + (ts - tf) * i as f64 / N as f64).ok()).collect::<Option<Vec<_>>>()?
        }
        None => samples(edge, N)?,
    };
    let scale = path.iter().fold(0.0_f64, |m, p| m.max(p.length())).max(1.0);
    let on_path = |point: Vec3| -> (usize, f64) {
        path.iter()
            .enumerate()
            .map(|(i, p)| (i, p.sub(point).length()))
            .fold((0, f64::INFINITY), |best, item| if item.1 < best.1 { item } else { best })
    };
    // Names the evolving body had before: faces the earlier steps created
    // are the ones the original solid does not carry.
    let original_names: Vec<String> =
        original.shells.iter().flat_map(|s| &s.faces).filter_map(|f| f.name.clone()).collect();
    // The edges doing the consumed edge's work: face A (one of its two faces)
    // against face B or a face an earlier step created, whose midpoint lies
    // over the interior of the original edge within 2r of it.
    let mut seeds: Vec<(u64, Vec3)> = Vec::new();
    let mut paired_edges: Vec<u64> = Vec::new();
    for candidate in &evolved.edges {
        if candidate.degenerate {
            continue;
        }
        let names: Vec<String> = faces_of(evolved, candidate.id).into_iter().filter_map(|(_, n)| n).collect();
        if names.len() != 2 {
            continue;
        }
        // One face is A or B; the other is the other of the two, or a face
        // an earlier step created.
        let created = |n: &str| !original_names.iter().any(|m| m == n);
        let paired = [(0, 1), (1, 0)].into_iter().any(|(i, j)| {
            let (own, other) = (names[i].as_str(), names[j].as_str());
            (own == name_a.as_str() && (other == name_b.as_str() || created(other)))
                || (own == name_b.as_str() && (other == name_a.as_str() || created(other)))
        });
        if !paired {
            continue;
        }
        paired_edges.push(candidate.id);
        let Ok(mid) = candidate.curve.evaluate(0.5 * (candidate.t0 + candidate.t1)) else { continue };
        let (index, distance) = on_path(mid);
        if index == 0 || index == N || distance > 2.0 * radius {
            continue;
        }
        seeds.push((candidate.id, mid));
    }
    if seeds.is_empty() {
        say("no edge does the consumed edge's work".into());
        return None;
    }
    // The selection's end: the original edge's end that is still a vertex of
    // a seed edge. Exactly one.
    let ends = [path[0], path[N]];
    let tolerance = 1e-7 * scale;
    let kept: Vec<usize> = if extent.is_some() {
        // The registered stop is the path's last point; it need not survive
        // as a vertex (the earlier blend may run over it).
        vec![1]
    } else {
        (0..2)
            .filter(|&slot| {
                seeds.iter().any(|(id, _)| {
                    evolved.edges.iter().find(|e| e.id == *id).is_some_and(|e| {
                        [e.start_vertex_id, e.end_vertex_id]
                            .into_iter()
                            .filter_map(|v| vertex_point(evolved, v))
                            .any(|p| p.sub(ends[slot]).length() <= tolerance)
                    })
                })
            })
            .collect()
    };
    let [slot] = kept.as_slice() else {
        say(format!("{} of the original ends survive", kept.len()));
        return None;
    };
    let stop = match extent {
        Some((registered, _)) => registered,
        None => ends[*slot],
    };
    // The cap plane is normal to the original edge at the stop: its tangent
    // there, by a chord a millionth of the edge long.
    let h = 1e-6 * (edge.t1 - edge.t0);
    let inward = if let Some((stop_point, _)) = extent {
        let ts = parameter_of(edge, stop_point)?;
        let toward = path[N - 1];
        let step = if toward.sub(edge.curve.evaluate(ts + h).ok()?).length() < toward.sub(edge.curve.evaluate(ts - h).ok()?).length() { h } else { -h };
        edge.curve.evaluate(ts + step).ok()?.sub(edge.curve.evaluate(ts).ok()?)
    } else if *slot == 0 {
        edge.curve.evaluate(edge.t0 + h).ok()?.sub(edge.curve.evaluate(edge.t0).ok()?)
    } else {
        edge.curve.evaluate(edge.t1 - h).ok()?.sub(edge.curve.evaluate(edge.t1).ok()?)
    }
    .normalized()
    .ok()?;
    say(format!("seeds {:?}, stop {stop:?}, inward {inward:?}", seeds.iter().map(|s| s.0).collect::<Vec<_>>()));

    // The blend of the seeds as the kernel builds it (it may run on past the
    // stop: that is what the trim takes back).
    // The kernel rounds the replacement edges only as the whole smooth chain
    // they lie on (wall against the bottom or the earlier blend), as the
    // feature's tangent chain gives it: widen the seeds along it.
    let tangent_at = |e: &EdgeRecord, at_start: bool| -> Option<Vec3> {
        let h = 1e-4 * (e.t1 - e.t0);
        let (a, b) = if at_start { (e.t0, e.t0 + h) } else { (e.t1, e.t1 - h) };
        e.curve.evaluate(b).ok()?.sub(e.curve.evaluate(a).ok()?).normalized().ok()
    };
    let mut chain: Vec<u64> = seeds.iter().map(|s| s.0).collect();
    loop {
        let mut grown = false;
        for &id in &paired_edges {
            if chain.contains(&id) {
                continue;
            }
            let Some(next) = evolved.edges.iter().find(|e| e.id == id) else { continue };
            let joins = chain.iter().any(|member| {
                let Some(edge) = evolved.edges.iter().find(|e| e.id == *member) else { return false };
                [(edge.start_vertex_id, true), (edge.end_vertex_id, false)].into_iter().any(|(v, own_start)| {
                    [(next.start_vertex_id, true), (next.end_vertex_id, false)].into_iter().any(|(w, next_start)| {
                        v == w && matches!((tangent_at(edge, own_start), tangent_at(next, next_start)), (Some(a), Some(b)) if a.dot(b) <= -(1.0 - 1e-6))
                    })
                })
            });
            if joins {
                chain.push(id);
                grown = true;
            }
        }
        if !grown {
            break;
        }
    }
    say(format!("smooth chain {chain:?}"));
    let points: Vec<Vec3> = chain
        .iter()
        .filter_map(|id| evolved.edges.iter().find(|e| e.id == *id))
        .filter_map(|e| e.curve.evaluate(0.5 * (e.t0 + e.t1)).ok())
        .collect();
    // A fresh round: the outer round's seam-ball stop (armed, and perhaps
    // already tripped by the network that refused this selection) must not
    // stop this one.
    let round_points = |points: &[Vec3]| {
        let names: Option<Vec<String>> = edge_name.map(|n| vec![n.to_string(); points.len()]);
        crate::blend::network::with_seam_ball_stop(crate::blend::network::SeamBallStop::Off, || {
            super::analyze::with_own_rollover_only(|| {
                super::edges::as_outer_fillet(|| super::edges::fillet_edges(evolved, points, names.as_deref(), radius, false, name))
            })
        })
        .0
    };
    let rounded = match round_points(&points) {
        Ok(body) => body,
        Err(refusal) => {
            say(format!("the seeds' blend refused: {}", refusal.message));
            // With `BREP_FILLET_CONSUMED_EDGE_RESEAM`, the seeds alone, when
            // the chain they lie on is more than they are.
            let seed_points: Vec<Vec3> = seeds.iter().map(|seed| seed.1).collect();
            if !(reseam_enabled() && chain.len() > seeds.len()) {
                return None;
            }
            match round_points(&seed_points) {
                Ok(body) => {
                    say("the seeds alone round".into());
                    body
                }
                Err(refusal) => {
                    say(format!("the seeds alone refused too: {}", refusal.message));
                    return None;
                }
            }
        }
    };
    // The box over the seeds, padded by 2r, cut at the stop plane.
    let mut low = stop;
    let mut high = stop;
    for (id, _) in &seeds {
        let seed = evolved.edges.iter().find(|e| e.id == *id)?;
        for p in samples(seed, 32)? {
            low = Vec3::new(low.x.min(p.x), low.y.min(p.y), low.z.min(p.z));
            high = Vec3::new(high.x.max(p.x), high.y.max(p.y), high.z.max(p.z));
        }
    }
    let pad = 2.0 * radius + 1e-3 * scale;
    let low = low.sub(Vec3::new(pad, pad, pad));
    let size = high.sub(low).add(Vec3::new(pad, pad, pad));
    let bounds = crate::make_box_brep(low, size.x, size.y, size.z).ok()?;
    let options = BooleanOptions::default();
    let near = crate::boolean_operation(evolved, &bounds, BooleanOperation::Intersect, &options).ok()?;
    let side = match crate::solid_piece_by_plane(&near, stop, inward, true, 2.0) {
        Ok(Some(piece)) => piece,
        other => {
            say(format!("the stop plane cut gave {:?}", other.map(|p| p.is_some())));
            return None;
        }
    };
    let removed = match crate::boolean_operation(&side, &rounded, BooleanOperation::Subtract, &options) {
        Ok(piece) => piece,
        Err(refusal) => {
            say(format!("the removed piece refused: {}", refusal.message));
            return None;
        }
    };
    let removed_volume = volume(&removed)?;
    if !(removed_volume > 0.0) {
        say(format!("the removed piece has volume {removed_volume}"));
        return None;
    }
    let mut result = match crate::boolean_operation(evolved, &removed, BooleanOperation::Subtract, &options) {
        Ok(body) => body,
        Err(refusal) => {
            say(format!("the trim refused: {}", refusal.message));
            return None;
        }
    };
    // Checks: it validates, the volumes add up, and the one face with a name
    // the evolving body and the seeds' blend do not carry is a plane through
    // the stop (the cap).
    let issues = result.validate();
    if !issues.is_empty() {
        say(format!("the trimmed body does not validate: {issues:?}"));
        return None;
    }
    let (before, after) = (volume(evolved)?, volume(&result)?);
    if (before - after - removed_volume).abs() > 1e-6 * (1.0 + before) {
        say(format!("volumes disagree: {before} - {after} != {removed_volume}"));
        return None;
    }
    let known: Vec<String> = evolved
        .shells
        .iter()
        .chain(rounded.shells.iter())
        .flat_map(|s| &s.faces)
        .filter_map(|f| f.name.clone())
        .collect();
    // A new face off the stop plane may be a split piece of a known face the
    // seeds' round shaved back to (`BREP_FILLET_CONSUMED_EDGE_RESEAM`): it
    // merges into that face first; a piece the merge declines that lies on
    // the very surface (bit for bit, same sense) of a known face it borders
    // is kept as that face's split piece.
    let mut split_pieces: Vec<u64> = Vec::new();
    if reseam_enabled() {
        let on_stop_plane = |body: &BrepSolid, face: &crate::topology::FaceRecord| {
            face.loops.iter().flat_map(|lp| &lp.coedges).all(|c| {
                body.edges.iter().find(|e| e.id == c.edge_id).is_some_and(|e| {
                    [e.start_vertex_id, e.end_vertex_id]
                        .into_iter()
                        .all(|v| vertex_point(body, v).is_some_and(|p| p.sub(stop).dot(inward).abs() <= 1e-6 * scale))
                })
            })
        };
        let off_plane: Vec<u64> = result
            .shells
            .iter()
            .flat_map(|s| &s.faces)
            .filter(|f| !f.name.as_ref().is_some_and(|n| known.iter().any(|k| k == n)) && !on_stop_plane(&result, f))
            .map(|f| f.id)
            .collect();
        if !off_plane.is_empty() {
            if let Some(merged) = merge_split_faces(&result, &known, &off_plane, &say) {
                result = merged;
            }
            split_pieces = cosurface_pieces(&result, &known, &off_plane);
            say(format!("split pieces kept on a known face's surface: {split_pieces:?}"));
        }
    }
    let vertices = result.vertices.clone();
    let edges = result.edges.clone();
    let mut caps = 0;
    for face in result.shells.iter_mut().flat_map(|s| s.faces.iter_mut()) {
        if face.name.as_ref().is_some_and(|n| known.iter().any(|k| k == n)) || split_pieces.contains(&face.id) {
            continue;
        }
        let on_plane = face.loops.iter().flat_map(|lp| &lp.coedges).all(|c| {
            edges.iter().find(|e| e.id == c.edge_id).is_some_and(|e| {
                [e.start_vertex_id, e.end_vertex_id].into_iter().all(|v| {
                    vertices.iter().find(|x| x.id == v).is_some_and(|x| x.point.sub(stop).dot(inward).abs() <= 1e-6 * scale)
                })
            })
        });
        if !on_plane {
            say(format!("new face {:?} is not on the stop plane", face.name));
            return None;
        }
        caps += 1;
        face.name = edge_name.or(name).map(|n| format!("{n}:CAP"));
    }
    if caps != 1 {
        say(format!("{caps} cap faces"));
        return None;
    }
    say(format!("built: removed {removed_volume:.9}, volume {after:.9}"));
    Some(result)
}
