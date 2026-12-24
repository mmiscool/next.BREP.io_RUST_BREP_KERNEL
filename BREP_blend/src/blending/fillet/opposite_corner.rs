//! Picked edges that meet at a vertex without sharing a face there.
//!
//! No ball rolls from one such edge to the other. Where the body falls away
//! past the corner along both edges, each blend runs out through it as it
//! would alone, and the two trim each other. Where an edge runs straight on, or
//! the body flares out past its end, a lone blend can only stop on a wall
//! there, and the selection is left to the other compositions. The selection
//! is split at those vertices, each part is built on the whole body by the
//! lane that suits it, and the parts are intersected (convex) or united
//! (concave). A lone blend that does not leave the body at the corner is cut
//! square at both its ends; wherever that leaves a wall though the body falls
//! away past the end, a cutter of that blend is run on through it besides. It
//! may leave the material on the way but never enter it again: something
//! standing inside the added reach refuses the blend.
use super::*;
use crate::blend::free_end_reach::runs_on_smoothly;

fn enabled() -> bool {
    crate::switch!("BREP_FILLET_OPPOSITE_CORNER", true)
}

/// The picks in parts, in input order: two picks are in one part where they
/// share a vertex and a face, directly or through other picks. `None` where
/// the selection is one part, or where a blend does not run out at a corner
/// between two parts.
fn parts(solid: &BrepSolid, ids: &[u64], convex: bool, radius: f64) -> Option<Vec<Vec<usize>>> {
    let picked: Vec<_> = ids.iter().map(|id| solid.edges.iter().find(|edge| edge.id == *id)).collect::<Option<_>>()?;
    let faces: Vec<Vec<u64>> = ids
        .iter()
        .map(|id| {
            let uses = |face: &&crate::topology::FaceRecord| face.loops.iter().flat_map(|loop_record| &loop_record.coedges).any(|coedge| coedge.edge_id == *id);
            solid.shells.iter().flat_map(|shell| &shell.faces).filter(uses).map(|face| face.id).collect()
        })
        .collect();
    let shared_vertices = |a: usize, b: usize| {
        let ends = [picked[b].start_vertex_id, picked[b].end_vertex_id];
        [picked[a].start_vertex_id, picked[a].end_vertex_id].into_iter().filter(move |vertex| ends.contains(vertex))
    };
    let mut part: Vec<usize> = (0..ids.len()).collect();
    for a in 0..ids.len() {
        for b in a + 1..ids.len() {
            if shared_vertices(a, b).next().is_some() && faces[a].iter().any(|face| faces[b].contains(face)) {
                let (keep, drop) = (part[a].min(part[b]), part[a].max(part[b]));
                part.iter_mut().filter(|root| **root == drop).for_each(|root| *root = keep);
            }
        }
    }
    for a in 0..ids.len() {
        for b in a + 1..ids.len() {
            for vertex in shared_vertices(a, b).filter(|_| part[a] != part[b]) {
                if ![a, b].into_iter().all(|index| runs_out(solid, picked[index], vertex, convex, radius)) {
                    return None;
                }
            }
        }
    }
    let mut roots = part.clone();
    roots.sort_unstable();
    roots.dedup();
    (roots.len() > 1).then(|| roots.iter().map(|root| (0..ids.len()).filter(|&index| part[index] == *root).collect()).collect())
}

/// Whether the line of `edge` on past `vertex` leaves the material (a convex
/// edge) or enters it (a concave one), read a hundredth of the blend's size on.
fn runs_out(solid: &BrepSolid, edge: &crate::topology::EdgeRecord, vertex: u64, convex: bool, radius: f64) -> bool {
    let Some(corner) = solid.vertices.iter().find(|other| other.id == vertex) else { return false };
    let Ok(back) = crate::blend::network::tangent_away_from(edge, vertex) else { return false };
    let Some(resolution) = crate::Resolution::of(&[solid]) else { return false };
    let ahead = corner.point.sub(back.scale(0.01 * radius));
    let want = if convex { crate::PointClass::Out } else { crate::PointClass::In };
    crate::classify_point(ahead, solid, resolution.r).is_ok_and(|found| found.class == want)
}

/// Whether a blend in `built` ends on a wall of its own `past` the picked
/// `edge`'s `vertex`: a face square to the edge there with a side that runs
/// through what was material (convex) or air (concave).
fn wall_stands(solid: &BrepSolid, built: &BrepSolid, edge: &crate::topology::EdgeRecord, vertex: u64, past: f64, convex: bool) -> Result<bool, KernelRefusal> {
    let read = "opposite_corner_wall";
    let lost = || KernelRefusal::internal(KernelStage::Refine, read, "blend: a corner of the selection is not on the body".to_string());
    let r = crate::Resolution::of(&[solid]).ok_or_else(lost)?.r;
    let corner = solid.vertices.iter().find(|other| other.id == vertex).ok_or_else(lost)?.point;
    let along = crate::blend::network::tangent_away_from(edge, vertex)?;
    let corner = corner.sub(along.scale(past));
    let inside = if convex { crate::PointClass::In } else { crate::PointClass::Out };
    for face in built.shells.iter().flat_map(|shell| &shell.faces) {
        let mut middles = Vec::new();
        let mut square = true;
        for coedge in face.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
            let side = built.edges.iter().find(|side| side.id == coedge.edge_id).ok_or_else(lost)?;
            let at = |share: f64| side.curve.evaluate(side.t0 + share * (side.t1 - side.t0)).or_refuse(KernelStage::Refine, read);
            for share in [0.0, 0.25, 0.5, 0.75] {
                square &= at(share)?.sub(corner).dot(along).abs() <= r;
            }
            if !square {
                break;
            }
            middles.push(at(0.5)?);
        }
        if !square {
            continue;
        }
        for middle in middles {
            if crate::classify_point(middle, solid, r).or_refuse(KernelStage::Refine, read)?.class == inside {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// Whether a cutter of `edge`'s blend run on by `reach` past `vertex` could
/// meet the body again: a face inside the added reach that looks back at the
/// edge (convex; away from it where the blend adds material).
///
/// The reach is read as a box about the edge's line: from the line in to the
/// chord between the blend's two contacts, as wide as the contacts stand
/// apart. A face counts by the box of its control hull in the same frame, so
/// one that only comes near may count, and one inside always does.
fn something_ahead(solid: &BrepSolid, edge: &crate::topology::EdgeRecord, vertex: u64, reach: f64, radius: f64, convex: bool) -> Result<bool, KernelRefusal> {
    let read = "opposite_corner_ahead";
    let lost = || KernelRefusal::internal(KernelStage::Refine, read, "blend: a corner of the selection is not on the body".to_string());
    let r = crate::Resolution::of(&[solid]).ok_or_else(lost)?.r;
    let corner = solid.vertices.iter().find(|other| other.id == vertex).ok_or_else(lost)?.point;
    let ahead = crate::blend::network::tangent_away_from(edge, vertex)?.scale(-1.0);
    let (_, mates) = super::analyze::edge_and_faces(solid, edge.id)?;
    let [first, second] = mates[..] else { return Ok(true) };
    let outward = |face: &crate::topology::FaceRecord| -> Result<Vec3, KernelRefusal> {
        let foot = crate::project_point_to_surface(&face.surface, corner).or_refuse(KernelStage::Refine, read)?;
        let normal = face.surface.normal(foot.u, foot.v).or_refuse(KernelStage::Refine, read)?;
        Ok(if face.same_sense { normal } else { normal.scale(-1.0) })
    };
    let (n1, n2) = (outward(first)?, outward(second)?);
    let Ok(out) = n1.add(n2).normalized() else { return Ok(true) };
    let inward = out.scale(if convex { -1.0 } else { 1.0 });
    let Ok(side) = ahead.cross(inward).normalized() else { return Ok(true) };
    // Half the angle the two normals make: the contacts stand r tan(half) off.
    let (sin, cos) = (n1.sub(n2).length() / 2.0, n1.add(n2).length() / 2.0);
    let setback = radius * sin / cos;
    // A curved edge's cutter leaves the line by less than it runs on.
    let stray = if edge.curve.straight_segment(r).is_some() { 0.0 } else { reach };
    let low = [0.0, -stray, -setback * cos - stray];
    let high = [reach, setback * sin + stray, setback * cos + stray];
    let axes = [ahead, inward, side];
    for face in solid.shells.iter().flat_map(|shell| &shell.faces) {
        if face.id == first.id || face.id == second.id {
            continue;
        }
        let mut hull: Vec<&crate::Vec4> = Vec::new();
        for coedge in face.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
            hull.extend(&solid.edges.iter().find(|bound| bound.id == coedge.edge_id).ok_or_else(lost)?.curve.control_points);
        }
        if let Some(crate::AnalyticSurface::Plane { .. }) = face.surface.analytic() {
            let turned = outward(face)?.dot(ahead) * if convex { 1.0 } else { -1.0 };
            if turned > -1e-9 {
                continue;
            }
        } else {
            hull.extend(face.surface.control_points.iter().flatten());
        }
        let clear = (0..3).any(|axis| {
            let along = hull.iter().map(|control| Vec3::new(control.x / control.w, control.y / control.w, control.z / control.w).sub(corner).dot(axes[axis]));
            let (least, most) = along.fold((f64::INFINITY, f64::NEG_INFINITY), |(least, most), value| (least.min(value), most.max(value)));
            most <= low[axis] + r || least >= high[axis] - r
        });
        if !clear {
            return Ok(true);
        }
    }
    Ok(false)
}

/// The blend of a selection split at its opposite corners. `None` where it
/// has none or mixes convex and concave edges; a refusal where a part, or
/// their composition, cannot be built.
#[allow(clippy::too_many_arguments)]
pub(super) fn build(
    solid: &BrepSolid,
    ids: &[u64],
    points: &[Vec3],
    edge_names: Option<&[String]>,
    radius: f64,
    chamfer: bool,
    name: Option<&str>,
    wrap_concave: bool,
) -> Result<Option<BrepSolid>, KernelRefusal> {
    if !enabled() {
        return Ok(None);
    }
    let mut convex = Vec::with_capacity(ids.len());
    for id in ids {
        match super::analyze::scan_dihedral(solid, *id) {
            Ok(profile) if profile.samples > 0 && !profile.is_mixed() => convex.push(profile.any_convex),
            _ => return Ok(None),
        }
    }
    let operation = match (convex.contains(&true), convex.contains(&false)) {
        (true, false) => crate::BooleanOperation::Intersect,
        (false, true) => crate::BooleanOperation::Union,
        _ => return Ok(None),
    };
    let Some(parts) = parts(solid, ids, convex[0], radius) else { return Ok(None) };
    crate::blend::record_count("count.opposite_corner", 1);
    let ends = |index: usize| solid.edges.iter().find(|edge| edge.id == ids[index]).map(|edge| [edge.start_vertex_id, edge.end_vertex_id]);
    let mut units = Vec::with_capacity(parts.len());
    // The edges whose lone blend stops on a wall where the body falls away, and
    // at which of their ends. A corner within a part is that part's own.
    let mut walled = Vec::new();
    for part in &parts {
        let picks: Vec<Vec3> = part.iter().map(|&index| points[index]).collect();
        let names = edge_names.map(|all| part.iter().map(|&index| all[index].clone()).collect::<Vec<_>>());
        let built = super::edges::fillet_edges_group_with_corner_policy(solid, &picks, names.as_deref(), radius, chamfer, name, None, wrap_concave, false)?;
        for &index in part {
            let edge = picked(solid, ids[index])?;
            let mut stops = [false; 2];
            for (stop, vertex) in stops.iter_mut().zip([edge.start_vertex_id, edge.end_vertex_id]) {
                let within = part.iter().any(|&other| other != index && ends(other).is_some_and(|ends| ends.contains(&vertex)));
                if within || !wall_stands(solid, &built, edge, vertex, 0.0, convex[0])? {
                    continue;
                }
                *stop = runs_out(solid, edge, vertex, convex[0], radius);
                // Short of a face the blend should end on: running on would cut
                // into that face. A smooth neighbour is where a square end belongs.
                if !*stop && !runs_on_smoothly(solid, edge, vertex) {
                    return Err(stands());
                }
            }
            if stops != [false; 2] {
                walled.push((index, stops));
            }
        }
        units.push(built);
    }
    let whole = compose(units, operation)?;
    if walled.is_empty() {
        return Ok(Some(whole));
    }
    for reach in [1.0, 4.0].map(|share| share * radius) {
        let mut units = vec![whole.clone()];
        for &(index, stops) in &walled {
            let edge = picked(solid, ids[index])?;
            for (stop, vertex) in stops.into_iter().zip([edge.start_vertex_id, edge.end_vertex_id]) {
                if stop && something_ahead(solid, edge, vertex, reach, radius, convex[0])? {
                    crate::blend::record_count("count.opposite_corner.ahead", 1);
                    let why = "blend: two edges meet at a corner without a shared face, and past an end of one the body stands in the way of its blend";
                    return Err(KernelRefusal::unsupported(KernelStage::Refine, "opposite_corner_ahead", why.to_string()));
                }
            }
            let [start, end] = stops.map(|stop| if stop { reach } else { 0.0 });
            let own = super::edges::per_edge_name(edge_names, name, index);
            units.push(super::tool::fillet_or_chamfer(solid, ids[index], radius, chamfer, own, ToolEnds { start, end }, Lane::CutterFirst)?);
        }
        let whole = compose(units, operation)?;
        let mut clean = true;
        for &(index, stops) in &walled {
            let edge = picked(solid, ids[index])?;
            for (stop, vertex) in stops.into_iter().zip([edge.start_vertex_id, edge.end_vertex_id]) {
                if stop {
                    for past in [0.0, reach] {
                        clean &= !wall_stands(solid, &whole, edge, vertex, past, convex[0])?;
                    }
                }
            }
        }
        if clean {
            return Ok(Some(whole));
        }
    }
    Err(stands())
}

fn picked(solid: &BrepSolid, id: u64) -> Result<&crate::topology::EdgeRecord, KernelRefusal> {
    let lost = || KernelRefusal::internal(KernelStage::Refine, "opposite_corner", "blend: a picked edge is not on the body".to_string());
    solid.edges.iter().find(|edge| edge.id == id).ok_or_else(lost)
}

fn stands() -> KernelRefusal {
    let why = "blend: two edges meet at a corner without a shared face, and the blend of one stops on a wall of its own";
    KernelRefusal::unsupported(KernelStage::Refine, "opposite_corner", why.to_string())
}

fn compose(units: Vec<BrepSolid>, operation: crate::BooleanOperation) -> Result<BrepSolid, KernelRefusal> {
    let mut whole: Option<BrepSolid> = None;
    for unit in units {
        whole = Some(match whole {
            None => unit,
            Some(before) => super::edges::miter_union(&before, &unit, operation, &crate::BooleanOptions::default())
                .map_err(|error| error.with_message(|error| format!("blend: two edges meeting at a corner without a shared face: {error}")))?,
        });
    }
    whole.ok_or_else(stands)
}
