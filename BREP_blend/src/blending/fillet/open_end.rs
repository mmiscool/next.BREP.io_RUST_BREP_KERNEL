//! A straight edge's blend with an end that opens out of the material.
//!
//! Past such an end the body falls away (a convex edge) or closes in (a
//! concave one), often across more than one face: a notch's edge on a turned
//! flange's end face runs out over the flange's rim chamfer and, where the
//! bevel is the taller, its outer wall too; a slab's corner edge runs up into a
//! leaning part. No march ends there, and one cutter with both its ends padded
//! fails where the other end stops against a face. Cut square at both ends
//! instead, the blend stops short at each. Here the cutter runs out through an
//! open end alone and is clipped by the plane met at the other.
use super::analyze::{edge_and_faces, EdgeCross, EdgePath};
use super::tool::{
    apply_tool_exact, build_exact_tool, clip_fill_to_tilted_ends, cross_section_profile, end_plane, profile_reach, rail_overrun, scaffold_wall,
    tool_boolean_setup, ToolEnds,
};
use super::*;
use crate::blend::free_end_reach::runs_on_smoothly;

fn enabled() -> bool {
    crate::switch!("BREP_FILLET_OPEN_END", false)
}

/// [`cut`] by a rolling-ball size.
pub(super) fn sized(solid: &BrepSolid, edge_id: u64, distance: f64, chamfer: bool, name: Option<&str>) -> Option<BrepSolid> {
    if !enabled() {
        return None;
    }
    let cross = super::analyze::analyze_edge(solid, edge_id, distance).ok()?;
    let profile = cross_section_profile(&cross, distance, chamfer).ok()?;
    cut(solid, edge_id, &cross, &profile, name)
}

/// The blend of `profile` run out through each end of the edge that opens out
/// of the material. `None` where neither end does or one runs on smoothly, where the other end meets no
/// one plane, where the cutter leaves a face of its own standing elsewhere than
/// on that plane, or where it meets the body again past an open end.
pub(super) fn cut(solid: &BrepSolid, edge_id: u64, cross: &EdgeCross, profile: &[NurbsCurve], name: Option<&str>) -> Option<BrepSolid> {
    if !enabled() {
        return None;
    }
    let EdgePath::Straight { direction, length } = cross.path else { return None };
    let r = crate::Resolution::of(&[solid])?.r;
    let (edge, own) = edge_and_faces(solid, edge_id).ok()?;
    let reach = profile_reach(profile, cross.start).ok()?;
    let at = |vertex: u64| solid.vertices.iter().find(|other| other.id == vertex).map(|other| other.point);
    let (first, last) = (at(edge.start_vertex_id)?, at(edge.end_vertex_id)?);
    let vertices = if first.sub(cross.start).length() <= last.sub(cross.start).length() {
        [edge.start_vertex_id, edge.end_vertex_id]
    } else {
        [edge.end_vertex_id, edge.start_vertex_id]
    };
    // Per end, how far a rail runs on past it at most.
    let wall = profile.get(1)?;
    let [w0, w1] = wall.domain().ok()?;
    let mut overrun = [0.0f64; 2];
    for w in [w0, w1] {
        let (start, end) = rail_overrun(solid, &own, wall.evaluate(w).ok()?, direction, length, 1.0 + length + reach)?;
        overrun = [overrun[0].max(start), overrun[1].max(end)];
    }
    let (mut open, mut planes, mut clipped) = ([false; 2], [None, None], [0.0; 2]);
    for (end, inward) in [direction, direction.scale(-1.0)].into_iter().enumerate() {
        if let Some(plane) = end_plane(solid, &own, vertices[end], inward) {
            let tilt = plane.inward.dot(inward);
            clipped[end] = reach * (1.0 - tilt * tilt).max(0.0).sqrt() / tilt + reach;
            planes[end] = Some(plane);
        } else {
            let ahead = at(vertices[end])?.sub(inward.scale(0.01 * reach));
            open[end] = crate::classify_point(ahead, solid, r).ok()?.class == if cross.convex { crate::PointClass::Out } else { crate::PointClass::In };
            // An edge that runs on smoothly, into an earlier round say, has its
            // blend end square there.
            if !open[end] || runs_on_smoothly(solid, edge, vertices[end]) {
                return None;
            }
        }
    }
    if open == [false, false] {
        return None;
    }
    // A face the cutter left standing; one the body came with under such a
    // name is the body's own.
    let came: Vec<&str> = solid.shells.iter().flat_map(|shell| &shell.faces).filter_map(|face| face.name.as_deref()).filter(|name| scaffold_wall(Some(name)).is_some()).collect();
    let left = |face: &FaceRecord| face.name.as_deref().is_some_and(|name| scaffold_wall(Some(name)).is_some() && !came.contains(&name));
    let on_a_plane = |body: &BrepSolid, face: &FaceRecord| {
        planes.iter().flatten().any(|plane| {
            face.loops.iter().flat_map(|lp| &lp.coedges).all(|coedge| {
                body.edges.iter().find(|side| side.id == coedge.edge_id).is_some_and(|side| {
                    (0..=4).all(|k| {
                        let t = side.t0 + (side.t1 - side.t0) * f64::from(k) / 4.0;
                        side.curve.evaluate(t).is_ok_and(|point| point.sub(plane.point).dot(plane.inward).abs() <= r)
                    })
                })
            })
        })
    };
    for margin in [0.25, 1.0, 4.0].map(|share| share * reach) {
        let pad = |end: usize| if open[end] { overrun[end] + margin } else { clipped[end] };
        let tool = build_exact_tool(cross, profile, 0.0, ToolEnds { start: pad(0), end: pad(1) }, name).ok()?;
        let Ok(tool) = clip_fill_to_tilted_ends(solid, tool, &planes, reach, name) else { continue };
        let Ok(built) = apply_tool_exact(solid, &tool, cross.convex) else { continue };
        let own_faces = built.shells.iter().flat_map(|shell| &shell.faces).filter(|face| left(face));
        if !own_faces.into_iter().all(|face| on_a_plane(&built, face)) || !built.validate().is_empty() {
            continue;
        }
        // What the blend takes (or fills), exactly.
        let (_, options) = tool_boolean_setup(cross.convex);
        let changed = if cross.convex {
            boolean_operation(solid, &tool, BooleanOperation::Intersect, &options)
        } else {
            boolean_operation(&tool, solid, BooleanOperation::Subtract, &options)
        };
        if meets_again(&changed.ok()?, &left, cross.start, direction, length, open, r) != Some(false) {
            return None;
        }
        crate::blend::record_count("count.cutter.open_end", 1);
        return Some(built);
    }
    None
}

/// Whether what a blend takes lies in several pieces, or begins anew past an
/// open end: a side of it there, not the cutter's own, that looks back.
fn meets_again(changed: &BrepSolid, left: &impl Fn(&FaceRecord) -> bool, start: Vec3, direction: Vec3, length: f64, open: [bool; 2], r: f64) -> Option<bool> {
    if changed.shells.len() != 1 {
        return Some(true);
    }
    for face in changed.shells.iter().flat_map(|shell| &shell.faces).filter(|face| !left(face)) {
        for coedge in face.loops.iter().flat_map(|lp| &lp.coedges) {
            let side = changed.edges.iter().find(|side| side.id == coedge.edge_id)?;
            for k in 0..=8 {
                let point = side.curve.evaluate(side.t0 + (side.t1 - side.t0) * f64::from(k) / 8.0).ok()?;
                let along = point.sub(start).dot(direction);
                let ahead = if open[0] && along < -r {
                    direction.scale(-1.0)
                } else if open[1] && along > length + r {
                    direction
                } else {
                    continue;
                };
                let foot = crate::project_point_to_surface(&face.surface, point).ok()?;
                let normal = face.surface.normal(foot.u, foot.v).ok()?;
                if normal.dot(ahead) * if face.same_sense { 1.0 } else { -1.0 } < -1e-6 {
                    return Some(true);
                }
            }
        }
    }
    Some(false)
}
