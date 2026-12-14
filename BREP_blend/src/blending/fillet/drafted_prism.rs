//! The full edge selection of a drafted L can leave a mixed corner at each
//! end of its concave upright. Fill that upright on its own, then roll the
//! convex rims across the two creased continuations of the fill.

use rustc_hash::FxHashSet;

use super::analyze::edge_and_faces;
use super::edges::{fillet_edges_reported, refuse_invalid_result, resolve_edge_by_point, walls_missing};
use super::{BrepSolid, EdgeRecord, FaceRecord, Vec3};
use crate::AnalyticSurface;

const ANGLE_BAR: f64 = 1e-8;

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_FILLET_DRAFTED_PRISM_STAGING", false)
}

pub(super) fn recover(
    input: &BrepSolid,
    selected: &[u64],
    points: &[Vec3],
    names: Option<&[String]>,
    radius: f64,
    name: Option<&str>,
) -> Option<BrepSolid> {
    let [shell] = input.shells.as_slice() else { return None };
    if !input.kind.is_solid() || input.genus != 0 || shell.faces.len() != 8
        || selected.len() != 18 || input.edges.len() != selected.len()
        || selected.iter().copied().collect::<FxHashSet<_>>().len() != selected.len()
        || names.is_some_and(|names| names.len() != selected.len())
    {
        return None;
    }
    let bar = crate::KernelTolerances::for_solid(input, 1e-7).model;
    if shell.faces.iter().any(|face| face.loops.len() != 1 || plane(face).is_none())
        || input.edges.iter().any(|edge| segment(edge, bar).is_none())
    {
        return None;
    }
    let signs = crate::blend::selection_convexity(input, selected, radius)?;
    let notches: Vec<_> = signs.iter().enumerate().filter_map(|(i, convex)| (!convex).then_some(i)).collect();
    let [notch] = notches.as_slice() else { return None };
    let notch = *notch;
    let (upright, walls) = edge_and_faces(input, selected[notch]).ok()?;
    let [a, b] = walls.as_slice() else { return None };
    let [start, end] = segment(upright, bar)?;
    let axis = end.sub(start).normalized().ok()?;

    let caps = prism_caps(input, &shell.faces, upright, radius, bar)?;

    let (filled, first) = fillet_edges_reported(
        input, &points[notch..=notch], names.map(|names| &names[notch..=notch]), radius, false, name,
    ).ok()?;
    if !first.is_complete() {
        return None;
    }
    let [filled_shell] = filled.shells.as_slice() else { return None };
    let mut fill_faces = filled_shell.faces.iter().filter(|face| plane(face).is_none());
    let fill = fill_faces.next()?;
    if fill_faces.next().is_some() || filled_shell.faces.len() != shell.faces.len() + 1 {
        return None;
    }

    // The concave ball's axis is on the outward offset of each wall.
    let (_, normal_a) = plane(a)?;
    let (_, normal_b) = plane(b)?;
    let axis_point = start.add(normal_a.add(normal_b).scale(radius / (1.0 + normal_a.dot(normal_b))));
    let extrusion = fill.surface.linear_extrusion()?;
    let [t0, t1] = extrusion.profile.domain().ok()?;
    let circle = brep_geometry::recognize_circle(&extrusion.profile, t0, t1, bar)?;
    if (circle.radius - radius).abs() > bar
        || circle.axis.cross(axis).length() > ANGLE_BAR
        || extrusion.direction.normalized().ok()?.cross(axis).length() > ANGLE_BAR
        || circle.centre.sub(axis_point).cross(axis).length() > bar
    {
        return None;
    }

    // Keep every original convex edge by ID and verify the surviving segment
    // lies within its original endpoints. The original pick works when it
    // is still there. A pick on the consumed tip moves to the surviving span.
    let mut remaining = Vec::with_capacity(selected.len() + 1);
    let mut convex_edges = Vec::with_capacity(selected.len() - 1);
    let mut remaining_names = names.map(|_| Vec::with_capacity(selected.len() + 1));
    for (i, &id) in selected.iter().enumerate().filter(|(i, _)| *i != notch) {
        let edge = filled.edges.iter().find(|edge| edge.id == id)?;
        let [p, q] = segment(edge, bar)?;
        let [s, t] = segment(input.edges.iter().find(|edge| edge.id == id)?, bar)?;
        let dir = t.sub(s).normalized().ok()?;
        let length = t.sub(s).length();
        for point in [p, q] {
            let d = point.sub(s);
            if d.cross(dir).length() > bar || d.dot(dir) < -bar || d.dot(dir) > length + bar {
                return None;
            }
        }
        let pick = if resolve_edge_by_point(&filled, points[i]).ok() == Some(id) {
            points[i]
        } else {
            midpoint(edge)?
        };
        if resolve_edge_by_point(&filled, pick).ok()? != id {
            return None;
        }
        remaining.push(pick);
        convex_edges.push((i, edge));
        if let (Some(output), Some(input)) = (&mut remaining_names, names) {
            output.push(input[i].clone());
        }
    }

    for (suffix, cap) in caps.into_iter().enumerate() {
        let cap_on_fill = filled_shell.faces.iter().find(|face| face.id == cap.id)?;
        let (original_origin, original_normal) = plane(cap)?;
        let (origin, normal) = plane(cap_on_fill)?;
        if original_normal.dot(normal) < 1.0 - ANGLE_BAR || normal.dot(origin.sub(original_origin)).abs() > bar {
            return None;
        }
        let [rim] = cap_on_fill.loops.as_slice() else { return None };
        let linked: Vec<_> = rim.coedges.iter().filter(|coedge| {
            fill.loops.iter().flat_map(|lp| &lp.coedges).any(|other| other.edge_id == coedge.edge_id)
        }).collect();
        let [link] = linked.as_slice() else { return None };
        let bridge = filled.edges.iter().find(|edge| edge.id == link.edge_id && !edge.degenerate)?;
        if selected.contains(&bridge.id) || bridge.start_vertex_id == bridge.end_vertex_id {
            return None;
        }
        let mut owners = Vec::with_capacity(2);
        for vertex in [bridge.start_vertex_id, bridge.end_vertex_id] {
            let direction = leaving(bridge, vertex)?;
            let continuations: Vec<_> = convex_edges.iter().filter(|(_, edge)| {
                leaving(edge, vertex).is_some_and(|tangent| direction.dot(tangent) < -1.0 + ANGLE_BAR)
            }).collect();
            let [owner] = continuations.as_slice() else { return None };
            owners.push(owner.0);
        }
        if owners[0] == owners[1] {
            return None;
        }
        let pick = midpoint(bridge)?;
        if resolve_edge_by_point(&filled, pick).ok()? != bridge.id {
            return None;
        }
        remaining.push(pick);
        if let (Some(output), Some(input)) = (&mut remaining_names, names) {
            output.push(format!("{}:RIM:{}", input[notch], suffix + 1));
        }
    }

    let (rounded, second) = fillet_edges_reported(
        &filled, &remaining, remaining_names.as_deref(), radius, false, name,
    ).ok()?;
    if !second.is_complete() {
        return None;
    }
    let entry = "fillet_edges";
    refuse_invalid_result(&rounded, entry).ok()?;
    super::analyze::check_face_senses(&rounded, input, entry).ok()?;
    super::analyze::check_loop_nesting(&rounded, input, entry).ok()?;
    let all: Vec<_> = (0..selected.len()).collect();
    if !walls_missing(input, &rounded, points, &all, radius, false, entry).ok()?.is_empty() {
        return None;
    }
    crate::blend::record_count("count.fillet.drafted_prism_staging", 1);
    Some(rounded)
}

/// Two disjoint rectilinear hexagons joined by six quadrilateral walls.
fn prism_caps<'a>(
    input: &BrepSolid,
    faces: &'a [FaceRecord],
    upright: &EdgeRecord,
    radius: f64,
    bar: f64,
) -> Option<[&'a FaceRecord; 2]> {
    let hexagons: Vec<_> = faces.iter().filter(|face| face.loops[0].coedges.len() == 6).collect();
    let &[low, high] = hexagons.as_slice() else { return None };
    let (origin_low, normal_low) = plane(low)?;
    let (origin_high, normal_high) = plane(high)?;
    if normal_low.dot(normal_high) > -1.0 + ANGLE_BAR
        || origin_high.sub(origin_low).dot(normal_low).abs() <= 2.0 * radius + bar
    {
        return None;
    }
    let cap_edges = |cap: &FaceRecord| cap.loops[0].coedges.iter().map(|coedge| coedge.edge_id).collect::<FxHashSet<_>>();
    let [rim_low, rim_high] = [cap_edges(low), cap_edges(high)];
    if !rim_low.is_disjoint(&rim_high) {
        return None;
    }
    if faces.iter().filter(|face| face.id != low.id && face.id != high.id).any(|wall| {
        let rim = &wall.loops[0].coedges;
        rim.len() != 4
            || rim.iter().filter(|coedge| rim_low.contains(&coedge.edge_id)).count() != 1
            || rim.iter().filter(|coedge| rim_high.contains(&coedge.edge_id)).count() != 1
    }) {
        return None;
    }
    let touches = |edge: &EdgeRecord, vertex| edge.start_vertex_id == vertex || edge.end_vertex_id == vertex;
    for cap in [low, high] {
        let rims = cap.loops[0].coedges.iter().map(|coedge| {
            input.edges.iter().find(|edge| edge.id == coedge.edge_id)
        }).collect::<Option<Vec<_>>>()?;
        let directions = rims.iter().map(|edge| {
            let [start, end] = segment(edge, bar)?;
            end.sub(start).normalized().ok()
        }).collect::<Option<Vec<_>>>()?;
        if directions.iter().zip(directions.iter().cycle().skip(1)).any(|(a, b)| a.dot(*b).abs() > ANGLE_BAR)
            || [upright.start_vertex_id, upright.end_vertex_id].into_iter()
                .filter(|vertex| rims.iter().any(|edge| touches(edge, *vertex))).count() != 1
        {
            return None;
        }
    }
    Some([low, high])
}

fn plane(face: &FaceRecord) -> Option<(Vec3, Vec3)> {
    let AnalyticSurface::Plane { origin, u_dir, v_dir, .. } = face.surface.analytic()? else { return None };
    let normal = u_dir.cross(*v_dir).normalized().ok()?.scale(if face.same_sense { 1.0 } else { -1.0 });
    Some((*origin, normal))
}

fn segment(edge: &EdgeRecord, bar: f64) -> Option<[Vec3; 2]> {
    if edge.degenerate || edge.start_vertex_id == edge.end_vertex_id {
        return None;
    }
    edge.curve.straight_segment(bar)?;
    Some([edge.curve.evaluate(edge.t0).ok()?, edge.curve.evaluate(edge.t1).ok()?])
}

fn midpoint(edge: &EdgeRecord) -> Option<Vec3> {
    edge.curve.evaluate(0.5 * (edge.t0 + edge.t1)).ok()
}

fn leaving(edge: &EdgeRecord, vertex: u64) -> Option<Vec3> {
    if edge.start_vertex_id == vertex {
        edge.curve.unit_tangent(edge.t0, edge.t0, edge.t1).ok()
    } else if edge.end_vertex_id == vertex {
        Some(edge.curve.unit_tangent(edge.t1, edge.t0, edge.t1).ok()?.scale(-1.0))
    } else {
        None
    }
}
