//! Plane cuts on the extrusions used for a bent member's straight ends.

use super::{INTERIOR_CAP, JOIN_TOLERANCE};
use crate::feature_pipeline::Frame;
use crate::{make_line, make_plane, BrepSolid, NurbsCurve, Vec3, Vec4};
use brep_geometry::curve::{curve_to_plane_parameters, parameter_line};
use std::collections::{HashMap, HashSet};

/// Move the outer rim and any hole rims along the extrusion generators. The
/// original extrusion surfaces and the square joining rim stay exact.
pub(super) fn trim_extrusion_end(
    body: &mut BrepSolid,
    plane: Frame,
    travel: Vec3,
    at_start: bool,
) -> Result<(), String> {
    let (cut_name, join_name, cap_v) = if at_start {
        ("B", "T", 0.0)
    } else {
        ("T", "B", 1.0)
    };
    let faces = &mut body.shells[0].faces;
    let cap_index = faces
        .iter()
        .position(|face| face.name.as_deref() == Some(cut_name))
        .ok_or("missing extrusion end cap")?;
    let join_index = faces
        .iter()
        .position(|face| face.name.as_deref() == Some(join_name))
        .ok_or("missing square joining cap")?;
    let rim_edges: HashSet<_> = faces[cap_index]
        .loops
        .iter()
        .flat_map(|wire| &wire.coedges)
        .map(|coedge| coedge.edge_id)
        .collect();
    let rim_vertices: HashSet<_> = body
        .edges
        .iter()
        .filter(|edge| rim_edges.contains(&edge.id))
        .flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id])
        .collect();
    let along = travel.dot(plane.z_axis);
    let cut_shift = |point: Vec3| plane.origin.sub(point).dot(plane.z_axis) / along;
    let mut shifts = HashMap::new();
    for vertex in body
        .vertices
        .iter_mut()
        .filter(|vertex| rim_vertices.contains(&vertex.id))
    {
        let shift = cut_shift(vertex.point);
        shifts.insert(vertex.id, shift);
        vertex.point = vertex.point.add(travel.scale(shift));
    }

    let mut wall_rims = HashMap::new();
    let mut trimmed_rims = HashMap::new();
    let mut rails = HashMap::new();
    let mut extent: f64 = 0.0;
    for edge in &mut body.edges {
        if rim_edges.contains(&edge.id) {
            let mut wall_v = Vec::with_capacity(edge.curve.control_points.len());
            for pole in &mut edge.curve.control_points {
                let point = pole.point()?;
                let shift = cut_shift(point);
                let trimmed = point.add(travel.scale(shift));
                *pole = Vec4::from_point(trimmed, pole.w);
                wall_v.push(Vec4 {
                    x: 0.0,
                    y: (cap_v + shift) * pole.w,
                    z: 0.0,
                    w: pole.w,
                });
                extent = extent.max(trimmed.sub(plane.origin).length());
            }
            wall_rims.insert(edge.id, wall_rim_pcurve(&edge.curve, &wall_v)?);
            trimmed_rims.insert(edge.id, &edge.curve);
        } else {
            let start = shifts.get(&edge.start_vertex_id).copied();
            let end = shifts.get(&edge.end_vertex_id).copied();
            if start.is_some() || end.is_some() {
                let start = start.unwrap_or(0.0);
                let end = end.unwrap_or(0.0);
                let a = edge.curve.evaluate(edge.t0)?.add(travel.scale(start));
                let b = edge.curve.evaluate(edge.t1)?.add(travel.scale(end));
                edge.curve = make_line(a, b)?;
                rails.insert(edge.id, [start, end]);
            }
        }
    }

    let extent = extent * 1.1 + JOIN_TOLERANCE;
    let corner = plane
        .origin
        .sub(plane.x_axis.scale(extent))
        .sub(plane.y_axis.scale(extent));
    faces[cap_index].surface = make_plane(
        corner,
        plane.x_axis,
        plane.y_axis,
        2.0 * extent,
        2.0 * extent,
    )?;
    faces[join_index].name = Some(INTERIOR_CAP.into());
    for (index, face) in faces.iter_mut().enumerate() {
        for coedge in face.loops.iter_mut().flat_map(|wire| &mut wire.coedges) {
            let new_pcurve = if index == cap_index {
                curve_to_plane_parameters(
                    trimmed_rims[&coedge.edge_id],
                    corner,
                    plane.x_axis,
                    plane.y_axis,
                )?
            } else if let Some(pcurve) = wall_rims.get(&coedge.edge_id) {
                pcurve.clone()
            } else if let Some(&[start, end]) = rails.get(&coedge.edge_id) {
                let [t0, t1] = coedge.pcurve.domain()?;
                let [first, last] = if coedge.forward { [t0, t1] } else { [t1, t0] };
                let a = coedge.pcurve.evaluate(first)?;
                let b = coedge.pcurve.evaluate(last)?;
                parameter_line(a.x, a.y + start, b.x, b.y + end)?
            } else {
                continue;
            };
            coedge.pcurve = if coedge.forward {
                new_pcurve
            } else {
                new_pcurve.reversed()?
            };
        }
    }
    Ok(())
}

/// The rim lies on the original extrusion at (u, v(u)). Polygon edges
/// and round quarters are single Bezier spans. Multiply the Bernstein
/// weight polynomial by u for the first homogeneous coordinate, and raise
/// the other coordinates one degree by multiplying by (1-t) + t.
fn wall_rim_pcurve(curve: &NurbsCurve, v: &[Vec4]) -> Result<NurbsCurve, String> {
    if v.len() != curve.degree + 1 {
        return Err("the extrusion rim must have one Bezier span".into());
    }
    let [u0, u1] = curve.domain()?;
    let degree = curve.degree + 1;
    let zero = Vec4 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        w: 0.0,
    };
    let mut controls = Vec::with_capacity(degree + 1);
    for i in 0..=degree {
        let ratio = i as f64 / degree as f64;
        let previous = i
            .checked_sub(1)
            .and_then(|j| v.get(j))
            .unwrap_or(&zero)
            .scale(ratio);
        let next = v.get(i).unwrap_or(&zero).scale(1.0 - ratio);
        let mut pole = previous.add(next);
        pole.x = u1 * previous.w + u0 * next.w;
        controls.push(pole);
    }
    let mut knots = vec![u0; degree + 1];
    knots.resize(2 * (degree + 1), u1);
    NurbsCurve::new(degree, knots, controls)
}
