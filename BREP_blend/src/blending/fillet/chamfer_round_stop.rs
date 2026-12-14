//! A straight bevel can end on an earlier round. A probe near that
//! end can be outside the short support, even when the rail meets the
//! round before it leaves the solid. Build the trimmed bevel, retaining
//! only a verified plane/cylinder cut and its exact conic section.
use super::*;
use crate::Vec4;

pub(super) fn retry(solid: &BrepSolid, point: Vec3, d: [f64; 2], name: Option<&str>) -> Option<BrepSolid> {
    let id = resolve_edge_by_point(solid, point).ok()?;
    let cross = analyze_edge(solid, id, d[0].min(d[1])).ok()?;
    let EdgePath::Straight { direction, length } = cross.path else { return None };
    let [a, b] = [cross.into_first, cross.into_second];
    if a.dot(b).abs() > 1e-9 || length <= d[0].max(d[1]) {
        return None;
    }
    let ends = [cross.start, cross.start.add(direction.scale(length))];
    let (edge, supports) = crate::fillet::analyze::edge_and_faces(solid, id).ok()?;
    if supports.len() != 2 || !supports.iter().all(|f| matches!(f.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. }))) {
        return None;
    }
    let cylinder = solid.shells.iter().flat_map(|s| &s.faces).find(|f| {
        matches!(f.surface.analytic(), Some(crate::AnalyticSurface::Revolution { .. }))
            && f.loops.iter().flat_map(|l| &l.coedges).any(|ce| {
                solid.edges.iter().find(|e| e.id == ce.edge_id).is_some_and(|e| {
                    [edge.start_vertex_id, edge.end_vertex_id].iter()
                        .any(|&v| v == e.start_vertex_id || v == e.end_vertex_id)
                })
            })
    })?;
    let mut body = chamfer_edge_asymmetric(solid, id, d[0], d[1], name).ok()?;
    let end = body.shells.iter().flat_map(|s| &s.faces).find(|f| f.id == cylinder.id)?;
    let normal = a.scale(d[1]).add(b.scale(d[0])).normalized().ok()?;
    let start = cross.start.add(a.scale(d[0]));
    let (arc, coedge) = end.loops.iter().flat_map(|l| &l.coedges).find_map(|ce| {
        let e = body.edges.iter().find(|e| e.id == ce.edge_id)?;
        let p = e.curve.evaluate(e.t0).ok()?;
        let q = e.curve.evaluate(e.t1).ok()?;
        let on = |p: Vec3| normal.dot(p.sub(start)).abs() < 1e-8;
        (on(p) && on(q) && ends.iter().any(|base| {
            let delta = |x: Vec3| {
                let chord = x.sub(*base);
                let across = chord.sub(direction.scale(chord.dot(direction)));
                across.sub(a.scale(d[0])).length().min(across.sub(b.scale(d[1])).length())
            };
            delta(p) < 1e-8 && delta(q) < 1e-8 && p.sub(q).cross(direction).length() > d[0].max(d[1])
        })).then_some((e, ce))
    })?;
    let id = arc.id;
    let end_id = end.id;
    let (_, faces) = crate::fillet::analyze::edge_and_faces(&body, id).ok()?;
    let bevel = faces.iter().find(|f| f.id != end_id)?;
    let plane_id = bevel.id;
    let [u, _] = crate::blend::stations::edge_uv_on_face(coedge, arc, arc.t0).ok()?;
    let [v, _] = crate::blend::stations::edge_uv_on_face(coedge, arc, arc.t1).ok()?;
    let (curve, plane, wall) = section(&end.surface, &bevel.surface, u, v)?;
    let e = body.edges.iter_mut().find(|e| e.id == id)?;
    let p = e.curve.evaluate(e.t0).ok()?;
    let q = e.curve.evaluate(e.t1).ok()?;
    if p.sub(curve.evaluate(0.).ok()?).length() > 1e-8 || q.sub(curve.evaluate(1.).ok()?).length() > 1e-8 {
        return None;
    }
    e.curve = curve;
    e.t0 = 0.;
    e.t1 = 1.;
    for f in body.shells.iter_mut().flat_map(|s| &mut s.faces) {
        for ce in f.loops.iter_mut().flat_map(|l| &mut l.coedges).filter(|ce| ce.edge_id == id) {
            let track = if f.id == end_id { &wall } else if f.id == plane_id { &plane } else { return None };
            ce.pcurve = if ce.forward { track.clone() } else { track.reversed().ok()? };
        }
    }
    body.validate().is_empty().then_some(body)
}

// Project the round's circular boundary along its rulings onto the
// bevel. The arc parameter u changes linearly on the projected conic.
// Its homogeneous product with the quadratic denominator is cubic.
fn section(
    wall: &crate::NurbsSurface,
    bevel: &crate::NurbsSurface,
    first: f64,
    last: f64,
) -> Option<(NurbsCurve, NurbsCurve, NurbsCurve)> {
    let crate::AnalyticSurface::Plane { origin, u_dir, v_dir, .. } = bevel.analytic()? else { return None };
    let crate::AnalyticSurface::Revolution { frame, .. } = wall.analytic()? else { return None };
    let normal = u_dir.cross(*v_dir).normalized().ok()?;
    if wall.degree_u != 2 || wall.degree_v != 1 || wall.knots_v.len() != 4 {
        return None;
    }
    let [a, b] = wall.domain_u().ok()?;
    let [bottom, top] = wall.domain_v().ok()?;
    let mut arc = wall.iso_curve_v(bottom).ok()?;
    let upper = wall.iso_curve_v(top).ok()?;
    let shift = upper.evaluate(a).ok()?.sub(arc.evaluate(a).ok()?);
    if shift.cross(frame.axis).length() > 1e-9 || arc.knots != upper.knots {
        return None;
    }
    // The parameter in the ruling direction must be affine, with
    // the very same translation at every pole of the generating arc.
    for (p, q) in arc.control_points.iter().zip(&upper.control_points) {
        if (p.w - q.w).abs() > 1e-12 || p.point().ok()?.add(shift).sub(q.point().ok()?).length() > 1e-9 {
            return None;
        }
    }
    let ruling = shift.scale(1. / (top - bottom));
    let dot = normal.dot(ruling);
    if dot.abs() < 1e-8 {
        return None;
    }
    let lo = first.min(last);
    let hi = first.max(last);
    if lo < a - 1e-10 || hi > b + 1e-10 || hi - lo < 1e-12 {
        return None;
    }
    if hi < b - 1e-12 {
        arc = arc.split(hi).ok()?.0;
    }
    if lo > a + 1e-12 {
        arc = arc.split(lo).ok()?.1;
    }
    if arc.control_points.len() != 3 {
        return None;
    }
    if first > last {
        arc = arc.reversed().ok()?;
    }
    let mut world = Vec::new();
    let mut flat = Vec::new();
    let mut side = Vec::new();
    let det = u_dir.cross(*v_dir).dot(normal);
    for pole in arc.control_points {
        let p = pole.point().ok()?;
        let depth = normal.dot(origin.sub(p)) / dot;
        let q = p.add(ruling.scale(depth));
        world.push(Vec4::from_point(q, pole.w));
        let d = q.sub(*origin);
        let uv = Vec3::new(d.cross(*v_dir).dot(normal) / det, u_dir.cross(d).dot(normal) / det, 0.);
        flat.push(Vec4::from_point(uv, pole.w));
        side.push((bottom + depth, pole.w));
    }
    let pole = |i: usize, u| Vec4::from_point(Vec3::new(u, side[i].0, 0.), side[i].1);
    let blend = |a: Vec4, b: Vec4| a.scale(2. / 3.).add(b.scale(1. / 3.));
    let lifted = vec![
        pole(0, first),
        blend(pole(1, first), pole(0, last)),
        blend(pole(1, last), pole(2, first)),
        pole(2, last),
    ];
    let curve = |n: usize, p| NurbsCurve::new(n, [vec![0.; n + 1], vec![1.; n + 1]].concat(), p).ok();
    let (edge, plane, cylinder) = (curve(2, world)?, curve(2, flat)?, curve(3, lifted)?);
    for i in 0..=16 {
        let t = i as f64 / 16.;
        let p = edge.evaluate(t).ok()?;
        for (face, track) in [(wall, &cylinder), (bevel, &plane)] {
            let uv = track.evaluate(t).ok()?;
            if p.sub(face.evaluate_extended(uv.x, uv.y).ok()?).length() > 1e-9 {
                return None;
            }
        }
    }
    Some((edge, plane, cylinder))
}
