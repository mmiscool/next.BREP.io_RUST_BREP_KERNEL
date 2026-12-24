//! Distance-angle setback on the circular join of a cone and a ball
//! centred at its apex. A section through the axis turns the two rail
//! constraints into a point on a line and a ray-circle intersection.
//! This avoids locating the inside of a trim by a tiny trial step and
//! deciding whether a small, positive radius is a consumed face.
use crate::{
    make_line, make_revolution, revolve_profile_brep_named_seamed, BrepSolid, FaceRecord, NurbsCurve, Vec3, Vec4,
};
use std::f64::consts::{PI, TAU};

// Rational quadratic from a point on the ball to the pole. The middle
// control is the tangent intersection, evaluated with the half angle so
// that even a very short circular arc needs no nearly parallel line solve.
fn cap(origin: Vec3, axis: Vec3, radial: Vec3, radius: f64, angle: f64) -> Option<NurbsCurve> {
    let pole = origin.add(axis.scale(radius));
    let start = origin.add(axis.scale(radius * angle.cos())).add(radial.scale(radius * angle.sin()));
    let middle = pole.add(radial.scale(radius * (0.5 * angle).tan()));
    NurbsCurve::new(
        2,
        vec![0., 0., 0., 1., 1., 1.],
        vec![Vec4::from_point(start, 1.), Vec4::from_point(middle, (0.5 * angle).cos()), Vec4::from_point(pole, 1.)],
    )
    .ok()
}

fn whole_side(face: &FaceRecord, rim: u64, first: bool) -> Option<u64> {
    let [wire] = face.loops.as_slice() else { return None };
    let [a, b, c, d] = wire.coedges.as_slice() else { return None };
    let (joint, pole) = if first { (c, a) } else { (a, c) };
    (face.same_sense
        && a.forward
        && b.forward
        && !c.forward
        && !d.forward
        && b.edge_id == d.edge_id
        && joint.edge_id == rim)
        .then_some(pole.edge_id)
}

// Require the complete control nets, including weights. Matching endpoints
// alone would also accept a conical cap, a trimmed sphere or an ellipsoid.
fn matches(face: &FaceRecord, origin: Vec3, axis: Vec3, curve: &NurbsCurve, eps: f64) -> Option<()> {
    let expected = make_revolution(origin, axis, curve, TAU).ok()?;
    let s = &face.surface;
    if s.degree_u != expected.degree_u
        || s.degree_v != expected.degree_v
        || s.knots_u != expected.knots_u
        || s.knots_v != expected.knots_v
    {
        return None;
    }
    for (p, q) in s.control_points.iter().flatten().zip(expected.control_points.iter().flatten()) {
        if (p.w - q.w).abs() > 1e-12 || p.point().ok()?.sub(q.point().ok()?).length() > eps {
            return None;
        }
    }
    Some(())
}

pub(super) fn build(body: &BrepSolid, rim: u64, d: f64, angle: f64, name: Option<&str>) -> Option<BrepSolid> {
    let [shell] = body.shells.as_slice() else { return None };
    let [cone, ball] = shell.faces.as_slice() else { return None };
    if !(angle > 1e-9 && angle < PI && d > 0.) || body.genus != 0 {
        return None;
    }
    let a = whole_side(cone, rim, true)?;
    let b = whole_side(ball, rim, false)?;
    if ![a, b].iter().all(|&id| body.edges.iter().any(|e| e.id == id && e.degenerate)) {
        return None;
    }
    let net = &cone.surface.control_points;
    if net.len() != 9 || cone.surface.degree_v != 1 {
        return None;
    }
    let origin = net[0][0].point().ok()?;
    let edge = net[0][1].point().ok()?;
    let r = edge.sub(origin).length();
    if !(d < r) {
        return None;
    }
    // The rim centre approaches the apex as the cone flattens. The pole
    // stays a full radius away, so it fixes the axis even in that limit.
    let pole = ball.surface.control_points.first()?.last()?.point().ok()?;
    let axis = pole.sub(origin).normalized().ok()?;
    let height = edge.sub(origin).dot(axis);
    if !(height > 0.) {
        return None;
    }
    let centre = origin.add(axis.scale(height));
    let radial = edge.sub(centre).normalized().ok()?;
    let alpha = edge.sub(centre).length().atan2(height);
    let eps = 1e-10 * r;
    matches(cone, origin, axis, &make_line(origin, edge).ok()?, eps)?;
    matches(ball, origin, axis, &cap(origin, axis, radial, r, alpha)?, eps)?;

    let remaining = r - d;
    let p = origin.add(edge.sub(origin).scale(remaining / r));
    let along = remaining * angle.cos();
    let gap = d * (2. * r - d);
    let root = (along * along + gap).sqrt();
    let length = if along >= 0. { gap / (root + along) } else { root - along };
    let turn = alpha - angle;
    let rho = remaining * alpha.sin() + length * turn.sin();
    let z = remaining * alpha.cos() + length * turn.cos();
    let beta = rho.atan2(z);
    if !(beta > 0. && beta < alpha && rho > eps && remaining * alpha.sin() > eps) {
        return None;
    }
    let arc = cap(origin, axis, radial, r, beta)?;
    let q = arc.evaluate(0.).ok()?;
    let profile =
        [make_line(origin, p).ok()?, make_line(p, q).ok()?, arc, make_line(origin.add(axis.scale(r)), origin).ok()?];
    let names = [cone.name.clone(), name.map(str::to_owned), ball.name.clone(), None];
    let built = revolve_profile_brep_named_seamed(&profile, origin, axis, TAU, &names, &[]).ok()?;
    if built.shells[0].faces.len() != 3
        || built.edges.iter().filter(|e| !e.degenerate && e.start_vertex_id == e.end_vertex_id).count() != 2
    {
        return None;
    }
    for point in [p, q] {
        if !built.vertices.iter().any(|v| v.point.sub(point).length() < eps) {
            return None;
        }
    }
    if crate::debug_flag!("BREP_REVOLVE_SCALE_TRACE") {
        eprintln!("chamfer: exact sector angle");
    }
    Some(built)
}

