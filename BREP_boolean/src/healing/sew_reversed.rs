//! A reversed copy has the same parameter correspondence when traversed
//! the other way. Refitting it at a pole can choose an arbitrary longitude
//! and replace a straight trim by a curve that leaves the surface domain.
use super::{curve_point, CoedgeRecord, EdgeRecord, FaceRecord};

/// Require a reflected knot vector and the same rational control polygon in
/// reverse. Only arithmetic roundoff is allowed, even for a loose sew.
pub(super) fn reversed_copy(a: &EdgeRecord, b: &EdgeRecord, tolerance: f64) -> bool {
    let (u, v) = (&a.curve, &b.curve);
    if a.degenerate
        || b.degenerate
        || a.start_vertex_id == a.end_vertex_id
        || b.start_vertex_id == b.end_vertex_id
        || u.degree != v.degree
        || u.knots.len() != v.knots.len()
        || u.control_points.len() != v.control_points.len()
        || !(a.t0 < a.t1 && tolerance.is_finite() && tolerance > 0.0)
        || u.domain().ok() != Some([a.t0, a.t1])
        || v.domain().ok() != Some([b.t0, b.t1])
        || [a.t0, a.t1] != [b.t0, b.t1]
    {
        return false;
    }
    let round = 64.0 * f64::EPSILON;
    let knot_error = round * a.t0.abs().max(a.t1.abs());
    if !u
        .knots
        .iter()
        .zip(v.knots.iter().rev())
        .all(|(&x, &y)| (a.t0 + a.t1 - x - y).abs() <= knot_error)
    {
        return false;
    }
    let mut scale = 0.0_f64;
    let mut max_gap = 0.0_f64;
    for (&p, &q) in u.control_points.iter().zip(v.control_points.iter().rev()) {
        if !(p.w > 0.0 && q.w > 0.0 && (p.w - q.w).abs() <= round * p.w.max(q.w)) {
            return false;
        }
        let (Ok(x), Ok(y)) = (p.point(), q.point()) else {
            return false;
        };
        let gap = x.sub(y).length();
        if !gap.is_finite() {
            return false;
        }
        scale = scale.max(x.length()).max(y.length());
        max_gap = max_gap.max(gap);
    }
    scale.is_finite() && max_gap <= tolerance.min(round * scale)
}

/// The pcurve follows the loop, so it stays in that order. The edge sense
/// must flip. Check the actual lifted walk before forgoing the ordinary refit.
pub(super) fn tracks(
    face: &FaceRecord,
    coedge: &CoedgeRecord,
    keep: &EdgeRecord,
    forward: bool,
    tolerance: f64,
) -> bool {
    if forward == coedge.forward {
        return false;
    }
    let Ok([a, b]) = coedge.pcurve.domain() else {
        return false;
    };
    (0..=8).all(|i| {
        let f = f64::from(i) / 8.0;
        let Ok(uv) = coedge.pcurve.evaluate(a + (b - a) * f) else {
            return false;
        };
        let Ok(point) = face.surface.evaluate(uv.x, uv.y) else {
            return false;
        };
        let Ok(target) = curve_point(keep, if forward { f } else { 1.0 - f }) else {
            return false;
        };
        point.sub(target).length() <= tolerance
    })
}
