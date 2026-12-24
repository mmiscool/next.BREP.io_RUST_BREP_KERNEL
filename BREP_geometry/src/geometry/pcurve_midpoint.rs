//! One cubic subdivision in a scaled Boolean attempt. A small lateral
//! error repeated along a long trim can bias the integrated vector area
//! even when the original pcurve meets its pointwise tracking tolerance.
use super::*;

// Preserve the unwrapped chart. In a periodic direction the old stations
// determine which copies of the fundamental interval the fit can occupy.
fn chart([lo, hi]: [f64; 2], closed: bool, stations: impl Iterator<Item = f64>) -> [f64; 2] {
    if !closed {
        return [lo, hi];
    }
    let period = hi - lo;
    let mut bounds = [lo, hi];
    for t in stations {
        bounds[0] = bounds[0].min(lo + ((t - lo) / period).floor() * period);
        bounds[1] = bounds[1].max(hi + ((t - hi) / period).ceil() * period);
    }
    bounds
}

// A single tangent-plane step. Reject small angles and ill-conditioned
// Jacobians separately, including vanishing tangents at a pole.
fn step(a: Vec3, b: Vec3, error: Vec3) -> Option<[f64; 2]> {
    let (u, v) = (a.length(), b.length());
    if !(u.is_finite() && v.is_finite() && u > 0. && v > 0.) {
        return None;
    }
    let n = a.cross(b);
    let area = n.length();
    let limit = f64::EPSILON.sqrt();
    // area / trace(J'J) bounds sigma_min / sigma_max from below.
    if !(area > limit * u * v && area > limit * (u * u + v * v)) {
        return None;
    }
    let det = n.dot(n);
    let du = error.cross(b).dot(n) / det;
    let dv = a.cross(error).dot(n) / det;
    (du.is_finite() && dv.is_finite()).then_some([du, dv])
}

pub(super) fn improve(
    surface: &NurbsSurface,
    curve: &NurbsCurve,
    original: &NurbsCurve,
    parameters: &[f64],
    domain: [f64; 2],
    resolution: f64,
) -> Option<(NurbsCurve, Vec<f64>, f64, f64)> {
    let count = parameters.len().checked_mul(2)?.checked_sub(1)?;
    if original.degree != 3
        || count > PCURVE_RAISED_SAMPLES
        || parameters.len() < 4
        || !(resolution.is_finite() && resolution > 0.)
    {
        return None;
    }
    let target = resolution.min(PCURVE_REFINEMENT_TOLERANCE);
    let (u, v) = surface_domains(surface).ok()?;
    let closed = surface_closedness(surface).ok()?;
    let mut pts = Vec::with_capacity(count);
    let mut ts = Vec::with_capacity(count);
    for w in parameters.windows(2) {
        let f = w[0] + (w[1] - w[0]) * 0.5;
        if !(w[0] < f && f < w[1]) {
            return None;
        }
        pts.push(original.evaluate(w[0]).ok()?);
        ts.push(w[0]);
        // At the same edge parameter, never the closest point along the edge.
        let q = original.evaluate(f).ok()?;
        let g = section_curve_point(curve, domain[0] + (domain[1] - domain[0]) * f).ok()?;
        let d = surface.derivatives_extended_small(q.x, q.y, 1).ok()?;
        let [du, dv] = step(d[1][0], d[0][1], g.sub(d[0][0]))?;
        if !(du.abs() < (u[1] - u[0]) * 0.25 && dv.abs() < (v[1] - v[0]) * 0.25) {
            return None;
        }
        let (x, y) = (q.x + du, q.y + dv);
        let miss = surface.evaluate_extended(x, y).ok()?.sub(g).length();
        if !miss.is_finite() || miss > target {
            return None;
        }
        pts.push(Vec3::new(x, y, 0.));
        ts.push(f);
    }
    let last = *parameters.last()?;
    ts.push(last);
    pts.push(original.evaluate(last).ok()?);
    let candidate = interpolate_curve(&pts, 3, &ts).ok()?;
    let [u0, u1] = chart(u, closed.0, pts.iter().step_by(2).map(|q| q.x));
    let [v0, v1] = chart(v, closed.1, pts.iter().step_by(2).map(|q| q.y));
    for pole in &candidate.control_points {
        let q = pole.point().ok()?;
        if !(pole.w > 0. && (u0..=u1).contains(&q.x) && (v0..=v1).contains(&q.y)) {
            return None;
        }
    }
    for i in [0, count - 1] {
        let q = candidate.evaluate(ts[i]).ok()?;
        if (q.x, q.y, q.z) != (pts[i].x, pts[i].y, pts[i].z) {
            return None;
        }
    }
    // Use the same dense stencil on both curves, including every new span.
    let after = tracking_acceptance_residual(surface, curve, &candidate, &ts, domain).ok()?;
    if after > target {
        return None;
    }
    let before = tracking_acceptance_residual(surface, curve, original, &ts, domain).ok()?;
    (after < before).then_some((candidate, ts, after, target))
}

