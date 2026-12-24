//! A sufficient displacement bound for corresponding rational Bézier spans.
use crate::NurbsCurve;

/// Require clamped ends and full degree multiplicity at every interior
/// break. Each span then uses exactly its own Bernstein basis on [0,1].
fn bezier_chain(curve: &NurbsCurve) -> bool {
    let p = curve.degree;
    let n = curve.control_points.len();
    let k = &curve.knots;
    if p == 0 || n <= p || (n - 1) % p != 0 || k.len() != n + p + 1 {
        return false;
    }
    let (start, end) = (k[p], k[n]);
    if !(start.is_finite() && end.is_finite() && start < end)
        || !k[..p].iter().all(|&x| x == start)
        || !k[n..].iter().all(|&x| x == end)
    {
        return false;
    }
    let mut last = start;
    for group in k[p + 1..n].chunks_exact(p) {
        let t = group[0];
        if !(last < t && t < end && group.iter().all(|&x| x == t)) {
            return false;
        }
        last = t;
    }
    true
}

pub(super) fn certifies(
    old: &NurbsCurve,
    t0: f64,
    t1: f64,
    new: &NurbsCurve,
    movement: f64,
) -> bool {
    if !(movement.is_finite() && movement > 0. && t0.is_finite() && t1.is_finite())
        || old.degree != new.degree
        || old.control_points.len() != new.control_points.len()
        || !bezier_chain(old)
        || !bezier_chain(new)
        || old.domain().ok() != Some([t0.min(t1), t0.max(t1)])
        || new.domain().is_err()
    {
        return false;
    }
    // Match normalized parameters span by span, even if the knots differ.
    // Equal positive weights make the pointwise difference a convex
    // combination of Euclidean control differences in BOTH directions.
    // Compare homogeneous coordinates directly. Bounding each by w*m/4
    // leaves a factor 4/sqrt(3) of slack against the movement budget m.
    old.control_points
        .iter()
        .zip(&new.control_points)
        .all(|(a, b)| {
            let limit = movement * a.w * 0.25;
            a.w == b.w
                && a.w > 0.
                && a.point().is_ok()
                && limit.is_normal()
                && (a.x - b.x).abs() <= limit
                && (a.y - b.y).abs() <= limit
                && (a.z - b.z).abs() <= limit
        })
}

