//! A clamped endpoint evaluates to the projection of its active control.
//! Storing X as X*w and dividing by w again can shift one coordinate
//! by a representable step, already greater than 1e-10 at 1e6.
use crate::{NurbsCurve, Vec3};

fn adjacent(value: f64, target: f64) -> bool {
    value.is_finite()
        && target.is_finite()
        && (value == target || value == target.next_up() || value == target.next_down())
}

/// Called only on an endpoint miss. Check both ends, including the one
/// skipped if the original test short-circuited. Indices come from the
/// evaluator's active spans, so inactive over-clamped rows are immaterial.
pub(super) fn certified(curve: &NurbsCurve, ends: [(f64, usize, Vec3); 2], tolerance: f64) -> bool {
    if !(tolerance > 0.0 && tolerance.is_finite()) {
        return false;
    }
    let budget = 0.01 * tolerance.min(crate::pcurve::PCURVE_REFINEMENT_TOLERANCE);
    for (side, (t, index, target)) in ends.into_iter().enumerate() {
        // At the start, the knot run ends at the active span. At the
        // finish, it begins immediately after that span.
        let begin = index + side;
        let Some(run) = curve.knots.get(begin..=begin + curve.degree) else {
            return false;
        };
        if !t.is_finite() || !run.iter().all(|&k| k == t) {
            return false;
        }
        let c = curve.control_points[index];
        if !(c.w > 0.0 && c.w.is_finite()) {
            return false;
        }
        let (Ok(p), Ok(q)) = (curve.evaluate(t), c.point()) else {
            return false;
        };
        if [p.x, p.y, p.z] != [q.x, q.y, q.z]
            || !adjacent(p.x, target.x)
            || !adjacent(p.y, target.y)
            || !adjacent(p.z, target.z)
            || p.sub(target).length() > budget
        {
            return false;
        }
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("continuation endpoint: accepted clamped projection");
    }
    true
}

