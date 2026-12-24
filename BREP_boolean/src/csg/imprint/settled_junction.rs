//! A polish that only buys roundoff can spoil a shared endpoint. In that
//! case snapping the curves to the average would invalidate both parameter
//! curves on every incident piece. Keep the common point and let the usual
//! snap and fit paths reuse the unchanged sections.

use super::super::support::SNAP_END_FLOOR;
use crate::Vec3;

pub(super) fn keep(
    point: Vec3,
    candidate: Vec3,
    before: f64,
    after: f64,
    ends: &[Vec3],
    tolerance: f64,
    extent: f64,
) -> bool {
    if ends.len() < 2 || !tolerance.is_finite() || !extent.is_finite() {
        return false;
    }
    let budget = tolerance.min(crate::tolerance::DEFAULT_MODEL);
    // Bound roundoff by the part's size, independent of its placement.
    // Cap it well below the budget even on very large parts.
    let roundoff = (8.0 * f64::EPSILON * extent).min(budget * 1e-7);
    let movement = candidate.sub(point).length();
    let settled = movement > 0.0
        && movement <= budget * 1e-3
        && after >= 0.0
        && after < before
        && before <= budget * 1e-3
        && before - after <= roundoff
        && ends.iter().all(|end| end.sub(point).length() <= roundoff)
        // Below the snap floor the polish does not invalidate a fit.
        && ends.iter().any(|end| end.sub(candidate).length() > SNAP_END_FLOOR);
    if settled && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!(
            "imprint settled junction: movement={movement:e} gain={:e}",
            before - after
        );
    }
    settled
}

