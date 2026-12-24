//! `BREP_PCURVE_KEEP_BETTER_MISS` (default off): while the standing pcurve misses the floor, a
//! tracking candidate that reads strictly lower replaces it, even when it misses the floor too.
//!
//! [`super::tracking_candidate_accepted`] takes a budget-exit candidate only when its reading lands
//! within the floor. When the standing fit misses the floor, a candidate that cuts the miss but
//! still sits above the floor is declined, and the worse standing fit ships. On the conformance
//! Boolean ball-beside-rod (a sphere of radius 2 beside a cylinder of radius 3 whose axis is
//! 2.999999 away), the sphere pcurve of one edge ends near the pole 1.76e-3 off its edge. The 0.1
//! rung reads 2.16e-6 (8.90e-7 with the operands swapped), is declined for missing 1e-7, and the
//! 1.76e-3 fit ships. The body's volume is then 3.4e-7 off its independent value.
//!
//! On, a candidate the judge declines replaces a standing fit that misses the floor when both read
//! finite on the same nineteen-point stencil ([`super::tracking_acceptance_residual`]) and the
//! candidate reads strictly lower. The standing fit is read on that stencil too, never its own
//! residual, so a change of stencil cannot pass for an improvement. A standing fit within the floor
//! is never replaced, and any unreadable read keeps today's fit.

/// The switch.
pub(super) fn enabled() -> bool {
    crate::switch!("BREP_PCURVE_KEEP_BETTER_MISS", false)
}

/// Whether a declined candidate replaces a standing fit that misses the floor: both nineteen-point
/// readings finite and the candidate's strictly lower.
pub(super) fn better(standing: f64, candidate: f64) -> bool {
    standing.is_finite() && candidate.is_finite() && candidate < standing
}

/// `BREP_DEBUG_FALLBACK_FIRES`: one line each time a declined candidate is kept.
pub(super) fn report(call: u64, fraction: f64, standing: f64, candidate: f64, floor: f64) {
    if crate::env_read::var("BREP_DEBUG_FALLBACK_FIRES").is_ok() {
        eprintln!("pcurve keep better miss call={call} fraction={fraction} standing={standing:e} candidate={candidate:e} floor={floor:e}");
    }
}

