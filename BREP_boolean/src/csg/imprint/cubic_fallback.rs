//! `BREP_SECTION_CUBIC_FALLBACK` (default off): a marched section whose
//! quintic fit the mid-span refinement could not bring onto its carriers is
//! refitted once at degree 3, and the cubic stands only where it reads closer.
//!
//! A rod of radius 2 crossing a rod of radius 5 at
//! right angles, its axis 3 off the wider one's, touches it inside at one
//! tangent node. Marched as `a ∩ b`, one branch's quintic stalled
//! (`NoProgress`) 2.3e-4 off the carriers beside the node, the pieces crossed
//! on the thin rod's face and the arrangement cut slivers there that read In
//! and Out by turns: every operation with the wide rod first refused. The same
//! section refined at degree 3 reads within the tolerance and every operation
//! builds to the volume integrated across the thin rod's disk.

use crate::PolylineFit;

/// The quintic's miss, as a multiple of the fit tolerance, above which the
/// cubic is tried: a stalled section within a hundred tolerances is a fit at
/// its floor, not one the interpolant cannot follow.
const STALL_MULTIPLE: f64 = 100.0;

thread_local! {
    static DEGREE_OVERRIDE: std::cell::Cell<Option<usize>> = const { std::cell::Cell::new(None) };
}

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_SECTION_CUBIC_FALLBACK", false)
}

/// The fit degree this thread is held to, if any: only while
/// [`with_cubic`] runs.
pub(super) fn degree_override() -> Option<usize> {
    DEGREE_OVERRIDE.with(|cell| cell.get())
}

/// Whether a refinement that left with `stalled` (no progress) and `worst`
/// is worth a cubic try.
pub(super) fn wants_cubic(stalled: bool, worst: f64, fit_tolerance: f64) -> bool {
    enabled() && stalled && worst.is_finite() && worst > STALL_MULTIPLE * fit_tolerance
}

/// Run `action` with every section fit on this thread held to degree 3.
pub(super) fn with_cubic<T>(action: impl FnOnce() -> T) -> T {
    let before = DEGREE_OVERRIDE.with(|cell| cell.replace(Some(3)));
    let out = action();
    DEGREE_OVERRIDE.with(|cell| cell.set(before));
    out
}

/// Keep the cubic only where it reads strictly closer to the carriers.
pub(super) fn better(quintic_worst: f64, cubic: &Result<(PolylineFit, f64), String>) -> bool {
    matches!(cubic, Ok((_, worst)) if worst.is_finite() && *worst < quintic_worst)
}

/// `BREP_DEBUG_FALLBACK_FIRES`: one stderr line per cubic try, so a suite
/// run can count where the switch reaches (`kept` or `quintic stands`).
pub(super) fn count_fire(kept: bool) {
    if brep_geometry::env_read::var("BREP_DEBUG_FALLBACK_FIRES").is_ok() {
        eprintln!("cubic-fallback {}", if kept { "kept" } else { "quintic stands" });
    }
}
