//! Translation changes the coordinate floor. Measure the original input
//! once before recentering, including across nested translated entries.

use crate::{BrepSolid, Resolution};
use std::cell::Cell;

// Distinguish an unmeasurable input from a missing scope. In particular,
// never remeasure an unmeasurable original in a translated frame.
thread_local! {
    static SOURCE: Cell<Option<Option<f64>>> = const { Cell::new(None) };
}

pub(crate) struct Scope;

impl Drop for Scope {
    fn drop(&mut self) {
        SOURCE.set(None);
    }
}

/// The outermost entry owns the reading. Reuse it for nested retries and
/// direct network or wall checks, including those in a translated frame.
pub(crate) fn enter(solid: &BrepSolid) -> Option<Scope> {
    if !(super::pole_resolution::enabled() || crate::fillet::edges::small_wall::enabled())
        || SOURCE.get().is_some()
    {
        return None;
    }
    let r = Resolution::of(&[solid])
        .map(|s| s.r)
        .filter(|r| r.is_finite() && *r > 0.);
    SOURCE.set(Some(r));
    Some(Scope)
}

/// A cutter can also be built outside a blend scope. In that case
/// construction measures the profile itself.
pub(crate) fn current() -> Option<f64> {
    SOURCE.get().flatten()
}

pub(crate) fn get() -> Option<f64> {
    debug_assert!(SOURCE.get().is_some());
    current()
}

