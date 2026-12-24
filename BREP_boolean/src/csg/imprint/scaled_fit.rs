//! Only the speculative binary solve uses midpoint refinement. The
//! ordinary scaled retry can see the same nets at the same resolution,
//! so both imprint and fit memoization must distinguish these two paths.
use super::loopback;
use std::cell::Cell;

pub(crate) fn enabled() -> bool {
    crate::switch!("BREP_PCURVE_REFINE_BY_RESOLUTION", true)
        && loopback::enabled()
        && loopback::working_resolution().is_some()
        // A later offset heal must keep the cylinder chart and balance
        // the joint where unequal straight pieces meet. Otherwise the
        // scaled solve can close here and lose closure during that heal.
        && crate::face_merge::face_merge_source::enabled()
        && crate::coalesce::coalesce_dissolved_joint::enabled()
}

thread_local! {
    static FIRST: Cell<bool> = const { Cell::new(false) };
}

pub(crate) fn first<T>(solve: impl FnOnce() -> T) -> T {
    struct Restore(bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            FIRST.set(self.0);
        }
    }
    let _restore = Restore(FIRST.replace(true));
    solve()
}

pub(super) fn frame() -> Option<f64> {
    if FIRST.get() {
        // The caller has now applied the frame's scale exactly once.
        loopback::working_resolution()
    } else {
        None
    }
}

