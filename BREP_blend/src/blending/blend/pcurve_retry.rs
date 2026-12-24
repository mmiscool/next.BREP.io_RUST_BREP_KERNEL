//! Preserve the cause of a failed pcurve retry while allowing all the
//! recovery paths available to the original floor miss.

use crate::{KernelRefusal, RefusalClass};

fn enabled() -> bool {
    crate::switch!("BREP_BLEND_PCURVE_RETRY_CAUSE", true)
}

/// Only mark failures after a floor miss. An initial collocation failure
/// must never enter floor-miss recovery.
const RETRY_SOLVE: &str = "pcurve_retry_collocation";

pub(crate) fn retry_failure(uniform: KernelRefusal, mut retry: KernelRefusal) -> KernelRefusal {
    if enabled() && crate::blend::is_pcurve_floor_refusal(&uniform) {
        if retryable(&retry) {
            return retry;
        }
        if let RefusalClass::Internal { what } = &mut retry.class {
            if what == "collocation" {
                *what = RETRY_SOLVE.into();
                return retry;
            }
        }
    }
    uniform
}

pub(super) fn retryable(error: &KernelRefusal) -> bool {
    matches!(&error.class, RefusalClass::Internal { what } if what == RETRY_SOLVE) && enabled()
}

