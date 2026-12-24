//! The validator's uv-wire unwrap in closed form (finding
//! topo-brep-props-11; `BREP_VALIDATE_UV_UNWRAP_FOLD`, default on).
//!
//! `validate_uv_wire` brings each sampled pcurve point within half a period of the one before by
//! stepping a whole period at a time. A corrupt pcurve far outside its period costs `gap/span`
//! steps, and past about 2^52 spans (or with an infinite value, or a zero span) the step no longer
//! changes the value and the loop never ends. With the switch on, a jump of at most four spans
//! keeps the stepping loops (ordinary bodies are bit-identical); a larger jump is folded in one
//! step, `d - span * round(d / span)`; a value or span that is not finite or not positive is left
//! as read. The function never adds an issue: an unwrapped point only feeds the wire's warnings.
use std::sync::atomic::{AtomicUsize, Ordering};

static FOLDED: AtomicUsize = AtomicUsize::new(0);
static LEFT_AS_READ: AtomicUsize = AtomicUsize::new(0);

fn fold_on() -> bool {
    crate::switch!("BREP_VALIDATE_UV_UNWRAP_FOLD", true)
}

/// Fires so far: (jumps folded in closed form, values left as read).
pub fn census() -> (usize, usize) {
    (FOLDED.load(Ordering::Relaxed), LEFT_AS_READ.load(Ordering::Relaxed))
}

/// `value` brought within half a `span` of `previous` (one coordinate of a uv sample).
pub(crate) fn unwrap_coordinate(value: f64, previous: f64, span: f64) -> f64 {
    if fold_on() {
        let jump = value - previous;
        if !jump.is_finite() || !span.is_finite() || span <= 0.0 {
            LEFT_AS_READ.fetch_add(1, Ordering::Relaxed);
            if crate::profile::profile_enabled() { profile_line!("uv_unwrap left_as_read jump={jump:e} span={span:e}"); }
            return value;
        }
        if jump.abs() > 4.0 * span {
            FOLDED.fetch_add(1, Ordering::Relaxed);
            if crate::profile::profile_enabled() { profile_line!("uv_unwrap folded jump={jump:e} span={span:e}"); }
            return previous + (jump - span * (jump / span).round());
        }
    }
    stepped(value, previous, span)
}

/// The validator's original loops, unchanged.
fn stepped(mut value: f64, previous: f64, span: f64) -> f64 {
    while value - previous > span * 0.5 {
        value -= span;
    }
    while value - previous < -span * 0.5 {
        value += span;
    }
    value
}

