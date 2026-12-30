//! A stepped hole's open end, re-drilled as one solid with its run-on.
//!
//! The stack is cut piece by piece, and the run-on past an open end starts
//! where the end piece's vertices stop. On a round wall that is the plane
//! touching the wall along a ruling, so the piece's rim and the hole's mouth
//! are tangent there, and the cut joined them where they stood apart: a slid
//! counterbore through a tube came back with a rim 227 resolutions off its
//! wall. The run-on continues the end piece's own surface, so the two are one
//! cylinder or cone; built as one there is no rim to meet the mouth.
//!
//! Only for a stack of two pieces or more: with one piece both run-ons would
//! start at its two ends, and it stays today's.

/// `BREP_REDRILL_END_RUNS_ON`: on by default.
pub(super) fn enabled() -> bool {
    crate::switch!("BREP_REDRILL_END_RUNS_ON", true)
}

/// Whether the end pieces of a stack of `pieces` are built with their run-ons
/// on a road asked to join them.
pub(super) fn applies(joined: bool, pieces: usize) -> bool {
    joined && pieces >= 2
}

/// Says, under `BREP_DEBUG_FALLBACK_FIRES`, that a stack was cut joined.
pub(super) fn fired() {
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("redrill end runs on: a stepped hole's open end cut as one solid with its run-on");
    }
}
