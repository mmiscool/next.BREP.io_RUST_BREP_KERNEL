//! A cutter end pad within the model's tolerance is no pad.
//!
//! The pad is how far a selected edge's cutter must run past the end the
//! evolving body left it. For an edge no other blend has trimmed it is the
//! difference of one point measured twice: zero, or a few units in the last
//! place. Any pad sends the edge to the square-ended cutter.
use super::tool::ToolEnds;
use crate::BrepSolid;

pub(super) fn settled(solid: &BrepSolid, ends: ToolEnds) -> ToolEnds {
    if !crate::switch!("BREP_FILLET_PAD_ABOVE_TOLERANCE", true) || ends == ToolEnds::default() {
        return ends;
    }
    let Some(r) = crate::Resolution::of(&[solid]).map(|resolution| resolution.r) else { return ends };
    let settle = |pad: f64| if pad <= r { 0.0 } else { pad };
    let settled = ToolEnds { start: settle(ends.start), end: settle(ends.end) };
    if settled != ends {
        crate::blend::record_count("count.cutter.pad_within_tolerance", 1);
    }
    settled
}
