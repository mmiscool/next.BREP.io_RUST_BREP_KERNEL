//! `BREP_IMPRINT_SETTLED_RUN_END` with `BREP_IMPRINT_TANGENT_DEPARTURE` (default off) never costs a
//! body: the rules act only inside a boolean entered here, each on its own, and where it refuses after their rules acted, it runs once more without them.
//!
//! The rules (`imprint/settled_run_end.rs`, `imprint/tangent_departure.rs`) end a section where it
//! truly ends. A few joins that built with the end drawn to the tangent rim refuse with it, by a
//! fitted section that strays across an edge beside the tangency by more than the resolution. The
//! second run's answer, body or refusal, is the one the boolean gives with the pair off, and is
//! returned as it is.
use super::perturb_in_place::off_place;
use crate::imprint::settled_run_end;
use crate::{BooleanOperation, BrepSolid, KernelRefusal};

/// The answer of `attempt`, the whole boolean of `operands` past its entry, run with the rules and
/// where they cost it without. With the rules off, or inside a run without them, `attempt` as it is.
pub(super) fn run(
    operands: &[&BrepSolid],
    operation: BooleanOperation,
    attempt: impl Fn() -> Result<BrepSolid, KernelRefusal>,
) -> Result<BrepSolid, KernelRefusal> {
    let Some((answer, acted)) = settled_run_end::guarded(&attempt) else { return attempt() };
    if answer.is_ok() || !acted {
        return answer;
    }
    let today = settled_run_end::without(attempt);
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        // Reported, never a reason to refuse: `off_place` can also object to a true body.
        let reading = match (&today, operands) {
            (Ok(body), [first, second]) => off_place(first, second, operation, body, None).unwrap_or_else(|| "built in place".into()),
            (Ok(_), _) => "built".into(),
            (Err(_), _) => "refused too".into(),
        };
        eprintln!("settled first: {operation:?} refused, without the rules {reading}");
    }
    today
}
