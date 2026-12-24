//! `BREP_BOOLEAN_CONTACT_RETRY` (default off): a second attempt at model scale for operands whose
//! faces touch within the operation's resolution `r`.
//!
//! A large operation that refuses at model scale is tried on operands scaled down
//! (`WorkingScale`), where true corners a few tens of `r` apart fall inside the weld and come back
//! as one, off the faces they bound. With the switch on, one more attempt runs at model scale
//! between the two, with the rules of `imprint/contact.rs`. Its body is held to the perturbation
//! ladder's bar: it agrees with the operation of the operands on sampled points
//! (`oracle::boolean_semantic_disagreement`) and stands on them as given
//! (`perturb_in_place::off_place`; no inclusion-exclusion volume is read, since none has been
//! computed before the ladder). Otherwise the scaled attempt runs as before. An operation that
//! builds at model scale never comes here.
use super::perturb_in_place::off_place;
use crate::{BooleanOperation, BrepSolid, KernelRefusal};

/// `refused` again, or the body the second attempt builds in place.
pub(super) fn retry(
    first: &BrepSolid,
    second: &BrepSolid,
    operation: BooleanOperation,
    refused: KernelRefusal,
    attempt: impl FnOnce() -> Result<BrepSolid, KernelRefusal>,
) -> Result<BrepSolid, KernelRefusal> {
    if !crate::switch!("BREP_BOOLEAN_CONTACT_RETRY", false) {
        return Err(refused);
    }
    let fires = crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES");
    let body = match crate::imprint::contact::attempt(attempt) {
        Ok(body) => body,
        Err(again) => {
            if fires {
                eprintln!("contact retry: {operation:?} refused: {}", again.message);
            }
            return Err(refused);
        }
    };
    let off = match crate::oracle::boolean_semantic_disagreement(first, second, operation, &body, 400) {
        Ok(report) if report.considered >= 30 && !report.is_flagged() => off_place(first, second, operation, &body, None),
        Ok(report) => Some(format!("disagrees with the operands on {:.4} of {} samples", report.disagreement_rate, report.considered)),
        Err(error) => Some(format!("cannot be sampled: {}", error.message)),
    };
    if fires {
        eprintln!("contact retry: {operation:?} {}", off.as_deref().unwrap_or("built in place"));
    }
    if off.is_some() { Err(refused) } else { Ok(body) }
}
