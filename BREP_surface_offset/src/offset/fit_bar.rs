//! The bar of a carrier's fit, taken from the body it is offset from.
//!
//! The kernel's rule is a body within `r` of the true one, `r` being the
//! source body's resolution. The fit of an offset carrier is one error among
//! several (a pole's reading, the trims), so it is held to half of `r` and the
//! rest is theirs. The fit's own bar, the surface intersection contract over
//! the source net's extent, is a little above `r` on an ordinary body.
//!
//! `r` is read from the body handed to the carrier, in the units the fit works
//! in. That body is the operation's source, or one of: a copy of it with one
//! face carved, a piece of it cut off by planes, the source run on past its
//! openings by twice the thickness (a rounded shell's cavity), or its rescaled
//! copy. No carrier is the offset of an offset, so the fits' errors do not add.
//!
//! Today's fit is made first. The body's bar is tried only where that fit
//! stopped under its own bar, over the body's, with rounds left, and is kept
//! only when it measures nearer; so the result is never further off than
//! today's, and a fit that runs out of rounds costs nothing more.
use crate::BrepSolid;
use std::cell::Cell;

thread_local! {
    static HELD: Cell<Option<f64>> = const { Cell::new(None) };
}

/// Puts back what was held before.
pub(super) struct Held(Option<f64>);

impl Drop for Held {
    fn drop(&mut self) {
        HELD.with(|held| held.set(self.0));
    }
}

/// Holds half of `solid`'s resolution as the bar of every carrier fitted on this
/// thread until the guard drops. Nothing is held with the switch off or for a
/// body without a finite point, and a body held further out stays.
pub(super) fn hold(solid: &BrepSolid) -> Held {
    let bar = crate::switch!("BREP_OFFSET_FIT_TO_RESOLUTION", true)
        .then(|| brep_topology::Resolution::of(&[solid]))
        .flatten()
        .map(|resolution| 0.5 * resolution.r)
        .filter(|bar| bar.is_finite() && *bar > 0.0);
    let before = HELD.with(Cell::get);
    HELD.with(|held| held.set(bar.or(before)));
    Held(before)
}

/// The bar held for this thread's fits, if any.
pub(super) fn held() -> Option<f64> {
    HELD.with(Cell::get)
}
