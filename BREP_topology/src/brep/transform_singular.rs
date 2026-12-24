//! `BREP_AFFINE_RELATIVE_SINGULAR` (default on): whether an affine map's linear part is singular,
//! judged by its conditioning rather than its absolute determinant. `AffineTransform::new`
//! refuses `|det| <= 1e-14`, a bound on a length-cubed quantity, so a perfectly conditioned
//! uniform scale of 1/400000 (det 1.56e-17) is refused while it inverts exactly (the
//! inverse similarity of a planar sliver with a 1e-9 tip).
//!
//! With the switch, a map today's bound calls singular is accepted when its Hadamard ratio, `|det|`
//! against the product of its column lengths `|c1| |c2| |c3|`, is above 1e-14. That ratio is 1 for
//! any rotation times any scale and falls toward 0 as columns turn parallel; for unit columns it
//! is exactly today's test, and a zero column stays singular. A map today accepts is never
//! refused (a large, poorly conditioned map keeps today's answer), so the switch only admits maps
//! that are plainly invertible.

/// The bound on the Hadamard ratio, today's absolute bound read against unit columns.
const RATIO: f64 = 1e-14;

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_AFFINE_RELATIVE_SINGULAR", true)
}

/// Whether the linear part of row-major `elements` (with determinant `det`) is singular: today's
/// absolute bound, unless the Hadamard ratio shows the map well conditioned.
pub(super) fn singular(elements: &[f64; 16], det: f64) -> bool {
    if !(det.abs() <= 1e-14) {
        return false;
    }
    let m = elements;
    let column = |c: usize| (m[c] * m[c] + m[4 + c] * m[4 + c] + m[8 + c] * m[8 + c]).sqrt();
    let product = column(0) * column(1) * column(2);
    !(product > 0.0) || det.abs() <= RATIO * product
}

