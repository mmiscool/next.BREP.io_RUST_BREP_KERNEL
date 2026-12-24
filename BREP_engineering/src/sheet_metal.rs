//! Constant K-factor bend geometry for sheet-metal flat layouts.
//!
//! The bend angle is the turn from flat, so a right-angle bend is 90°.
//! Machinery's Handbook, 27th ed., pp. 1337–1340 describes bend stock allowances.

use crate::{nonnegative, positive};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BendDimensions {
    /// Neutral-axis length through the bend.
    pub allowance_mm: f64,
    /// Distance from the outside tangent to the virtual sharp corner, per leg.
    pub outside_setback_mm: f64,
    /// Subtract this from the sum of outside leg lengths to get the flat length.
    pub deduction_mm: f64,
}

/// Lay out a single bend. `k_factor` locates the neutral axis from the inner surface
/// as a fraction of thickness. Setbacks and deductions require a turn below 180°.
pub fn bend_dimensions(
    thickness_mm: f64,
    inside_radius_mm: f64,
    angle_degrees: f64,
    k_factor: f64,
) -> Option<BendDimensions> {
    if !positive(thickness_mm)
        || !nonnegative(inside_radius_mm)
        || !(0.0..180.0).contains(&angle_degrees)
        || !(0.0..=1.0).contains(&k_factor)
    {
        return None;
    }
    let angle = angle_degrees.to_radians();
    let allowance_mm = angle * (inside_radius_mm + k_factor * thickness_mm);
    let outside_setback_mm = (inside_radius_mm + thickness_mm) * (angle / 2.0).tan();
    let deduction_mm = 2.0 * outside_setback_mm - allowance_mm;
    [allowance_mm, outside_setback_mm, deduction_mm]
        .into_iter()
        .all(f64::is_finite)
        .then_some(BendDimensions {
            allowance_mm,
            outside_setback_mm,
            deduction_mm,
        })
}
