//! A through corner has two overlapping wedges. Arranging all the
//! overlapping pairs together can leave an open loop at a tangent end.
//! Try the same binary fold that recovers that arrangement, in its
//! power-of-two working frame, before paying for both arrangements.
use super::*;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

/// At height t past an end, the extra area is (1 − π/4) times the
/// square of max(r − sqrt(d² − t²), 0). Integrate over both ends.
/// Decline shallow slivers whose gain could be lost in cancellation.
fn gain(corner: &Corner, d: f64) -> Option<f64> {
    let r = corner.radius;
    if !(corner.open == [true, true]
        && (corner.span - FRAC_PI_2).abs() < 1e-10
        && r > 0.25 * d
        && r < d)
    {
        return None;
    }
    let q = (d * d - r * r).sqrt();
    let j = (r * r + d * d) * (d - q)
        - (d.powi(3) - q.powi(3)) / 3.0
        - r * (d * d * (r / d).asin() - q * r);
    Some(2.0 * (1.0 - FRAC_PI_4) * j)
}

pub(super) fn join(
    parts: &[BrepSolid],
    corners: &[Corner],
    d: f64,
    options: &BooleanOptions,
) -> Option<BrepSolid> {
    if corners.len() < 2
        || parts.len() != 1 + 2 * corners.len()
        || options.imprint.maximum_ssi_step.is_some()
        || options.imprint.section_area_pierces.is_some()
    {
        return None;
    }
    let extra: f64 = corners.iter().map(|c| gain(c, d)).sum::<Option<_>>()?;
    let factor = crate::rescale::large_guard_factor(crate::rescale::bounds_of(parts.iter())?)?;
    if !(0.0625..=0.5).contains(&factor) {
        return None;
    }
    let base = solid_mass_properties(&parts[0]).ok()?.volume;
    if !(base > 0.0 && extra > 1e-7 * base) {
        return None;
    }
    let working = |s| crate::rescale::scale_operand(s, factor, "boolean").ok();
    let mut body = working(&parts[0])?;
    for wedge in &parts[1..] {
        body = crate::boolean_operation(&body, &working(wedge)?, BooleanOperation::Union, options)
            .ok()?;
    }
    let union = crate::rescale::scale_operand(&body, factor.recip(), "boolean").ok()?;
    let volume = solid_mass_properties(&union).ok()?.volume;
    (union.shells.len() == 1
        && (volume - base - extra).abs() < 1e-9 * base
        && union.validate().is_empty())
    .then_some(union)
}

