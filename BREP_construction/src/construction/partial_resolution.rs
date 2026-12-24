use super::{NurbsCurve, NurbsSurface, RevolveProfile, Vec3};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_REVOLVE_PARTIAL_RESOLUTION", true)
}

// A contact can fall between samples at any scale. Bracket local minima
// rather than comparing the sample to a fixed distance before refinement.
pub(super) fn minimum(
    curve: &NurbsCurve,
    t: f64,
    step: f64,
    distance: impl Fn(Vec3) -> f64,
) -> Result<bool, String> {
    if super::is_segment(curve) {
        return Ok(false);
    }
    let [a, b] = curve.domain()?;
    let middle = distance(curve.evaluate(t)?);
    let left = distance(curve.evaluate((t - step).max(a))?);
    let right = distance(curve.evaluate((t + step).min(b))?);
    Ok(middle <= left && middle <= right && (middle < left || middle < right))
}

pub(super) fn clear_surface(
    profile: &RevolveProfile,
    index: usize,
    origin: Vec3,
    angle: f64,
) -> Option<NurbsSurface> {
    if !enabled()
        || profile.axis_points[index]
        || profile.axis_points[(index + 1) % profile.points.len()]
    {
        return None;
    }
    brep_geometry::surface::revolve_angle_clear_of_axis(
        origin,
        profile.axis,
        &profile.curves[index],
        profile.axis_band.next_up(),
        angle,
        profile.axis_band,
    )
}

