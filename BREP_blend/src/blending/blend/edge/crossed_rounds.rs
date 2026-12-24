//! A second round can consume the end of an earlier one. Both sections
//! bend into material at their common tangent plane. A surviving sliver
//! on the first cap still needs a taper.
use super::*;

/// A clamped rational quadratic with equal perpendicular tangent legs
/// and the quarter-circle weights. Start at the common tangent plane.
fn quarter(surface: &NurbsSurface, mut uv: [f64; 2], outward: Vec3) -> Option<(Vec3, f64, [f64; 2])> {
    let sweep = surface.linear_extrusion()?;
    let axis = sweep.direction.normalized().ok()?;
    let arc = &sweep.profile;
    let [lo, hi] = arc.domain().ok()?;
    if arc.degree != 2 || arc.knots.as_slice() != [lo, lo, lo, hi, hi, hi] {
        return None;
    }
    let [p, q, r] = arc.control_points.as_slice() else { return None };
    let i = if sweep.profile_is_u { 0 } else { 1 };
    let t = uv[i];
    let (p, r) = if (t - lo).abs() <= 1e-10 * (hi - lo) {
        uv[i] = lo;
        (p, r)
    } else if (t - hi).abs() <= 1e-10 * (hi - lo) {
        uv[i] = hi;
        (r, p)
    } else {
        return None;
    };
    if !((r.w / p.w - 1.).abs() <= 1e-12 && (q.w / p.w - std::f64::consts::FRAC_1_SQRT_2).abs() <= 1e-12) {
        return None;
    }
    let corner = q.point().ok()?;
    let along = corner.sub(p.point().ok()?);
    let radial = corner.sub(r.point().ok()?);
    let radius = radial.length();
    let bar = (1e-9 * radius).min(crate::KernelTolerances::default().model);
    if !(radius > crate::KernelTolerances::default().model
        && radial.sub(outward.scale(radius)).length() <= bar
        && (along.length() - radius).abs() <= bar
        && along.dot(outward).abs() <= bar
        && along.dot(axis).abs() <= bar && radial.dot(axis).abs() <= bar)
    {
        return None;
    }
    Some((axis, radius, uv))
}

pub(super) fn contact(rows: &FittedRows, wall_uv: Vec4, end: &FaceRecord, end_uv: [f64; 2], outward: Vec3) -> Option<[f64; 2]> {
    let (along, r, _) = quarter(&rows.surface, [wall_uv.x, wall_uv.y], outward)?;
    let (across, first, contact) = quarter(&end.surface, end_uv, outward)?;
    if along.dot(across).abs() > 1e-9 || r > first + 1e-12 * first {
        return None;
    }
    // At depth r the strip left on the first cap is
    // first - sqrt(first² - (first-r)²). Test the width without
    // subtracting two nearly equal lengths.
    let gap = first - r;
    let width = gap * gap / (first + (r * (2. * first - r)).sqrt());
    // Read the curvature at the exact arc end. A projected parameter
    // even one ulp outside it would take the linear extension with zero
    // curvature. Keep the actual station along the ruling.
    (width <= crate::KernelTolerances::default().model).then_some(contact)
}

/// `uv` with a parameter that stands past the patch's own edge by rounding
/// alone put back on it. One step outside, the patch is read as its linear
/// extension, whose curvature is zero: whether a round ends on an earlier
/// one's tangent edge would hang on the last digit of a projection.
pub(super) fn on_the_patch(surface: &NurbsSurface, uv: [f64; 2]) -> [f64; 2] {
    if !crate::switch!("BREP_BLEND_TANGENT_END_ON_PATCH", true) {
        return uv;
    }
    let settled = |t: f64, domain: Result<[f64; 2], String>| match domain {
        Ok([lo, hi]) if t < lo && lo - t <= 1e-10 * (hi - lo) => lo,
        Ok([lo, hi]) if t > hi && t - hi <= 1e-10 * (hi - lo) => hi,
        _ => t,
    };
    [settled(uv[0], surface.domain_u()), settled(uv[1], surface.domain_v())]
}
