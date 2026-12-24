//! Verify a native sphere or cylinder against the analytic projector's
//! frame. Recognition alone permits larger errors than the tracking floor.
use crate::{NurbsSurface, Vec3};

pub(super) fn padding(
    surface: &NurbsSurface,
    origin: Vec3,
    extent: f64,
    offer: f64,
    local_net: impl FnOnce() -> Option<NurbsSurface>,
) -> Option<f64> {
    // Size the geometric error by the part. Separately allow for rounding
    // homogeneous coordinates and evaluating the weighted net in world
    // space. At extreme offsets that alone can exhaust the offer.
    let rounding = f64::EPSILON * origin.x.abs().max(origin.y.abs()).max(origin.z.abs());
    // The projector drops azimuth within 1e-14 * (1 + |z|) of the axis.
    // Leave room for either azimuth at the cutoff near a sphere's pole.
    let pad = 1e-11 * extent + 1e-13 + 64.0 * rounding;
    if !(extent > 0.0 && pad < 0.1 * offer) {
        return None;
    }
    let local = local_net()?;
    if surface.degree_u != local.degree_u
        || surface.degree_v != local.degree_v
        || surface.knots_u != local.knots_u
        || surface.knots_v != local.knots_v
        || surface.control_points.len() != local.control_points.len()
    {
        return None;
    }
    // Positive rational weights >= 1/2 give a convex average of control
    // errors. Their relative error <= 2e-13 perturbs that average by less
    // than 2e-12 times the extent. Compare in the local frame.
    for (row, reference) in surface.control_points.iter().zip(&local.control_points) {
        if row.len() != reference.len() {
            return None;
        }
        for (a, b) in row.iter().zip(reference) {
            let error = a.point().ok()?.sub(origin).sub(b.point().ok()?).length();
            if !((a.w - b.w).abs() <= 1e-13 && error <= 1e-13 * extent + 12.0 * rounding) {
                return None;
            }
        }
    }
    Some(pad)
}
