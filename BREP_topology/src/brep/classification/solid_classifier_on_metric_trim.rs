//! `BREP_CLASSIFY_ON_METRIC_TRIM` (default off): both On decisions, the projected foot's and a ray
//! hit within the On band of the point, read the trim with the metric band ([`super::metric_trim`]),
//! as the ray crossings already do, instead of one isotropic uv radius taken from the slower
//! parameter direction.
//!
//! On a chart whose speeds differ by orders (a cylinder wall of radius 1e-4 and height 10:
//! |Su| 6.6e-4, |Sv| 10), the isotropic radius `band / |Su|` is 1.5e-3 in uv, which along `v` is
//! 1.5e-2 in space. A point on the wall's carrier 2e-5 past its trim then read `Boundary` and the
//! classifier returned `On` for a point 8.3e-6 off the body. The metric read changes nothing unless
//! the isotropic read is `Boundary`, and keeps `Boundary` unless the band's ellipse, centre and
//! eight tips, agrees on one side.
use super::{metric_trim, FaceRecord, PolygonClass, Vec2};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_CLASSIFY_ON_METRIC_TRIM", false)
}

/// The trim read of the On decision at the foot `uv` for the spatial band `band`: the isotropic
/// read `isotropic` (already taken at `uv_band`) when the switch is off or when it is not
/// `Boundary`, else the metric read.
pub(super) fn on_trim(
    face: &FaceRecord,
    uv: Vec2,
    band: f64,
    isotropic: PolygonClass,
    trim: &dyn Fn(Vec2, f64) -> Result<PolygonClass, String>,
) -> Result<PolygonClass, String> {
    if isotropic != PolygonClass::Boundary || !enabled() {
        return Ok(isotropic);
    }
    metric_trim(face, uv.x, uv.y, band, trim)
}

