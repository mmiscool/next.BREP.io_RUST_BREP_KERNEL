//! Profile tolerances depend on the section's own dimensions. The world
//! coordinates contribute only the roundoff needed to resolve its points.
use crate::{env_read::Mode, Vec3};
use brep_geometry::scale_frame::{self, ScaleFrame};

pub(crate) fn holes_mode() -> Mode {
    if scale_frame::legacy_forced() {
        return Mode::Off;
    }
    crate::mode_switch!("BREP_PROFILE_HOLES_EXTENT_SCALE", true)
}

pub(crate) fn for_holes(samples: &[Vec<Vec3>]) -> (f64, f64) {
    let frame = ScaleFrame::of_points(samples.iter().flatten().copied());
    let floor = brep_geometry::tolerance::DEFAULT_MODEL.max(frame.roundoff(4.));
    ((1e-7 * frame.size).max(floor), (1e-6 * frame.size).max(floor))
}

#[path = "section_repair.rs"]
pub(crate) mod repair;
