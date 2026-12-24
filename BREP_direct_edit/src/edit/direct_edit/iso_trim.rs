//! A closed trim can start and end at the same quadrant of a circle and have
//! its midpoint on the opposite quadrant. Those three samples alone then
//! look like an iso. Retry a failed intrinsic push with the trim's image.

use super::{BrepSolid, NurbsCurve, Vec3};
use crate::KernelRefusal;

#[derive(Clone, Copy)]
pub(super) enum Axis {
    U,
    V,
}

pub(super) enum Check {
    Off,
    Inspect,
    Suspect,
    Retry,
}

pub(super) fn recover(
    build: impl Fn(&mut Check) -> Result<BrepSolid, KernelRefusal>,
) -> Result<BrepSolid, KernelRefusal> {
    let mut check = if crate::switch!("BREP_ISO_TRIM_POLYGON", true) {
        Check::Inspect
    } else {
        Check::Off
    };
    let original = build(&mut check);
    if original.is_err() && matches!(check, Check::Suspect) {
        return build(&mut Check::Retry).or(original);
    }
    original
}

impl Check {
    // Positive rational weights bound the whole trim by its Cartesian
    // control polygon. Require a span along the free coordinate too.
    pub(super) fn use_image(
        &mut self,
        curve: &NurbsCurve,
        axis: Axis,
        a: Vec3,
        b: Vec3,
        band: f64,
    ) -> bool {
        if matches!(self, Self::Off | Self::Suspect) {
            return false;
        }
        let (held, has_span) = match axis {
            Axis::U => (a.x, a.y != b.y),
            Axis::V => (a.y, a.x != b.x),
        };
        if !curve
            .control_points
            .iter()
            .all(|p| p.w.is_finite() && p.w > 0.0)
        {
            return false;
        }
        if has_span
            && curve.control_points.iter().all(|p| {
                let c = match axis {
                    Axis::U => p.x,
                    Axis::V => p.y,
                };
                (c / p.w - held).abs() <= band
            })
        {
            return false;
        }
        if matches!(self, Self::Retry) {
            return true;
        }
        *self = Self::Suspect;
        false
    }

    pub(super) fn intrinsic_axis(
        &mut self,
        curve: &NurbsCurve,
        [a, b, m]: [Vec3; 3],
        tolerance: f64,
        [u_band, v_band]: [f64; 2],
    ) -> Option<Axis> {
        let (axis, band) = if (a.x - b.x).abs() <= tolerance && (a.x - m.x).abs() <= tolerance {
            (Axis::U, u_band)
        } else if (a.y - b.y).abs() <= tolerance && (a.y - m.y).abs() <= tolerance {
            (Axis::V, v_band)
        } else {
            return None;
        };
        (!self.use_image(curve, axis, a, b, band)).then_some(axis)
    }
}

