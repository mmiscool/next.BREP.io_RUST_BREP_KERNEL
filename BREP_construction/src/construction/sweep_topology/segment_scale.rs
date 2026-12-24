//! Length budget shared by the drafted extrusion and rib offset classifiers.
use super::{NurbsCurve, Vec3};
use crate::env_read::Mode;

#[derive(Clone, Copy)]
pub(super) struct Scale {
    extent: f64,
    pub(super) tolerance: f64,
    pub(super) minimum_chord: f64,
    pub(super) mode: Mode,
}

impl Scale {
    pub(super) const LEGACY: Self = Self {
        extent: 0.,
        tolerance: 1e-6,
        minimum_chord: 1e-6,
        mode: Mode::Off,
    };
    pub(super) fn mode() -> Mode {
        crate::mode_switch!("BREP_RIB_SEGMENT_SCALE", true)
    }

    pub(super) fn new(profile: &[NurbsCurve]) -> Self {
        let mode = Self::mode();
        if mode == Mode::Off {
            return Self::LEGACY;
        }
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for control in profile.iter().flat_map(|c| &c.control_points) {
            // The classifier reports unreadable points through its normal
            // evaluation/validation path.
            let Ok(p) = control.point() else { continue };
            for (i, x) in [p.x, p.y, p.z].into_iter().enumerate() {
                lo[i] = lo[i].min(x);
                hi[i] = hi[i].max(x);
            }
        }
        let extent = (hi[0] - lo[0]).hypot(hi[1] - lo[1]).hypot(hi[2] - lo[2]);
        let tolerance = (1e-12 * extent).max((1e-9 * extent).min(1e-6));
        Self {
            extent,
            tolerance,
            minimum_chord: tolerance,
            mode,
        }
    }

    /// Solve in a translated, unit-chord frame. Squaring a distant world
    /// position loses precisely the sagitta that distinguishes a shallow
    /// arc from its chord.
    pub(super) fn circle(self, a: Vec3, b: Vec3, c: Vec3, x: Vec3, y: Vec3) -> Option<(Vec3, f64)> {
        let size = c.sub(a).length();
        let plane = |p: Vec3| {
            let r = p.sub(a);
            [r.dot(x) / size, r.dot(y) / size]
        };
        let [u, v] = crate::circumcenter_2d([0., 0.], plane(b), plane(c))?;
        let center = a.add(x.scale(size * u)).add(y.scale(size * v));
        let r = a.sub(center).length();
        (r.is_finite() && r > 0.).then_some((center, r))
    }

    pub(super) fn straight(self, circle: Option<(Vec3, f64)>) -> bool {
        circle.is_none_or(|(_, r)| r > 1e6 * self.extent)
    }
}
