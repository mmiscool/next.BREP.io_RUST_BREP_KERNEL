//! A line past a rim can project onto the rim itself. Test the authored
//! chart point as well as the fitted curve before declining that placement.
use super::face::chart_point;
use super::geometry::{Loop, Segment};
use crate::NurbsSurface;
use brep_geometry::FaceMap;
use brep_topology::Resolution;

pub(super) struct Band<'a> {
    map: &'a FaceMap,
    r: f64,
}

impl<'a> Band<'a> {
    pub(super) fn new(map: &'a FaceMap, segments: &[Segment], loops: &[Loop]) -> Option<Self> {
        if !crate::switch!("BREP_SKETCH_FACE_BAND", true) {
            return None;
        }
        // Rule B. Measure the bounded sketch once. The supporting face can
        // be much larger, and translation contributes only the ulp floor.
        let whole = loops
            .iter()
            .flat_map(|lp| lp.entries.iter().map(|(s, _)| s));
        let mut points = Vec::new();
        for segment in segments.iter().chain(whole) {
            for i in 0..=32 {
                let [x, y] = chart_point(segment, i as f64 / 32.0);
                points.push(map.to_face(x, y).ok()?);
            }
        }
        let r = Resolution::of_points(points)?.r;
        (r.is_finite() && r > 0.).then_some(Self { map, r })
    }

    pub(super) fn past_end(
        &self,
        surface: &NurbsSurface,
        gap: f64,
        segment: &Segment,
        t: f64,
    ) -> bool {
        gap > self.r && self.confirm(surface, segment, t).unwrap_or(false)
    }

    fn confirm(&self, surface: &NurbsSurface, segment: &Segment, t: f64) -> Result<bool, String> {
        let [x, y] = chart_point(segment, t);
        let point = self.map.to_face(x, y)?;
        let foot = crate::project_point_to_surface(surface, point)?;
        let (at, du, dv) = surface.deriv1(foot.u, foot.v)?;
        let delta = point.sub(at);
        if delta.length() <= self.r {
            return Ok(false);
        }
        // Only outward displacement at a bounded end counts. An interior
        // projection residual or a periodic seam is insufficient.
        let (closed_u, closed_v) = surface.closed_directions()?;
        let outward =
            |p, [lo, hi]: [f64; 2], speed: f64| (p == lo && speed < 0.) || (p == hi && speed > 0.);
        Ok(
            (!closed_u && outward(foot.u, surface.domain_u()?, delta.dot(du)))
                || (!closed_v && outward(foot.v, surface.domain_v()?, delta.dot(dv))),
        )
    }
}
