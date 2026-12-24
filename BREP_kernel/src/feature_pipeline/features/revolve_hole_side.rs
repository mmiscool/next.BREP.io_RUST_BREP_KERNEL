//! A control polygon may straddle the axis while its curve stays clear.
//! Subdivide the signed-distance polynomials only. The cutter keeps the
//! original splines, edge names and parameter ranges.
use super::{SketchProfile, Vec3};
use crate::feature_pipeline::ProfileLoop;
use brep_geometry::curve::bezier_decompose_raw;
use brep_topology::Resolution;
use std::cell::OnceCell;

#[derive(Default)]
pub(super) struct Review {
    clearance: OnceCell<Option<f64>>,
    // Preserve the first refusal if any later step fails to build the solid.
    pub(super) refusal: Option<String>,
}

impl Review {
    pub(super) fn check(
        &mut self,
        profile: &SketchProfile,
        hole: &ProfileLoop,
        origin: Vec3,
        side: Vec3,
        radians: f64,
        refusal: String,
    ) -> Result<(), String> {
        if !crate::switch!("BREP_REVOLVE_HOLE_SUBDIVIDE", true) {
            return Err(refusal);
        }
        let band = self.clearance.get_or_init(|| clearance(profile, radians));
        if !band.is_some_and(|r| clear_on_one_side(hole, origin, side, r)) {
            return Err(refusal);
        }
        self.refusal.get_or_insert(refusal);
        Ok(())
    }
}

// Rule C. Use bounded profile samples once, never the control polygon.
// Also stay outside prepare_profile's legacy axis band whenever the
// full-turn resolution guard is unavailable.
fn clearance(profile: &SketchProfile, radians: f64) -> Option<f64> {
    let mut points = Vec::new();
    for curve in profile.regions.iter().flatten().flat_map(|lp| &lp.curves) {
        let [a, b] = curve.domain().ok()?;
        for i in 0..=16 {
            let t = if i == 16 { b } else { a + (b - a) * i as f64 / 16.0 };
            points.push(curve.evaluate(t).ok()?);
        }
    }
    let r = Resolution::of_points(points)?.r;
    if !r.is_finite() || r <= 0.0 {
        return None;
    }
    let scaled =
        radians > std::f64::consts::TAU - 1e-9 && brep_construction::revolve_topology::profile_scale_enabled();
    Some(if scaled { r } else { r.max(0.001) })
}

fn clear_on_one_side(hole: &ProfileLoop, origin: Vec3, side: Vec3, band: f64) -> bool {
    let Some(first) = hole
        .curves
        .first()
        .and_then(|c| c.control_points.first())
        .and_then(|cp| cp.point().ok())
    else {
        return false;
    };
    let normal = if first.sub(origin).dot(side) < 0.0 {
        side.scale(-1.0)
    } else {
        side
    };
    hole.curves.iter().all(|curve| {
        // Positive weights make the denominator positive. The numerator
        // of signed distance minus the band is an ordinary scalar spline.
        let mut margins = Vec::with_capacity(curve.control_points.len());
        for cp in &curve.control_points {
            let Ok(point) = cp.point() else { return false };
            let margin = (point.sub(origin).dot(normal) - band) * cp.w;
            if cp.w <= 0.0 || !margin.is_finite() {
                return false;
            }
            margins.push(margin);
        }
        if margins.iter().all(|&d| d > 0.0) {
            return true;
        }
        bezier_decompose_raw(&curve.knots, &margins, curve.degree, 0.0, |a, b, t| {
            t * a + (1.0 - t) * b
        })
        .is_some_and(|spans| !spans.is_empty() && spans.iter().all(|span| positive(span, 16)))
    })
}

/// A nonpositive endpoint disproves strict clearance. A nonpositive
/// interior control only calls for a tighter hull, up to the depth limit.
fn positive(span: &[f64], depth: usize) -> bool {
    if span.iter().all(|&d| d > 0.0 && d.is_finite()) {
        return true;
    }
    if depth == 0 || span[0] <= 0.0 || span[span.len() - 1] <= 0.0 {
        return false;
    }
    let mut left = span.to_vec();
    let mut right = span.to_vec();
    for i in 1..span.len() {
        for j in 0..span.len() - i {
            right[j] = right[j].midpoint(right[j + 1]);
        }
        left[i] = right[0];
    }
    positive(&left, depth - 1) && positive(&right, depth - 1)
}

