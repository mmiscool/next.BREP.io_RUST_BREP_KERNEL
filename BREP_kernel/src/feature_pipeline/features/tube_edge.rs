//! A short path can have a resolved bend even when every sample is
//! within the absolute tolerance used to nominate a straight segment.
use super::{NurbsCurve, Vec3, STRAIGHTNESS_SAMPLES};
use brep_topology::Resolution;

/// Tolerance rule, "The scale" and C. Read the bounded path once per
/// selection. The centre of the generating circle can be arbitrarily far
/// away and does not set the size of the sketch.
pub(super) fn path_resolution(curves: &[NurbsCurve]) -> Option<f64> {
    if !crate::switch!("BREP_TUBE_EDGE_RELATIVE", true) || curves.iter().all(|c| c.degree == 1 && c.control_points.len() == 2) {
        return None;
    }
    let points = curves.iter().flat_map(|curve| {
        curve.domain().into_iter().flat_map(move |[a, b]| {
            (0..=STRAIGHTNESS_SAMPLES).filter_map(move |i| {
                let t = if i == STRAIGHTNESS_SAMPLES { b } else { a + (b - a) * i as f64 / STRAIGHTNESS_SAMPLES as f64 };
                curve.evaluate(t).ok()
            })
        })
    });
    Some(Resolution::of_points(points).map_or(0.0, |res| res.r))
}

/// The open r-neighbourhood of the finite chord is convex. With positive
/// weights, containing every control point contains every intervening span.
/// Require forward travel as well, so a fold cannot be replaced by a line.
pub(super) fn within_chord(curve: &NurbsCurve, start: Vec3, end: Vec3, r: f64) -> bool {
    if curve.degree == 1 && curve.control_points.len() == 2 {
        return true;
    }
    let chord = end.sub(start);
    let length_sq = chord.dot(chord);
    let mut last = 0.0;
    for control in &curve.control_points {
        let Ok(point) = control.point() else { return false };
        let delta = point.sub(start);
        let along = delta.dot(chord) / length_sq;
        let gap = delta.sub(chord.scale(along.clamp(0., 1.))).length();
        if !(control.w > 0.0 && along >= last && gap < r) {
            return false;
        }
        last = along;
    }
    true
}

