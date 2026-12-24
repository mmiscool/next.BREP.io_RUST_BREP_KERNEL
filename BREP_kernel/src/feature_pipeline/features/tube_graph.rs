//! Endpoint resolution for the open paths of round and rectangular tubes.
use super::{Segment, Vec3};
use brep_topology::Resolution;

/// Use the selected paths themselves, including the interiors of curved
/// segments. An isolated ring has no graph nodes and cannot join another run.
/// Never identify the ends of a short, open segment with one another.
pub(super) fn node_band(segments: &[Segment]) -> f64 {
    let mut points = Vec::with_capacity(2 * segments.len());
    let mut shortest = f64::INFINITY;
    for segment in segments {
        let (a, b) = (segment.start, segment.end);
        points.extend([a, b]);
        shortest = shortest.min(a.sub(b).length());
        if let Some(curve) = &segment.curve {
            if let Ok([lo, hi]) = curve.domain() {
                points.extend((1..16).filter_map(|i| curve.evaluate(lo + (hi - lo) * i as f64 / 16.0).ok()));
            }
        }
    }
    Resolution::of_points(points).map_or(0.0, |res| res.r.min(0.25 * shortest))
}

/// A nonzero endpoint gap can be closed only if the pair is isolated.
/// Exact repeats of either endpoint, including a junction shared by several
/// arms, do not constitute a third location.
pub(super) fn isolated(a: Vec3, b: Vec3, gap: f64, segments: &[Segment]) -> bool {
    gap == 0.0 || segments.iter().flat_map(|s| [s.start, s.end]).all(|p| {
        let nearest = p.sub(a).length().min(p.sub(b).length());
        nearest == 0.0 || nearest > 2.0 * gap
    })
}

