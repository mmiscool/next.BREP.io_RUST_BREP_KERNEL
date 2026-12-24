//! World-space rounding can exceed a boundary budget based only on extent.
//! Keep the original accuracy wherever it is representable. This allowance
//! is for evaluating carrier equations, never for moving a vertex further.
use super::BrepSolid;

pub(super) fn accuracy(solid: &BrepSolid, requested: f64, movement: f64) -> Option<f64> {
    let mut position = 0.0_f64;
    for v in &solid.vertices {
        for coordinate in [v.point.x, v.point.y, v.point.z] {
            if !coordinate.is_finite() {
                return None;
            }
            position = position.max(coordinate.abs());
        }
    }
    floor(position, requested, movement)
}

fn floor(position: f64, requested: f64, movement: f64) -> Option<f64> {
    // Allow for repeated differences, projection and reconstruction. Do not
    // relax a fit when even its entire 1:4 budget cannot fit inside the
    // independent displacement guard.
    let roundoff = 64.0 * f64::EPSILON * position;
    (roundoff > requested && 5.0 * roundoff < movement).then_some(roundoff)
}

