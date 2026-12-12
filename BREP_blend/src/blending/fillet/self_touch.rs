//! A chamfer on an edge where the solid touches itself. Two bodies that meet
//! along a line (two cubes sharing only an upright edge, the prism of a
//! profile whose loop touches itself at a corner) leave two edges on one
//! line, each with two faces of its own: four faces meet there and no two of
//! them are one edge's faces alone, so a cut of "the edge" between two of
//! them is no chamfer of the solid's corner. It is refused as an input error
//! (conformance contract 3.0.1, item 10).
//!
//! The reading is exact: a point inside the picked edge lies on ANOTHER edge
//! of the same solid, within the solid's model tolerance (vertex identity and
//! exact coincidence), at a parameter inside that edge's own range. In a
//! manifold solid no two edges share an interior point, so nothing else is
//! refused.
use super::analyze::edge_and_faces;
use crate::topology::BrepSolid;
use crate::{KernelRefusal, KernelStage};

/// `BREP_CHAMFER_SELF_TOUCH` (on by default; `=0` lets a chamfer on a
/// self-touching edge through as before).
pub(super) fn chamfer_self_touch_on() -> bool {
    crate::switch!("BREP_CHAMFER_SELF_TOUCH", true)
}

/// The slug of the refusal.
pub const SELF_TOUCHING_EDGE_WHAT: &str = "self_touching_edge";

/// Refuse a blend of `edge_id` where the solid touches itself along it: a
/// point inside the edge (at a quarter, half or three quarters of its
/// parameter range) on another edge of the solid.
pub(super) fn check_not_self_touching(solid: &BrepSolid, edge_id: u64, entry: &str) -> Result<(), KernelRefusal> {
    if !chamfer_self_touch_on() {
        return Ok(());
    }
    let Ok((edge, _)) = edge_and_faces(solid, edge_id) else { return Ok(()) };
    if edge.degenerate {
        return Ok(());
    }
    let tolerance = crate::KernelTolerances::for_solid(solid, 1e-7).model;
    for fraction in [0.25, 0.5, 0.75] {
        let Ok(point) = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * fraction) else { continue };
        for other in &solid.edges {
            if other.id == edge.id || other.degenerate || !near_hull(&other.curve, point, tolerance) {
                continue;
            }
            let Ok(hit) = crate::project_point_to_curve(&other.curve, point) else { continue };
            let (lo, hi) = (other.t0.min(other.t1), other.t0.max(other.t1));
            if hit.distance <= tolerance && hit.u >= lo && hit.u <= hi {
                return Err(KernelRefusal::input(
                    KernelStage::Collect,
                    SELF_TOUCHING_EDGE_WHAT,
                    format!(
                        "{entry}: edge {edge_id} is where the solid touches itself — edge {} runs along it through ({:.6}, {:.6}, {:.6}), so more than two faces meet there and no blend between two of them is one",
                        other.id, point.x, point.y, point.z
                    ),
                ));
            }
        }
    }
    Ok(())
}

/// Whether `point` is within `tolerance` of the box of the curve's control
/// points (which holds the whole curve): a cheap test before projecting.
fn near_hull(curve: &crate::NurbsCurve, point: crate::Vec3, tolerance: f64) -> bool {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for control in &curve.control_points {
        let Ok(p) = control.point() else { return true };
        for (k, v) in [p.x, p.y, p.z].into_iter().enumerate() {
            lo[k] = lo[k].min(v);
            hi[k] = hi[k].max(v);
        }
    }
    [point.x, point.y, point.z]
        .into_iter()
        .enumerate()
        .all(|(k, v)| v >= lo[k] - tolerance && v <= hi[k] + tolerance)
}
