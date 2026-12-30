//! `BREP_IMPRINT_TOUCH_VERTEX` (default off): a marched section gets a vertex where a face's edge
//! touches the other face in passing.
//!
//! An edge tangent to the other face at one point, and off it on the same side to either hand,
//! meets the section there: the two part as the square of the distance along them. The crossing
//! search reports a tangential hit, which a marched section skipped as a graze, so the rim of a
//! tool standing on the lowest line of a channel had no vertex where the channel's section comes
//! down to it.
//!
//! An exact section keeps the rule it has (`exact_touch` in `builder`): which of its touches are
//! junctions was settled case by case there.
//!
//! The place is read from the edge and the face alone: where the edge's tangent lies in the face's
//! tangent plane. Neither the hit nor a pierce near it is precise there; both stop anywhere within
//! the square root of their tolerance.
use crate::topology::EdgeRecord;
use crate::{project_point_to_surface, NurbsCurve, NurbsSurface, Vec3};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_IMPRINT_TOUCH_VERTEX", false)
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Touch {
    /// The edge's parameter at the touch.
    pub t: f64,
    pub point: Vec3,
    /// The edge's range round the touch within ten resolutions of the face: every hit and pierce
    /// in it is this touch.
    pub range: [f64; 2],
    /// How far the edge stands off the face there.
    pub height: f64,
}

/// The share of a resolution an edge may stay clear of the face and still touch it. Where it dips
/// through, its two crossings within a resolution are one touch; a gap is material, or room, that
/// the solids have, and a boolean that can keep it does.
const CLEAR: f64 = 0.01;

/// The touch beside the edge's parameter `near`. `None` unless the edge leaves `surface` by ten
/// resolutions on both hands, to the same side, and between them goes through it by one resolution
/// at most or stays clear of it by a hundredth.
pub(super) fn beside(edge: &EdgeRecord, near: f64, surface: &NurbsSurface, r: f64) -> Option<Touch> {
    // The signed distance off the face and its slope along the edge.
    let read = |t: f64| -> Option<(f64, f64)> {
        let point = edge.curve.evaluate(t).ok()?;
        let foot = project_point_to_surface(surface, point).ok()?;
        let normal = surface.normal(foot.u, foot.v).ok()?;
        let off = point.sub(foot.point);
        let height = off.dot(normal);
        // A foot held at the patch's border is not under the point.
        if off.sub(normal.scale(height)).length() > r {
            return None;
        }
        let tangent = edge.curve.derivatives(t, 1).ok()?.get(1).copied()?;
        Some((height, tangent.dot(normal)))
    };
    let leaves = |side: f64| -> Option<(f64, f64, f64)> {
        let mut step = (edge.t1 - edge.t0) * 2.0_f64.powi(-20);
        loop {
            let t = near + side * step;
            if !(t > edge.t0 && t < edge.t1) {
                return None;
            }
            let (height, slope) = read(t)?;
            if height.abs() >= 10.0 * r {
                return Some((t, height, slope));
            }
            step *= 2.0;
        }
    };
    let (mut low, mut high) = (leaves(-1.0)?, leaves(1.0)?);
    let (range, side) = ([low.0, high.0], low.1);
    if low.1 * high.1 <= 0.0 || low.2 * high.2 >= 0.0 {
        return None;
    }
    for _ in 0..60 {
        let t = 0.5 * (low.0 + high.0);
        if !(t > low.0 && t < high.0) {
            break;
        }
        let (height, slope) = read(t)?;
        if slope * low.2 > 0.0 {
            low = (t, height, slope);
        } else {
            high = (t, height, slope);
        }
    }
    let t = 0.5 * (low.0 + high.0);
    let height = read(t)?.0;
    let allowed = if height * side > 0.0 { CLEAR * r } else { r };
    (height.abs() <= allowed).then_some(Touch { t, point: edge.curve.evaluate(t).ok()?, range, height: height.abs() })
}

/// Where the touch lies on the section, within one resolution of it.
pub(super) fn on_section(section: &NurbsCurve, touch: &Touch, r: f64) -> Option<f64> {
    let foot = crate::project_point_to_curve(section, touch.point).ok()?;
    (foot.distance <= r).then_some(foot.u)
}

