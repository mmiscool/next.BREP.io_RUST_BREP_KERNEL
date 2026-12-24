//! `BREP_COALESCE_EXACT_REJOIN` (default off): two exact pieces that are one exact curve rejoin as
//! that curve. `concatenate_exact_curve_pieces` joins with a knot of degree multiplicity at the
//! split, which reproduces both pieces exactly but always adds controls: two equal-speed collinear
//! halves of a line came back as a three-control line, which consumers that read a straight edge
//! as two controls refuse (the blind dimple plug in BREP_offset).
//!
//! With the switch, the split knot is removed one occurrence at a time (`NurbsCurve::remove_knot`,
//! on the homogeneous poles) while each removal moves the poles by no more than the arithmetic
//! floor, 64 eps of their magnitude: only where both pieces are one polynomial (rational) curve
//! there, in the same parameterization. A corner, two pieces at unequal speeds or arcs whose
//! weights disagree keep their knot. On any doubt the joined curve is returned unchanged, so the
//! switch never refuses.
use crate::NurbsCurve;

pub(crate) fn enabled() -> bool {
    crate::switch!("BREP_COALESCE_EXACT_REJOIN", false)
}

/// Stations, over [0, 1], at which the rejoined curve is checked against the joined one.
const STATIONS: usize = 32;
/// The arithmetic floor, in ulps of the pole magnitude, below which a removal counts as exact.
const ULPS: f64 = 64.0;

/// `joined` (over [0, 1], split at `split`) with as much of its split knot removed as leaves the
/// same curve; it stays within `tolerance` of `joined` at every station, or `joined` comes back.
pub(super) fn rejoined(joined: NurbsCurve, split: f64, tolerance: f64) -> NurbsCurve {
    if !enabled() {
        return joined;
    }
    let magnitude = joined
        .control_points
        .iter()
        .map(|pole| pole.x.abs().max(pole.y.abs()).max(pole.z.abs()).max(pole.w.abs()))
        .fold(0.0f64, f64::max);
    let floor = ULPS * f64::EPSILON * magnitude;
    let mut current = joined.clone();
    while let Some(index) = current.knots.iter().position(|knot| *knot == split) {
        match current.remove_knot(index, floor) {
            Some(removed) => current = removed,
            None => break,
        }
    }
    if current.control_points.len() == joined.control_points.len() {
        return joined;
    }
    for station in 0..=STATIONS {
        let t = station as f64 / STATIONS as f64;
        let (Ok(now), Ok(before)) = (current.evaluate(t), joined.evaluate(t)) else {
            return joined;
        };
        if !(now.sub(before).length() <= tolerance) {
            return joined;
        }
    }
    current
}

