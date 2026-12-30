//! `BREP_IMPRINT_FOOT_CUT` (default off): an exact section is cut at its vertices' own feet on it.
//!
//! `process_curve` cuts a section at the parameters its crossings gave and then moves each piece's
//! end control onto the junction's canonical vertex. Where two curves cross at a shallow angle the
//! crossing's parameter is good only to the solver's tolerance along them, 2e-8 where the
//! vertex itself is known to 1e-11 from an exact line that ends there. The piece's other
//! controls still belong to the cut, so moving its end bends it: a circle of radius 8 cut 1.9e-8
//! along from its vertex stood 4.9e-9 off its cylinder, and the crescent it bounds, 0.35 of volume,
//! came out 4.9e-7 big.
//!
//! Here the piece is cut again from the whole section at the feet of its two vertices, so its ends
//! are the vertices and nothing is moved. Only for an exact section, only where an end would move
//! by more than roundoff, and only where both vertices lie on the whole curve to roundoff; in every
//! other case nothing is returned and the piece is snapped as it was.
use crate::{NurbsCurve, Vec3};

fn switched_on() -> bool {
    crate::switch!("BREP_IMPRINT_FOOT_CUT", false)
}

/// A piece with the section's pcurves on its two faces, where the lane that built it has them.
pub(super) type Piece = (NurbsCurve, Option<[NurbsCurve; 2]>);

/// The whole section, kept for [`at_the_feet`], where it is exact and the switch is on.
pub(super) fn whole(exact: bool, curve: &NurbsCurve, pcurves: &Option<[NurbsCurve; 2]>) -> Option<Piece> {
    (exact && switched_on()).then(|| (curve.clone(), pcurves.clone()))
}

/// A few units of roundoff at a model of size `extent`.
fn roundoff(extent: f64) -> f64 {
    64.0 * f64::EPSILON * extent.max(1.0)
}

/// `piece` cut again from `whole` between the feet of its vertices `ends`, with its pcurves cut at
/// the same parameters where the piece came `with_pcurves`, and those parameters: the piece's range
/// from here on. `None` where both ends of `piece` already stand on their vertices to roundoff,
/// where a vertex does not lie on `whole` to roundoff, or where anything cannot be measured.
pub(super) fn at_the_feet(whole: Option<&Piece>, piece: &NurbsCurve, with_pcurves: bool, ends: [Vec3; 2], extent: f64) -> Option<(NurbsCurve, Option<[NurbsCurve; 2]>, [f64; 2])> {
    let (whole, pcurves) = whole?;
    let limit = roundoff(extent);
    let [t0, t1] = piece.domain().ok()?;
    let moved = [piece.evaluate(t0).ok()?.sub(ends[0]).length(), piece.evaluate(t1).ok()?.sub(ends[1]).length()];
    if moved[0] <= limit && moved[1] <= limit {
        return None;
    }
    let [low, high] = whole.domain().ok()?;
    let feet = [foot(whole, ends[0], t0, [low, high], limit)?, foot(whole, ends[1], t1, [low, high], limit)?];
    // Each foot is within `limit` of its vertex and the cut's end within `moved` of it, so a foot
    // is no farther from the cut it replaces than that end was moved. On a closed section the same
    // point is also reached a period away: the feet stay on the piece's side, and in their order.
    let reach = 0.25 * (t1 - t0);
    if (feet[0] - t0).abs() > reach || (feet[1] - t1).abs() > reach || !(feet[0] < feet[1]) {
        return None;
    }
    let cut = |curve: &NurbsCurve| -> Option<NurbsCurve> {
        let [low, high] = curve.domain().ok()?;
        let span = (high - low) * 1e-12;
        let rest = if feet[0] > low + span { curve.split(feet[0]).ok()?.1 } else { curve.clone() };
        if feet[1] < high - span { Some(rest.split(feet[1]).ok()?.0) } else { Some(rest) }
    };
    let again = cut(whole)?;
    let [a, b] = again.domain().ok()?;
    if again.evaluate(a).ok()?.sub(ends[0]).length() > limit || again.evaluate(b).ok()?.sub(ends[1]).length() > limit {
        return None;
    }
    // The pcurves share the section's knots, so the same parameters cut them alike; a piece that
    // came without them stays without, and one whose pcurves do not come out on the new range is
    // left to today's cut.
    let pcurves = match pcurves {
        Some([first, second]) if with_pcurves => {
            let both = [cut(first)?, cut(second)?];
            if both.iter().any(|pcurve| pcurve.domain().ok() != Some([a, b])) {
                return None;
            }
            Some(both)
        }
        _ => None,
    };
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("foot cut: ends moved {:.1e} and {:.1e} along, cut again at the vertices", moved[0], moved[1]);
    }
    Some((again, pcurves, [a, b]))
}

/// The parameter of the point of `curve` nearest `point`, by Newton from `seed`, where that point is
/// within `limit` of `point` and inside `domain`.
fn foot(curve: &NurbsCurve, point: Vec3, seed: f64, domain: [f64; 2], limit: f64) -> Option<f64> {
    let mut t = seed.clamp(domain[0], domain[1]);
    for _ in 0..8 {
        let d = curve.derivatives_small(t, 2).ok()?;
        let off = d[0].sub(point);
        let slope = d[1].dot(d[1]) + off.dot(d[2]);
        if !(slope > 0.0) {
            return None;
        }
        let step = off.dot(d[1]) / slope;
        t = (t - step).clamp(domain[0], domain[1]);
        if step.abs() <= f64::EPSILON * (domain[1] - domain[0]) {
            break;
        }
    }
    (curve.evaluate(t).ok()?.sub(point).length() <= limit).then_some(t)
}

