//! `BREP_COALESCE_DISSOLVED_JOINT` (default off): where coalescing dissolves the vertex between
//! two straight pieces whose ends there differ by a gap within the working resolution, the joined
//! line's middle pole is the pieces' length-weighted mean end, not the first piece's end.
//!
//! `concatenate_exact_curve_pieces` keeps the first piece's end as the joint and drops the
//! second piece's start. The two ends are one point by rule A.1, but imposing the end of a short
//! piece on a long one tilts the long line: the area beside it changes by about the gap times the
//! long length over two. On a grown, rounded body at scale 1000, an 8.7e-8 gap at a 1,000 / 9,000 mm
//! join moved planar faces 2 to 5 by up to 4e-4 of vector area, and the shell's closure grew from
//! 1.2e-4 to 8.0e-4. Moving the first piece's end by (J - a) sweeps (J - a) x L1 / 2 and moving the
//! second piece's start by (J - b) sweeps (J - b) x L2 / 2 with the opposite sign. They cancel when
//! J = (L1 a + L2 b) / (L1 + L2), which is split a + (1 - split) b at the join's length fraction.
//! The weighted joint therefore keeps every face's area to first order, and it moves each piece by
//! at most the gap.
//!
//! The same weighting is applied to the face and mate pcurves, each with its own length fraction,
//! and each new pcurve joint must lift to within r of the new 3-D joint. All three change together
//! or none does, so the edge and both trims keep one joint. On any doubt the joins come back
//! unchanged, so the switch never refuses.
use crate::{NurbsCurve, NurbsSurface, Vec3, Vec4};

/// The one reader of the switch, for code whose rule depends on the balanced joint (WSF).
pub(crate) fn enabled() -> bool {
    crate::switch!("BREP_COALESCE_DISSOLVED_JOINT", true)
}

/// One join: the joined curve and the two pieces it was joined from, in order.
pub(super) struct Join<'a> {
    pub joined: &'a NurbsCurve,
    pub pieces: [&'a NurbsCurve; 2],
    /// The first piece's share of the joined parameter, where the joined curve's split knot is.
    pub split: f64,
}

/// The joined edge and its face and mate pcurves with their middle pole at the weighted joint,
/// or `None` to keep all three as they are. `r` is the working resolution in model units.
pub(super) fn balanced(
    edge: Join<'_>,
    face: (Join<'_>, &NurbsSurface),
    mate: (Join<'_>, &NurbsSurface),
    r: f64,
) -> Option<[NurbsCurve; 3]> {
    if !(r.is_finite() && r > 0.0) {
        return None;
    }
    let (a, b) = ends(&edge)?;
    let gap = a.sub(b).length();
    if !(gap > 0.0 && gap <= r) {
        return None;
    }
    let joint = mean(a, b, edge.split);
    let mut out = [joined_at(&edge, joint)?, face.0.joined.clone(), mate.0.joined.clone()];
    for (slot, (join, surface)) in [(1, face), (2, mate)] {
        let (a, b) = ends(&join)?;
        let at = mean(a, b, join.split);
        let lifted = surface.evaluate(at.x, at.y).ok()?;
        if !(lifted.sub(joint).length() <= r) {
            return None;
        }
        out[slot] = joined_at(&join, at)?;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("coalesce dissolved joint balanced gap={gap:e} r={r:e} split={}", edge.split);
    }
    Some(out)
}

/// The first piece's end and the second piece's start, when both pieces are two-pole lines with
/// one weight and the joined curve is the three-pole line with its knot at `split`.
fn ends(join: &Join<'_>) -> Option<(Vec3, Vec3)> {
    let [first, second] = join.pieces;
    let joined = join.joined;
    let line = |curve: &NurbsCurve, poles: usize| curve.degree == 1 && curve.control_points.len() == poles;
    if !(line(first, 2) && line(second, 2) && line(joined, 3) && joined.knots.get(2) == Some(&join.split)) {
        return None;
    }
    let weight = joined.control_points[0].w;
    let one_weight = |curve: &NurbsCurve| curve.control_points.iter().all(|pole| pole.w == weight);
    if !(weight > 0.0 && one_weight(joined) && one_weight(first) && one_weight(second)) {
        return None;
    }
    Some((first.control_points[1].point().ok()?, second.control_points[0].point().ok()?))
}

fn mean(a: Vec3, b: Vec3, split: f64) -> Vec3 {
    a.scale(split).add(b.scale(1.0 - split))
}

fn joined_at(join: &Join<'_>, joint: Vec3) -> Option<NurbsCurve> {
    let mut poles = join.joined.control_points.clone();
    poles[1] = Vec4::from_point(joint, poles[1].w);
    NurbsCurve::new(1, join.joined.knots.clone(), poles).ok()
}

