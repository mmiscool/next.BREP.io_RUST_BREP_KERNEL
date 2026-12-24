//! At a fold the inverse of the offset map can have several branches.
//! Independent projections can hop between them, leaving a row of islands
//! instead of the one section shared by the two offset walls.
use super::*;
use crate::{NurbsCurve, NurbsSurface};

/// Require actual backtracking at knot stations on the input, and certify
/// the replacement from its controls. Positive weights preserve monotonicity
/// of an ordered coordinate. One strictly advancing coordinate suffices to
/// rule out loops, even on a section turning in the other coordinate.
fn ordered(surface: &NurbsSurface, trim: &NurbsCurve, controls: bool) -> Option<bool> {
    let [u0, u1] = surface.domain_u().ok()?;
    let [v0, v1] = surface.domain_v().ok()?;
    let [lo, hi] = trim.domain().ok()?;
    let first = trim.evaluate(lo).ok()?;
    let last = trim.evaluate(hi).ok()?;
    let mut u = first.x != last.x;
    let mut v = first.y != last.y;
    let mut prev = first;
    let advances = |p: f64, q: f64, end: f64| (p < q && q <= end) || (p > q && q >= end);
    for i in 1..trim.control_points.len() {
        let p = if controls {
            let w = trim.control_points[i];
            if !(w.w.is_finite() && w.w > 0.) {
                return None;
            }
            w.point().ok()?
        } else {
            let t = trim.knots[i + trim.degree];
            if t == trim.knots[i + trim.degree - 1] {
                continue;
            }
            trim.evaluate(t).ok()?
        };
        if !(u0..=u1).contains(&p.x) || !(v0..=v1).contains(&p.y) {
            return Some(false);
        }
        u &= advances(prev.x, p.x, last.x);
        v &= advances(prev.y, p.y, last.y);
        prev = p;
    }
    Some(u || v)
}

fn tracks(surface: &NurbsSurface, curve: &NurbsCurve, trim: &NurbsCurve, bar: f64) -> Option<bool> {
    let [a, b] = curve.domain().ok()?;
    let [lo, hi] = trim.domain().ok()?;
    if !(a < b && lo < hi) {
        return None;
    }
    // Include the short end spans of both curves. A uniform parameter grid
    // can skip exactly the turn where the projection took the wrong branch.
    for (c, left, right) in [(trim, lo, hi), (curve, a, b)] {
        for w in c.knots.windows(2) {
            if w[0] >= w[1] || w[0] < left || w[1] > right {
                continue;
            }
            for i in 0..=8 {
                let x = w[0] + (w[1] - w[0]) * (i as f64 / 8.);
                let t = (x - left) / (right - left);
                let uv = trim.evaluate(lo + t * (hi - lo)).ok()?;
                let gap = surface
                    .evaluate(uv.x, uv.y)
                    .ok()?
                    .sub(curve.evaluate(a + t * (b - a)).ok()?)
                    .length();
                if !gap.is_finite() {
                    return None;
                }
                if gap > bar {
                    return Some(false);
                }
            }
        }
    }
    Some(true)
}

/// March from one endpoint, seeding each projection with its predecessor.
/// Cosine spacing resolves the end where the inverse gets steep.
fn walk(
    s: &NurbsSurface,
    c: &NurbsCurve,
    old: &NurbsCurve,
    reverse: bool,
    bar: f64,
) -> Option<NurbsCurve> {
    const N: usize = 256;
    let [a, b] = c.domain().ok()?;
    let mut uv = old
        .evaluate(old.domain().ok()?[usize::from(reverse)])
        .ok()?;
    let mut params = Vec::with_capacity(N + 1);
    let mut points = Vec::with_capacity(N + 1);
    for j in 0..=N {
        let i = if reverse { N - j } else { j };
        let t = 0.5 * (1.0 - (std::f64::consts::PI * i as f64 / N as f64).cos());
        let q = c.evaluate(a + (b - a) * t).ok()?;
        let foot = crate::project_point_to_surface_seeded(s, q, uv.x, uv.y).ok()?;
        if !(foot.distance <= bar) {
            return None;
        }
        uv = Vec3::new(foot.u, foot.v, 0.0);
        params.push(t);
        points.push(uv);
    }
    if reverse {
        params.reverse();
        points.reverse();
    }
    let mut fit = crate::interpolate_curve(&points, 3, &params).ok()?;
    // Preserve both junctions in parameter space. A second, equally close
    // foot can lie just inside the carved outline and miss the cut entirely.
    let [start, end] = old.domain().ok()?;
    *fit.control_points.first_mut()? = crate::Vec4::from_point(old.evaluate(start).ok()?, 1.);
    *fit.control_points.last_mut()? = crate::Vec4::from_point(old.evaluate(end).ok()?, 1.);
    (ordered(s, &fit, true)? && tracks(s, c, &fit, bar)?).then_some(fit)
}

pub(super) fn restore(
    imprint: &mut ImprintResultRecord,
    carriers: &[Carrier],
    carved: &HashMap<u64, FaceRecord>,
    bar: f64,
) {
    for piece in &mut imprint.pieces {
        if piece.shared_edge.is_some()
            || piece.certified_ruling_side.is_some()
            || piece.pcurves.len() != 2
            || piece.curve.domain().ok() != Some([piece.t0, piece.t1])
        {
            continue;
        }
        let support = |p: &FacePcurve| {
            let c = carriers.get(p.operand as usize)?;
            let face = c.solid.shells.first()?.faces.first()?;
            (c.kind == OffsetFaceRole::Offset && face.id == p.face_id).then_some((c, &face.surface))
        };
        for i in 0..2 {
            let p = &piece.pcurves[i];
            let other = &piece.pcurves[1 - i];
            let (Some((carrier, s)), Some((_, mate))) = (support(p), support(other)) else {
                continue;
            };
            if !carved.contains_key(&carrier.source_face_id)
                || p.pcurve.domain().ok() != Some([0., 1.])
                || ordered(s, &p.pcurve, false) != Some(false)
                || tracks(s, &piece.curve, &p.pcurve, bar) != Some(false)
                || tracks(mate, &piece.curve, &other.pcurve, bar) != Some(true)
            {
                continue;
            }
            if let Some(fit) = [false, true]
                .into_iter()
                .find_map(|reverse| walk(s, &piece.curve, &p.pcurve, reverse, bar))
            {
                if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                    eprintln!("folded trim: restored piece {} on {}", piece.id, p.operand);
                }
                piece.pcurves[i].pcurve = fit;
                break;
            }
        }
    }
}
