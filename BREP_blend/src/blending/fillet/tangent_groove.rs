//! In a section normal to a tangent groove, the centre of a ball
//! inside the material is one radius from the side and outside the
//! groove cylinder. The coincident tangents give no bisector.
use super::*;

/// Prove the two contacts on the original pieces, with no rollover.
/// In coordinates along the wall and towards the cylinder axis,
/// the offset equations give d² = (R + r)² - (R - r)² = 4 R r.
pub(super) fn centre(a: &Element, b: &Element, r: f64) -> Option<[f64; 2]> {
    let (line, arc) = match (a.circle, b.circle) {
        (None, Some(_)) => (a, b),
        (Some(_), None) => (b, a),
        _ => return None,
    };
    let (origin, radius, mid) = arc.circle?;
    if !(arc.bulge < 0.0 && r > 0.0 && r < radius) {
        return None;
    }
    let toward = sub2(origin, arc.a);
    let run = sub2(line.b, line.a);
    // Both elements must leave the lip in the same direction.
    // The far endpoint alone is ambiguous for a major arc.
    let sense = cross2(sub2(mid, arc.a), sub2(arc.b, arc.a));
    if !(sense * cross2(sub2(arc.a, origin), run) > 0.0) {
        return None;
    }
    let depth = 2.0 * (r * radius).sqrt();
    let band = 1e-9 * radius;
    if !(len2(add2(toward, line.normal, radius)) <= band && len2(sub2(line.a, arc.a)) <= band
        && dot2(run, line.normal).abs() <= 1e-9 * len2(run) && depth + band < len2(run)) {
        return None;
    }
    let wall = add2(line.a, run, depth / len2(run));
    let c = add2(wall, line.normal, -r);
    let groove = arc.foot(c, r, -1.0, 0.0)?;
    if (len2(sub2(c, groove)) - r).abs() > band || len2(sub2(groove, arc.b)) <= band {
        return None;
    }
    Some(c)
}

pub(in crate::fillet) fn retry(solid: &BrepSolid, point: Vec3, radius: f64, name: Option<&str>) -> Option<BrepSolid> {
    let edge = crate::fillet::edges::resolve_edge_by_point(solid, point).ok()?;
    let body = build_section(solid, edge, radius, name, Mode::Groove)?;
    if !body.validate().is_empty() {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_TANGENT_GROOVE") {
        eprintln!("tangent groove: round on wall and cylinder");
    }
    Some(body)
}
