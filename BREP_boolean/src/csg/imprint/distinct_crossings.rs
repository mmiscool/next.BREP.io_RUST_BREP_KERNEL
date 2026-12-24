//! Rule A.3: two different vertices of one input, or section crossings
//! of separate edges of that input, cannot identify one junction.
use super::{BrepSolid, FaceKey, ImprintPieceRecord, Vec3};

pub(crate) fn enabled() -> bool {
    crate::switch!("BREP_IMPRINT_DISTINCT_CROSSINGS", true)
}

fn owner(body: &BrepSolid, point: Vec3, round: f64) -> Option<u64> {
    let mut near = body
        .vertices
        .iter()
        .filter(|v| v.point.sub(point).length() <= round);
    let id = near.next()?.id;
    near.next().is_none().then_some(id)
}

// An interior crossing of a bounded straight edge. Exclude edge ends
// (they have vertex identity) and ambiguous feet.
fn rail(body: &BrepSolid, point: Vec3, round: f64) -> Option<(u64, Vec3)> {
    let mut found = None;
    for e in &body.edges {
        if e.degenerate || e.curve.degree != 1 || e.curve.control_points.len() != 2 {
            continue;
        }
        // Reject distant edges cheaply. Positive weights put even a
        // trimmed segment inside the two-control box.
        let cp = &e.curve.control_points;
        if !(cp[0].w > 0. && cp[1].w > 0.) {
            continue;
        }
        let x = cp[0].point().ok()?;
        let y = cp[1].point().ok()?;
        let between = |s: f64, lo: f64, hi: f64| s >= lo.min(hi) - round && s <= lo.max(hi) + round;
        if !between(point.x, x.x, y.x) || !between(point.y, x.y, y.y) || !between(point.z, x.z, y.z)
        {
            continue;
        }
        let a = e.curve.evaluate(e.t0).ok()?;
        let b = e.curve.evaluate(e.t1).ok()?;
        let d = b.sub(a);
        let t = point.sub(a).dot(d) / d.dot(d);
        if t > 0. && t < 1. && a.add(d.scale(t)).sub(point).length() <= round {
            if found.is_some() {
                return None;
            }
            found = Some((e.id, d.normalized().ok()?));
        }
    }
    found
}

fn proved(body: &BrepSolid, a: Vec3, b: Vec3, round: f64) -> bool {
    // Imprint proposals carry positions only. A unique source vertex
    // at each position gives two input ids even below roundoff.
    if a.sub(b).length() <= 2. * round {
        return matches!((owner(body, a, 0.), owner(body, b, 0.)), (Some(i), Some(j)) if i != j);
    }
    match (owner(body, a, round), owner(body, b, round)) {
        (Some(i), Some(j)) => i != j,
        (None, None) => {
            // Distinct parallel rulings: neither their shared endpoint
            // nor two estimates of the same edge crossing.
            let Some((i, u)) = rail(body, a, round) else {
                return false;
            };
            let Some((j, v)) = rail(body, b, round) else {
                return false;
            };
            i != j
                && u.cross(v).length() <= 64. * f64::EPSILON
                && a.sub(b).cross(u).length() > 2. * round
        }
        _ => false,
    }
}

pub(super) fn separate(inputs: [&BrepSolid; 2], a: Vec3, b: Vec3, stage: &str) -> bool {
    if !enabled() {
        return false;
    }
    let gap = a.sub(b).length();
    let round = 64. * f64::EPSILON * a.length().max(b.length()).max(gap);
    if !(gap.is_finite() && gap > 0.) {
        return false;
    }
    for (operand, body) in inputs.into_iter().enumerate() {
        if proved(body, a, b, round) {
            if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!("distinct crossings {stage} op={operand} gap={gap:e} a={a:?} b={b:?}");
            }
            return true;
        }
    }
    false
}

// Orient the two candidate spans alike before comparing their ends.
pub(super) fn distinct_spans(inputs: [&BrepSolid; 2], a: [Vec3; 2], mut b: [Vec3; 2]) -> bool {
    let distance = |i: usize| a[0].sub(b[i]).length().max(a[1].sub(b[1 - i]).length());
    if distance(1) < distance(0) {
        b.swap(0, 1);
    }
    (0..2).any(|i| separate(inputs, a[i], b[i], "piece"))
}

// The arrangement can lose a span inside one UV tolerance. Beyond
// that, add_chain's endpoint image search requires both a UV match
// and a physical match. A resolved radial leg beside a circular trim
// must not tighten the sampling of that entire circle on UV alone.
fn at_risk_in_chart(uv: f64, gap: f64, band: f64) -> bool {
    uv <= band || (uv <= 100. * band && gap <= crate::tolerance::WELD_FLOOR)
}

pub(crate) fn chart_band<'a>(
    face: FaceKey,
    pieces: impl Iterator<Item = &'a ImprintPieceRecord>,
    others: &[BrepSolid],
    mut band: f64,
) -> f64 {
    for piece in pieces {
        if piece.curve.degree != 1 || piece.start_vertex_id == piece.end_vertex_id {
            continue;
        }
        let Some(pc) = piece
            .pcurves
            .iter()
            .find(|p| p.face_id == face.face_id && p.operand == face.operand)
            .map(|p| &p.pcurve)
        else {
            continue;
        };
        let Ok([t0, t1]) = pc.domain() else { continue };
        let (Ok(x), Ok(y)) = (pc.evaluate(t0), pc.evaluate(t1)) else {
            continue;
        };
        let length = x.sub(y).length();
        if !(length > 0. && length <= 100. * band) {
            continue;
        }
        let (Ok(a), Ok(b)) = (
            piece.curve.evaluate(piece.t0),
            piece.curve.evaluate(piece.t1),
        ) else {
            continue;
        };
        if !at_risk_in_chart(length, a.sub(b).length(), band) {
            continue;
        }
        let round = 64. * f64::EPSILON * a.length().max(b.length());
        if others.iter().any(|s| proved(s, a, b, round)) {
            // Endpoint images may match within 100 chart tolerances.
            // Keep even that search within a quarter of the section.
            band = band.min(length * 0.25 / 100.);
            if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!(
                    "distinct crossings chart face={face:?} piece={} band={band:e}",
                    piece.id
                );
            }
        }
    }
    band
}

