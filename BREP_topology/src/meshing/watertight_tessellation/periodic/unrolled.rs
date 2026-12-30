use super::*;

/// Default off. A wall closed in one direction whose rims are drawn past the seam
/// is unrolled along its rims: see [`unrolled_rim_wall`].
fn unrolled_rims() -> bool {
    crate::switch!("BREP_MESH_UNROLLED_RIMS", false)
}

/// Once round the period (+1 or -1) or not at all (0), summed over the closed
/// chain with every step taken the short way; `None` for anything else.
fn turns(chain: &[FaceVertex], axis: usize, period: f64) -> Option<i32> {
    let n = chain.len();
    let net: f64 = (0..n)
        .map(|index| {
            let step = chain[(index + 1) % n].uv[axis] - chain[index].uv[axis];
            step - (step / period).round() * period
        })
        .sum::<f64>()
        / period;
    let whole = net.round();
    ((net - whole).abs() <= 1e-6 && whole.abs() <= 1.0).then_some(whole as i32)
}

/// The outline and the windows of a wall closed in one direction, bounded by two
/// opposite rims with no seam edge, where a rim's trim runs past the domain.
///
/// A trim drawn from 0.55 to 1.26 puts the jump in the rim's numbers at 0.26, not
/// at the seam. The builders that cut a rim at its largest jump then add the seam's
/// corner with the 3D point of 0.26: part of the wall is covered twice and large
/// triangles leave the surface (ABC 00001022 #243: 79,790 mm2 for 53,523; ABC
/// 00013468 #1378: 188.9 for 106.1). Here each rim is unrolled by continuity and
/// the wall is cut between two of their own samples, clear of the rims and of every
/// window ([`unaligned_rim_outline`]).
///
/// `None`, and the wall keeps its path as if this were not here, for anything else:
/// rims whose cross ranges meet, a direction that does not agree with the face's sense,
/// a loop that goes round more than once, no cut clear of the windows, an evaluation
/// that fails, or an outline the constrained triangulation does not take. It is tried
/// here on each outline, so the outline never reaches the bridge and ear clip.
pub(in crate::watertight_tessellation) fn unrolled_rim_wall(
    face: &FaceRecord,
    chains: &[Vec<FaceVertex>],
    domains: [f64; 4],
    closed_u: bool,
    closed_v: bool,
    chord_tolerance: f64,
    purpose: MeshPurpose,
    scale: impl Fn() -> Result<[f64; 2], String>,
) -> Option<(Vec<FaceVertex>, Vec<Vec<FaceVertex>>)> {
    if closed_u == closed_v || chains.len() < 2 || !unrolled_rims() || brep_geometry::env_read::var("BREP_NO_CDT").is_ok() {
        return None;
    }
    let [u0, u1, v0, v1] = domains;
    let (axis, p0, p1) = if closed_u { (0, u0, u1) } else { (1, v0, v1) };
    let period = p1 - p0;
    if !(period > 0.0) {
        return None;
    }
    let mut rims: Vec<(&[FaceVertex], i32)> = Vec::with_capacity(2);
    let mut windows: Vec<Vec<FaceVertex>> = Vec::new();
    for chain in chains {
        if chain.len() < 3 {
            return None;
        }
        match turns(chain, axis, period) {
            Some(0) => windows.push(unrolled(chain, axis, period)),
            Some(turn) => rims.push((chain, turn)),
            None => return None,
        }
    }
    let past = |chain: &[FaceVertex]| {
        chain.iter().any(|vertex| vertex.uv[axis] < p0 - 1e-6 * period || vertex.uv[axis] > p1 + 1e-6 * period)
    };
    if rims.len() != 2 || !rims.iter().any(|(rim, _)| past(rim)) || rims[0].1 == rims[1].1 {
        return None;
    }
    let cross = |chain: &[FaceVertex]| {
        chain.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), vertex| {
            (lo.min(vertex.uv[1 - axis]), hi.max(vertex.uv[1 - axis]))
        })
    };
    if cross(rims[0].0).0 > cross(rims[1].0).0 {
        rims.swap(0, 1);
    }
    if cross(rims[0].0).1 >= cross(rims[1].0).0 {
        return None;
    }
    // The wall lies to the left of its boundary: between the rims the lower one runs
    // along +u, or against +v, on a face that keeps its surface's sense.
    if (rims[0].1 > 0) != (face.same_sense == closed_u) {
        return None;
    }
    // The cut is tried at the seam first, then half way between neighbouring windows,
    // the widest gap first.
    let mut spans: Vec<(f64, f64)> = windows
        .iter()
        .map(|window| {
            let (lo, hi) = window.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), vertex| {
                (lo.min(vertex.uv[axis]), hi.max(vertex.uv[axis]))
            });
            let base = p0 + (lo - p0).rem_euclid(period);
            (base, base + hi - lo)
        })
        .collect();
    spans.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut gaps: Vec<(f64, f64)> = Vec::with_capacity(spans.len());
    // A window that reaches past the period still covers its start.
    let mut reach = spans.iter().fold(f64::NEG_INFINITY, |reach, span| reach.max(span.1 - period));
    for (index, span) in spans.iter().enumerate() {
        if index > 0 || reach > f64::NEG_INFINITY {
            gaps.push((span.0 - reach, 0.5 * (span.0 + reach)));
        }
        reach = reach.max(span.1);
    }
    gaps.retain(|gap| gap.0 > 0.0);
    gaps.sort_by(|a, b| b.0.total_cmp(&a.0));
    let scale = scale().ok()?;
    let trace = brep_geometry::env_read::var("BREP_DEBUG_TESS_DISPATCH").is_ok();
    std::iter::once(p0).chain(gaps.iter().map(|gap| gap.1)).enumerate().find_map(|(trial, cut)| {
        if trace {
            eprintln!("[DISPATCH] face {}: unrolled_rim_wall trial {trial} at {cut}", face.id);
        }
        // An evaluation that fails is a cut that does not serve.
        let (outer, holes) = unaligned_rim_outline(
            face, [rims[0].0, rims[1].0], &windows, closed_u, cut, period, chord_tolerance, true,
        )
        .ok()??;
        (polygon_is_simple(&outer) && surface_cdt(&outer, &holes, scale, purpose).is_some()).then_some((outer, holes))
    })
}

/// A chain with every step taken the short way round.
fn unrolled(chain: &[FaceVertex], axis: usize, period: f64) -> Vec<FaceVertex> {
    let mut chain = chain.to_vec();
    for index in 1..chain.len() {
        let step = chain[index].uv[axis] - chain[index - 1].uv[axis];
        chain[index].uv[axis] -= (step / period).round() * period;
    }
    chain
}
