//! A chordal rail may change curvature where the edge crosses a knot
//! and again where the contact crosses one. Refine the measured intervals
//! locally when uniform subdivision fails, keeping vertex stations exact.
use super::*;

pub(super) fn refine(
    marcher: &Marcher,
    ts: &[f64],
    stations: &[Station],
    vertices: [usize; 2],
    bar: f64,
) -> Option<(Vec<Station>, [usize; 2])> {
    if marcher.distances.iter().any(Option::is_none) || !marcher.mates.iter().any(|m| {
        let s = &m.face.surface;
        [(s.degree_u, &s.knots_u), (s.degree_v, &s.knots_v)].iter().any(|(degree, knots)| {
            *degree == 3 && knots.len() > 2 * (degree + 1)
        })
    }) {
        return None;
    }
    let ends = vertices.map(|i| ts[i]);
    let mut params = ts.to_vec();
    let mut sections = stations.to_vec();
    let span = ts.last()? - ts[0];
    for _ in 0..12 {
        let n = params.len();
        let fractions: Vec<f64> = params.iter().map(|t| (t - ts[0]) / span).collect();
        let rail = |point: fn(&Station) -> Vec3| {
            let poles: Vec<_> = sections.iter().map(|s| crate::Vec4::from_point(point(s), 1.0)).collect();
            crate::fit::interpolate_homogeneous(&poles, 3, &fractions).ok()
        };
        let a = rail(|s| s.p1)?;
        let b = rail(|s| s.p2)?;
        let mut insert = vec![false; n - 1];
        let mut mids = Vec::with_capacity(n - 1);
        let mut worst = 0.0f64;
        for i in 0..n - 1 {
            let t = (params[i] + params[i + 1]) * 0.5;
            let left = sections[i];
            let mid = marcher.station(t, Some([left.uv1, left.uv2])).ok()?;
            let u = (t - ts[0]) / span;
            let miss = distance_to_rail(&a, mid.p1, u, [0.0, 1.0]).ok()?
                .max(distance_to_rail(&b, mid.p2, u, [0.0, 1.0]).ok()?);
            if !miss.is_finite() {
                return None;
            }
            worst = worst.max(miss);
            if miss > bar * 0.5 {
                insert[i.saturating_sub(1)..(i + 2).min(n - 1)].fill(true);
            }
            mids.push((t, mid));
        }
        if crate::debug_flag!("BREP_DEBUG_CHAMFER_KNOTS") {
            eprintln!("chamfer knots: {n} stations, miss {worst:e}, goal {bar:e}");
        }
        if worst <= bar {
            let index = |t: f64| params.binary_search_by(|p| p.total_cmp(&t)).ok();
            return Some((sections, [index(ends[0])?, index(ends[1])?]));
        }
        let size = n + insert.iter().filter(|flag| **flag).count();
        if size > 2 * stations.len() {
            return None;
        }
        let mut finer = Vec::with_capacity(size);
        let mut rows = Vec::with_capacity(size);
        for (i, (t, mid)) in mids.into_iter().enumerate() {
            finer.push(params[i]);
            rows.push(sections[i]);
            if insert[i] {
                finer.push(t);
                rows.push(mid);
            }
        }
        finer.push(*params.last()?);
        rows.push(*sections.last()?);
        params = finer;
        sections = rows;
    }
    None
}
