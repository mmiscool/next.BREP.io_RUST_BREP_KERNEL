//! Local bands for assembly repairs. A vertex-match threshold is a validation
//! contract, never a search radius for merging distinct vertices.
use super::{builder::snap_edge_curve_endpoints, *};

/// Match validate_detailed_scoped_read, including long supporting curves
/// trimmed down to short edges. BrepSolid::vertex_match_band alone reads
/// just the vertex box. The validator also includes positive-weight poles.
fn validation_band(solid: &BrepSolid) -> f64 {
    let poles = solid
        .edges
        .iter()
        .flat_map(|edge| edge.curve.control_points.iter())
        .filter(|p| p.w > 0.0 && p.w.is_finite())
        .map(|p| Vec3::new(p.x / p.w, p.y / p.w, p.z / p.w));
    let bounds = crate::Aabb::from_points(solid.vertices.iter().map(|v| v.point).chain(poles));
    let diagonal = bounds.maximum.sub(bounds.minimum).length();
    solid.vertex_match_band().max(2e-5 * diagonal)
}

/// The caller has only CurveVertexGap errors. Reproduce the validator's
/// endpoint comparison (issues contain no edge id), then try a correction on
/// a copy. A failed snap or failed validation leaves the original intact.
pub(super) fn close_gaps(solid: &BrepSolid, tolerance: f64, flags: usize) -> Option<BrepSolid> {
    let threshold = validation_band(solid);
    let limit = (10.0 * commit_weld(tolerance))
        .max(2.0 * threshold)
        .min(4.0 * threshold);
    let vertices = solid
        .vertices
        .iter()
        .map(|v| (v.id, v.point))
        .collect::<HashMap<_, _>>();
    let mut trial = solid.clone();
    let mut count = 0;
    for edge in &mut trial.edges {
        if edge.degenerate {
            continue;
        }
        let start = *vertices.get(&edge.start_vertex_id)?;
        let end = *vertices.get(&edge.end_vertex_id)?;
        let a = edge.curve.evaluate(edge.t0).ok()?;
        let b = edge.curve.evaluate(edge.t1).ok()?;
        let gap_a = a.sub(start).length();
        let gap_b = b.sub(end).length();
        if !gap_a.is_finite() || !gap_b.is_finite() || gap_a.max(gap_b) > limit {
            return None;
        }
        if gap_a <= threshold && gap_b <= threshold {
            continue;
        }
        let curve = snap_edge_curve_endpoints(
            edge.curve.clone(),
            edge.t0,
            edge.t1,
            if gap_a > threshold { start } else { a },
            if gap_b > threshold { end } else { b },
        )
        .ok()?;
        // A near-knot trim can be skipped by the splitter. Do not silently
        // extend a coedge or change the trim interval in that case.
        if curve.domain().ok()? != [edge.t0, edge.t1] {
            return None;
        }
        edge.curve = curve;
        count += usize::from(gap_a > threshold) + usize::from(gap_b > threshold);
    }
    if count == 0 || count != flags || !trial.validate().is_empty() {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("validator gap repair: endpoints={count} band={limit:e}");
    }
    Some(trial)
}

pub(super) fn local() -> bool {
    crate::switch!("BREP_TANGENCY_BAND_EXTENT", true)
}

/// Half the diagonal, independent of placement. The tolerance floors at the
/// callers still apply when every vertex coincides.
pub(super) fn extent(vertices: &[VertexRecord]) -> f64 {
    let Some(first) = vertices.first() else {
        return 0.0;
    };
    let (mut lo, mut hi) = (first.point, first.point);
    for vertex in &vertices[1..] {
        let p = vertex.point;
        lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
    }
    0.5 * hi.sub(lo).length()
}

/// Use a lower bound for each incident length. Two half-chords also work
/// for a full circular rim, whose endpoint chord would be zero. Reject
/// unevaluable segments instead of assuming that they are long.
pub(super) fn capped_band(edges: &[EdgeRecord], a: u64, b: u64, band: f64) -> f64 {
    let mut cap = band;
    for edge in edges {
        if edge.degenerate
            || ![a, b].contains(&edge.start_vertex_id) && ![a, b].contains(&edge.end_vertex_id)
        {
            continue;
        }
        let (Ok(start), Ok(mid), Ok(end)) = (
            edge.curve.evaluate(edge.t0),
            edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * 0.5),
            edge.curve.evaluate(edge.t1),
        ) else {
            return 0.0;
        };
        let length = start.sub(mid).length() + mid.sub(end).length();
        if !length.is_finite() {
            return 0.0;
        }
        cap = cap.min(0.25 * length);
    }
    cap
}

/// A successful weld removes one vertex and only redirects existing edges.
/// Thus each weld adds one to the Euler numerator. Recheck after every pair:
/// consuming the entire list could overshoot a valid integral genus.
fn pass(
    vertices: &mut Vec<VertexRecord>,
    edges: &mut [EdgeRecord],
    tolerance: f64,
    mut numerator: i64,
    local: bool,
    rejected: &mut bool,
) -> (i64, usize) {
    let initial = vertices.len();
    let mut retry = true;
    while numerator < 0 || numerator % 2 != 0 {
        if super::refusal_welds::weld_tangency_duplicate_vertices(
            vertices, edges, tolerance, local, &mut retry, rejected,
        ) == 0
        {
            break;
        }
        numerator += 1;
    }
    (numerator, initial - vertices.len())
}

/// Compare the very same directed corners in the two trials. The weld
/// cannot change coedge order, even when a vertex disappears.
fn open_corners(shells: &[ShellRecord], edges: &[EdgeRecord]) -> HashSet<usize> {
    let ends: HashMap<_, _> = edges
        .iter()
        .map(|e| (e.id, (e.start_vertex_id, e.end_vertex_id)))
        .collect();
    let mut gaps = HashSet::default();
    let mut index = 0;
    for lp in shells.iter().flat_map(|s| &s.faces).flat_map(|f| &f.loops) {
        let ring = &lp.coedges;
        for (a, b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
            let end = ends
                .get(&a.edge_id)
                .map(|&(s, e)| if a.forward { e } else { s });
            let start = ends
                .get(&b.edge_id)
                .map(|&(s, e)| if b.forward { s } else { e });
            if end.is_none() || end != start {
                gaps.insert(index);
            }
            index += 1;
        }
    }
    gaps
}

/// Restrict the speculative pass to a broken Euler count. Keep the
/// pre-weld curves as well as the vertex ids for an independent replay.
pub(super) fn repair_deficit(
    vertices: &mut Vec<VertexRecord>,
    edges: &mut Vec<EdgeRecord>,
    shells: &[ShellRecord],
    tolerance: f64,
    numerator: i64,
) -> (i64, usize) {
    if !local() {
        return pass(vertices, edges, tolerance, numerator, false, &mut false);
    }
    let mut trial_vertices = vertices.clone();
    let mut trial_edges = edges.clone();
    let mut rejected = false;
    let trial = pass(
        &mut trial_vertices,
        &mut trial_edges,
        tolerance,
        numerator,
        true,
        &mut rejected,
    );
    if rejected {
        let gaps = open_corners(shells, &trial_edges);
        if trial.0 != 0 || !gaps.is_empty() {
            let legacy = pass(vertices, edges, tolerance, numerator, false, &mut false);
            let remaining = open_corners(shells, edges);
            // Positive even numerators can represent real handles. Preserve
            // a closed integral result if the baseline cannot produce one.
            let closed_handle = trial.0 > 0 && trial.0 % 2 == 0 && gaps.is_empty();
            let legacy_closed = legacy.0 >= 0 && legacy.0 % 2 == 0 && remaining.is_empty();
            let take = if trial.0 != 0 {
                !closed_handle || legacy_closed
            } else {
                !gaps.is_subset(&remaining)
            };
            if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!(
                    "tangency legacy replay: numerator={} gaps={} legacy={} remaining={} take={take}",
                    trial.0,
                    gaps.len(),
                    legacy.0,
                    remaining.len()
                );
            }
            if take {
                return legacy;
            }
        }
    }
    *vertices = trial_vertices;
    *edges = trial_edges;
    trial
}

pub(super) fn at_boundary(t: f64, endpoint: f64, d0: f64, d1: f64, local: bool) -> bool {
    if local {
        (t - endpoint).abs() <= 4.0 * f64::EPSILON * d0.abs().max(d1.abs()).max(1.0)
    } else {
        (t - endpoint).abs() < 1e-12
    }
}

