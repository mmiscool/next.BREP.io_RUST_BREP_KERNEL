//! An edge may use just the tail of a longer curve. Moving the last
//! control of that curve can move BOTH ends of the edge almost equally.
//! Isolate the used span so its opposite endpoint stays where it was.
use super::{EdgeRecord, Vec3};
use crate::NurbsCurve;

pub(super) fn snapped(
    edge: &EdgeRecord,
    [lo, hi]: [f64; 2],
    survivor: u64,
    target: Vec3,
    band: f64,
) -> Option<NurbsCurve> {
    let (a, b) = (edge.t0, edge.t1);
    if edge.start_vertex_id == edge.end_vertex_id || !(a < b) {
        return None;
    }
    let (moving, fixed) = if edge.start_vertex_id == survivor && a == lo && b < hi {
        (a, b)
    } else if edge.end_vertex_id == survivor && b == hi && a > lo {
        (b, a)
    } else {
        return None;
    };
    let gap = edge.curve.evaluate(moving).ok()?.sub(target).length();
    if !(gap > 0.0 && gap < band) {
        return None;
    }
    let keep = edge.curve.evaluate(fixed).ok()?;
    let (start, end) = if moving == a {
        (target, keep)
    } else {
        (keep, target)
    };
    let curve =
        super::super::builder::snap_edge_curve_endpoints(edge.curve.clone(), a, b, start, end)
            .ok()?;
    // The builder can skip a split inside the knot tolerance. Never
    // change the edge interval or its coedges' parameter mapping here.
    if curve.domain().ok()? != [a, b] {
        return None;
    }
    for (t, p) in [(a, start), (b, end)] {
        let error = curve.evaluate(t).ok()?.sub(p).length();
        if !(error <= 32.0 * f64::EPSILON * p.length().max(1.0)) {
            return None;
        }
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("weld span: edge={} gap={gap:e}", edge.id);
    }
    Some(curve)
}

