//! Faces with no area: a face whose only loop is two edges on one curve.
//!
//! nist-ctc-02's stopped-end fillets (2026-12-03) left caps bounded by two
//! circles with the same ends and centres, radii 25 +- 6e-10. Such a face closes,
//! uses each edge twice with its neighbours and keeps the Euler count, so the
//! topological checks pass it; it bounds no region of its surface.
use crate::projection::project_point_to_curve;
use super::{BrepSolid, EdgeRecord};
use std::collections::HashMap;

/// A face of no area: its two edges, the second running along the first.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ZeroAreaFace {
    pub shell_index: usize,
    pub face_id: u64,
    /// The edge kept when the face is folded away.
    pub kept_edge: u64,
    /// The edge that runs along `kept_edge`.
    pub along_edge: u64,
    /// Whether `along_edge` runs the same way as `kept_edge`.
    pub same_direction: bool,
}

/// Whether `edge` runs along `other` within `weld` (both read over their own
/// trims), and if so whether it runs the same way.
pub fn edge_runs_along(edge: &EdgeRecord, other: &EdgeRecord, weld: f64) -> Option<bool> {
    let at = |e: &EdgeRecord, fraction: f64| e.curve.evaluate(e.t0 + (e.t1 - e.t0) * fraction).ok();
    let (low, high) = (other.t0.min(other.t1), other.t0.max(other.t1));
    for k in 0..=16 {
        let point = at(edge, k as f64 / 16.0)?;
        let foot = project_point_to_curve(&other.curve, point).ok()?;
        let on = other.curve.evaluate(foot.u.clamp(low, high)).ok()?;
        if on.sub(point).length() > weld {
            return None;
        }
    }
    let (quarter, same, reverse) = (at(edge, 0.25)?, at(other, 0.25)?, at(other, 0.75)?);
    Some(quarter.sub(same).length() <= quarter.sub(reverse).length())
}

/// Every face of `solid` whose only loop is two distinct, non-degenerate edges
/// with the same two vertices, one running along the other within `weld`.
pub fn zero_area_faces(solid: &BrepSolid, weld: f64) -> Vec<ZeroAreaFace> {
    // Built only when a face's single loop holds two edges: `validate` reads
    // every body, and most hold no such face.
    let mut edges: Option<HashMap<u64, &EdgeRecord>> = None;
    let mut found = Vec::new();
    for (shell_index, shell) in solid.shells.iter().enumerate() {
        for face in &shell.faces {
            let [lp] = face.loops.as_slice() else { continue };
            let [one, two] = lp.coedges.as_slice() else { continue };
            if one.edge_id == two.edge_id {
                continue;
            }
            let edges = edges.get_or_insert_with(|| solid.edges.iter().map(|edge| (edge.id, edge)).collect());
            let (Some(kept), Some(along)) = (edges.get(&one.edge_id), edges.get(&two.edge_id)) else { continue };
            if kept.degenerate || along.degenerate {
                continue;
            }
            let mut ends = [kept.start_vertex_id, kept.end_vertex_id, along.start_vertex_id, along.end_vertex_id];
            ends[..2].sort_unstable();
            ends[2..].sort_unstable();
            if ends[..2] != ends[2..] {
                continue;
            }
            if let Some(same_direction) = edge_runs_along(along, kept, weld) {
                found.push(ZeroAreaFace { shell_index, face_id: face.id, kept_edge: kept.id, along_edge: along.id, same_direction });
            }
        }
    }
    found
}
