//! Faces with no area: a face whose only loop is two edges on one curve.
//!
//! nist-ctc-02's stopped-end fillets (2026-12-03) left caps bounded by two
//! circles with the same ends and centres, radii 25 +- 6e-10. Such a face closes,
//! uses each edge twice with its neighbours and keeps the Euler count, so the
//! topological checks pass it; it bounds no region of its surface.
use crate::projection::project_point_to_curve;
use super::{BrepSolid, EdgeRecord, FaceRecord};
use std::collections::HashMap;

#[path = "zero_area_span.rs"]
mod span;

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

/// `BREP_ZERO_AREA_SEAM_ENDS` (default off): a point is also read against the two ends of the other
/// edge's trim. A closed curve reaches its seam at both ends of its domain, so the foot of a point
/// there may be the far one, and clamping that to the trim gives the wrong end of the edge: two
/// edges 7e-7 apart that both end at the seam read as 1.49 apart, and the face between them was
/// neither folded nor reported until a STEP file had cut the curve to its trim. It reads more faces as
/// empty, so with it each one is proven so ([`span`]), whatever `BREP_ZERO_AREA_WHOLE_SPAN` says.
fn seam_ends() -> bool {
    crate::switch!("BREP_ZERO_AREA_SEAM_ENDS", false)
}

fn meets_an_end(edge: &EdgeRecord, point: crate::Vec3, weld: f64) -> bool {
    [edge.t0, edge.t1].iter().any(|t| edge.curve.evaluate(*t).is_ok_and(|end| end.sub(point).length() <= weld))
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
        if on.sub(point).length() > weld && !(seam_ends() && meets_an_end(other, point, weld)) {
            return None;
        }
    }
    let (quarter, same, reverse) = (at(edge, 0.25)?, at(other, 0.25)?, at(other, 0.75)?);
    Some(quarter.sub(same).length() <= quarter.sub(reverse).length())
}

/// [`edge_runs_along`] for the two edges of `face`; with [`span`] only where the whole of both edges
/// and the area of the face say so.
fn bounds_nothing(face: &FaceRecord, along: &EdgeRecord, kept: &EdgeRecord, weld: f64) -> Option<bool> {
    let same_direction = edge_runs_along(along, kept, weld)?;
    if !(span::enabled() || seam_ends()) {
        return Some(same_direction);
    }
    let together = span::together(along, kept, same_direction, weld);
    let share = || span::area_share(face, kept, weld);
    let empty = together && share().is_ok_and(|share| {
        let by_edges = share > 1.0 && share.is_finite() && span::enabled() && span::out_and_back(face, along, kept, same_direction, weld);
        if by_edges && crate::debug_flag!("BREP_DEBUG_ZERO_AREA_FACE") {
            eprintln!("zero-area: face {} is empty by its edges {} and {}; its trims' area over a weld's strip: {share:?}", face.id, kept.id, along.id);
        }
        share <= 1.0 || by_edges
    });
    if !empty && crate::debug_flag!("BREP_DEBUG_ZERO_AREA_FACE") {
        eprintln!("zero-area: face {} stays, edges {} and {} meet at every station; proven all along: {together}, area over a weld's strip: {:?}, ends apart: {:?}",
            face.id, kept.id, along.id, share(), span::ends_apart(along, kept, same_direction));
    }
    empty.then_some(same_direction)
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
            if let Some(same_direction) = bounds_nothing(face, along, kept, weld) {
                found.push(ZeroAreaFace { shell_index, face_id: face.id, kept_edge: kept.id, along_edge: along.id, same_direction });
            }
        }
    }
    found
}

/// [`zero_area_faces`] read through a pole: also every face whose only loop is
/// two such edges and one or more DEGENERATE coedges (a ball's pole, a point
/// edge), each degenerate edge used by that face alone. The degenerate coedges
/// span nothing, so the face bounds no more region than the two edges do; a
/// STEP file, which carries no point edge, reads the face back as two edges and
/// no area.
///
/// Cause: a ball whose seam meridian runs a micrometre beside a cutting plane
/// through its pole. The union with the box leaves the strip of the ball
/// between the seam and the cut circle as a face of its own, bounded by the
/// pole's point edge, the seam and the cut arc, about 2e-6 wide. Faces already
/// returned by [`zero_area_faces`] are not repeated.
pub fn zero_area_faces_through_poles(solid: &BrepSolid, weld: f64) -> Vec<ZeroAreaFace> {
    let edges: HashMap<u64, &EdgeRecord> = solid.edges.iter().map(|edge| (edge.id, edge)).collect();
    let mut uses: HashMap<u64, usize> = HashMap::new();
    for coedge in solid.shells.iter().flat_map(|shell| &shell.faces).flat_map(|face| &face.loops).flat_map(|lp| &lp.coedges) {
        *uses.entry(coedge.edge_id).or_default() += 1;
    }
    let mut found = Vec::new();
    for (shell_index, shell) in solid.shells.iter().enumerate() {
        for face in &shell.faces {
            let [lp] = face.loops.as_slice() else { continue };
            let Some(records) = lp.coedges.iter().map(|coedge| edges.get(&coedge.edge_id).copied()).collect::<Option<Vec<_>>>() else { continue };
            let (points, lines): (Vec<&EdgeRecord>, Vec<&EdgeRecord>) = records.into_iter().partition(|edge| edge.degenerate);
            if points.is_empty() || points.iter().any(|edge| uses.get(&edge.id) != Some(&1)) {
                continue;
            }
            let [kept, along] = lines.as_slice() else { continue };
            if kept.id == along.id {
                continue;
            }
            let mut ends = [kept.start_vertex_id, kept.end_vertex_id, along.start_vertex_id, along.end_vertex_id];
            ends[..2].sort_unstable();
            ends[2..].sort_unstable();
            if ends[..2] != ends[2..] {
                continue;
            }
            if let Some(same_direction) = bounds_nothing(face, along, kept, weld) {
                found.push(ZeroAreaFace { shell_index, face_id: face.id, kept_edge: kept.id, along_edge: along.id, same_direction });
            }
        }
    }
    found
}

