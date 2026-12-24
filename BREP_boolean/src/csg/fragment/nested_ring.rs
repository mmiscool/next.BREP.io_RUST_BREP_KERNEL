//! Certify the simplest case of a thin strip between a boundary and a cut.
//! Only the coarse chart crossing is reconsidered. The ordinary loop splitter
//! must still accept both vertices, both wires and their sample points.
use super::{exact_circle, BrepSolid, FaceFragmentRecord, FaceRecord, FragmentIndex, Vec3};

pub(super) fn retry(
    solid: &BrepSolid,
    face: &FaceRecord,
    index: &FragmentIndex,
    id: u64,
    split: impl FnOnce() -> Option<Vec<FaceFragmentRecord>>,
) -> Option<Vec<FaceFragmentRecord>> {
    if !matches!(face.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })) {
        return None;
    }
    let [boundary] = face.loops.as_slice() else { return None };
    let [coedge] = boundary.coedges.as_slice() else { return None };
    let edge = solid.edges.iter().find(|e| e.id == coedge.edge_id)?;
    let piece = index.pieces_by_id.get(&id)?;
    if edge.degenerate || edge.start_vertex_id != edge.end_vertex_id || piece.start_vertex_id != piece.end_vertex_id {
        return None;
    }

    let (outer, axis, r, slack) = exact_circle(&edge.curve)?;
    let (inner, normal, s, error) = exact_circle(&piece.curve)?;
    let offset = inner.sub(outer);
    // Same model-space strip floor as face_split::strip_between. Use a
    // lower bound for the entire circumference, including the exact-circle
    // reconstruction error, not the gap between sampled polygons.
    let margin = 4.0 * (slack + error);
    let gap = r - s - offset.length() - margin;
    if axis.cross(normal).length() > 1e-12 || offset.dot(axis).abs() > slack + error || !(gap > 8e-7) {
        return None;
    }

    // An eccentric strip can be thin at just one end. Keep the full
    // classification clearance for every witness used by selection, even
    // at the wide end, and require one disk and one annulus.
    let band = crate::tolerance::COINCIDENCE_DISTANCE_FLOOR + margin;
    let records = split()?;
    let [a, b] = records.as_slice() else { return None };
    if !matches!((a.loops.len(), b.loops.len()), (1, 2) | (2, 1)) {
        return None;
    }
    for f in &records {
        let clear = |p: Vec3| {
            let radius = p.sub(inner).length();
            let inside_cut = f.loops.len() == 1;
            p.sub(outer).length() < r - band && if inside_cut { radius < s - band } else { radius > s + band }
        };
        if !clear(f.test_point) || !f.extra_test_points.iter().copied().all(clear) {
            return None;
        }
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("nested ring split: face {} piece {id} gap {gap:e}", face.id);
    }
    Some(records)
}
