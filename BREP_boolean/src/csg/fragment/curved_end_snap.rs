//! A cut's end that already sits on its own vertex stays there. The
//! cut-end snap in `face_split` moves an end onto the domain edge within
//! fifty arrangement tolerances. On a plane that edge is the face's rim, so
//! the move puts the end where the solid has no vertex. The assembler's
//! open-corner weld then joins the two vertices and bends the section's
//! edge onto the rim, while the trims stay where they were. A hole circle
//! whose seam vertex sits 3.6e-4 from a box wall left eight coedges ~400r
//! off their edge that way (booleans/patterns/holes-packed-tight).
//! `snap_resolution` protects only closed straight cuts and
//! `exact_end_off_edge` only straight ones, so a curved cut had no limit.
//! Tolerance rule C: a separation of ten resolutions is kept. Between r and
//! 10r the snap stays as it was.
use super::face_split::FragmentIndex;
use super::{FaceKey, FaceRecord, ImprintPieceRecord, Vec2};

pub(crate) fn enabled() -> bool {
    crate::switch!("BREP_FRAGMENT_CURVED_END_KEEP", true)
}

/// Whether the snap of a cut end from `original` to `snapped` must be
/// refused: the cut is curved, the face is a plane read as no cosurface, the end lies on the piece's nearer vertex
/// within the source resolution r, and the snapped place is 10r or more from
/// that vertex in space.
pub(super) fn keeps_place(
    face: &FaceRecord,
    face_key: FaceKey,
    piece: &ImprintPieceRecord,
    index: &FragmentIndex,
    original: Vec2,
    snapped: Vec2,
) -> bool {
    if !enabled() || (original.x == snapped.x && original.y == snapped.y) {
        return false;
    }
    let Some(r) = crate::imprint::loopback::working_resolution() else {
        return false;
    };
    // A straight cut on a plane is `exact_end_off_edge`'s, and a face read as
    // one surface with a face of the other operand keeps its snap (its
    // vertices are read at the pair's band, not placed exactly).
    let straight = piece.curve.degree == 1 && piece.curve.control_points.len() == 2;
    if straight
        || !face.surface.is_affine().unwrap_or(false)
        || index.cosurface_pairs.iter().any(|(first, _)| *first == face_key)
    {
        return false;
    }
    let (Ok(at), Ok(moved)) = (
        face.surface.evaluate(original.x, original.y),
        face.surface.evaluate(snapped.x, snapped.y),
    ) else {
        return false;
    };
    let Some(vertex) = [piece.start_vertex_id, piece.end_vertex_id]
        .iter()
        .filter_map(|id| index.vertex_points.get(id).copied())
        .min_by(|p, q| p.sub(at).length().total_cmp(&q.sub(at).length()))
    else {
        return false;
    };
    let keep = at.sub(vertex).length() < r && moved.sub(vertex).length() >= 10. * r;
    if keep && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("curved end keep f={} d={:e} r={r:e}", face.id, moved.sub(vertex).length());
    }
    keep
}

/// `BREP_FRAGMENT_END_KEEP_ROUND` (default off): the same limit on a face that is not flat, where the
/// snap crosses to a rim (a seam has its own rule in `face_split`). The snap's reach is a share of
/// the face's parameters: on a tool's wall 188 long it came to 0.013, and a section's end 5.9e-3
/// above the tool's rim was moved down onto it. The limit is a length, so a face's size and
/// parameters do not enter.
pub(super) fn keeps_place_round(
    face: &FaceRecord,
    piece: &ImprintPieceRecord,
    index: &FragmentIndex,
    original: Vec2,
    snapped: Vec2,
) -> bool {
    if (original.x == snapped.x && original.y == snapped.y)
        || !crate::switch!("BREP_FRAGMENT_END_KEEP_ROUND", false)
        || face.surface.is_affine().unwrap_or(true)
    {
        return false;
    }
    let closed = face.surface.closed_directions().unwrap_or((true, true));
    if (closed.0 && snapped.x != original.x) || (closed.1 && snapped.y != original.y) {
        return false;
    }
    let Some(r) = crate::imprint::loopback::working_resolution() else {
        return false;
    };
    let (Ok(at), Ok(moved)) = (
        face.surface.evaluate(original.x, original.y),
        face.surface.evaluate(snapped.x, snapped.y),
    ) else {
        return false;
    };
    let keep = [piece.start_vertex_id, piece.end_vertex_id]
        .iter()
        .filter_map(|id| index.vertex_points.get(id).copied())
        .min_by(|p, q| p.sub(at).length().total_cmp(&q.sub(at).length()))
        .is_some_and(|vertex| at.sub(vertex).length() < r && moved.sub(vertex).length() >= 10. * r);
    if keep && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("round end keep f={} d={:e} r={r:e}", face.id, moved.sub(at).length());
    }
    keep
}

