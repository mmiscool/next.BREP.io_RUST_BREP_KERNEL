//! One curve, minted twice, merged once its ends are final (peer suites entry 15: a pin 1e-3 off
//! its bore's axis, ends flush, intersected with the bush). The coincident-piece merge runs before
//! the junctions are canonicalized: there the cap-to-cap exchange's copy of the pin's rim still
//! ran on to the pin's seam, 5e-4 past the crossing where the wall's section of the same arc
//! stopped, so the two were kept. Canonicalization then cut both at one crossing vertex; both
//! copies stood on the bush's cap, and its arrangement, given two chains on one path beside a
//! crossing at 3e-4 rad, came apart into 1,586 regions whose slivers took the caps with them.
//!
//! `BREP_COINCIDENT_MERGE_AFTER_JUNCTIONS` (default off): after the junctions are final, two
//! pieces between the same two vertices whose trimmed spans lie within the working resolution of
//! each other, both ways, are one piece: the first keeps its curve and takes the other's pcurves
//! and face registrations. A piece that reuses a boundary edge is left alone, nothing is merged
//! without a resolution, and two exact arcs of distinct circles stay two, however close: a lens
//! thinner than the resolution keeps both its rims.
use super::{ImprintPieceRecord, ImprintResultRecord};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_COINCIDENT_MERGE_AFTER_JUNCTIONS", false)
}

/// Whether every one of seventeen stations of `a`'s trimmed span projects onto `b`'s trimmed
/// span within `band`.
fn within(a: &ImprintPieceRecord, b: &ImprintPieceRecord, band: f64) -> bool {
    let (low, high) = (b.t0.min(b.t1), b.t0.max(b.t1));
    let margin = (high - low) * 1e-6 + 1e-12;
    (0..=16).all(|k| {
        let Ok(point) = a.curve.evaluate(a.t0 + (a.t1 - a.t0) * f64::from(k) / 16.0) else { return false };
        crate::project_point_to_curve(&b.curve, point)
            .is_ok_and(|foot| foot.distance <= band && foot.u >= low - margin && foot.u <= high + margin)
    })
}

fn same_ends(a: &ImprintPieceRecord, b: &ImprintPieceRecord) -> bool {
    (a.start_vertex_id, a.end_vertex_id) == (b.start_vertex_id, b.end_vertex_id)
        || (a.start_vertex_id, a.end_vertex_id) == (b.end_vertex_id, b.start_vertex_id)
}

/// Merge the coincident pairs; the number of pieces absorbed.
pub(super) fn merge(result: &mut ImprintResultRecord) -> usize {
    if !enabled() {
        return 0;
    }
    let Some(r) = super::loopback::working_resolution() else { return 0 };
    let mut absorbed = 0;
    let mut index = 0;
    while index < result.pieces.len() {
        let mut other = index + 1;
        while other < result.pieces.len() {
            let (a, b) = (&result.pieces[index], &result.pieces[other]);
            let coincide = a.shared_edge.is_none()
                && b.shared_edge.is_none()
                && a.start_vertex_id != a.end_vertex_id
                && same_ends(a, b)
                && within(a, b, r)
                && within(b, a, r)
                && !super::driver::distinct_exact_circles(&a.curve, &b.curve).unwrap_or(true);
            if !coincide {
                other += 1;
                continue;
            }
            // The keeper is the piece more faces register, so that a copy only one face holds
            // hands nothing over (the nist-ctc-02 tub's reflex cuts).
            let registered = |id: u64| result.by_face.iter().filter(|face| face.piece_ids.contains(&id)).count();
            let swap = registered(result.pieces[other].id) > registered(result.pieces[index].id);
            // A pcurve runs the way of its own piece. One handed to a keeper that runs the other
            // way opens the loops of the face it lies on, so such a pair is left as it is.
            let (keeper, gone) = if swap { (&result.pieces[other], &result.pieces[index]) } else { (&result.pieces[index], &result.pieces[other]) };
            let hands_over = gone.pcurves.iter().any(|pcurve| !keeper.pcurves.iter().any(|own| own.operand == pcurve.operand && own.face_id == pcurve.face_id));
            if hands_over && keeper.start_vertex_id != gone.start_vertex_id {
                other += 1;
                continue;
            }
            if swap {
                result.pieces.swap(index, other);
            }
            let gone = result.pieces.remove(other);
            let keeper = &mut result.pieces[index];
            for pcurve in gone.pcurves {
                if !keeper.pcurves.iter().any(|own| own.operand == pcurve.operand && own.face_id == pcurve.face_id) {
                    keeper.pcurves.push(pcurve);
                }
            }
            let keeper_id = keeper.id;
            for record in &mut result.by_face {
                if let Some(position) = record.piece_ids.iter().position(|&id| id == gone.id) {
                    if record.piece_ids.contains(&keeper_id) {
                        record.piece_ids.remove(position);
                    } else {
                        record.piece_ids[position] = keeper_id;
                    }
                }
            }
            if env_read!("BREP_DEBUG_FALLBACK_FIRES").is_some() {
                eprintln!("coincident after junctions: p{} into p{keeper_id} (r {r:.3e})", gone.id);
            }
            absorbed += 1;
        }
        index += 1;
    }
    absorbed
}

