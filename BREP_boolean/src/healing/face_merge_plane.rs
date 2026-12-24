//! `BREP_FACE_MERGE_PLANE_BY_RESOLUTION` (default on): two planar faces merge as one plane only
//! when each one's whole trim lies within the operation's resolution of the other's plane, both
//! ways (rule A of the kernel tolerance rule; the bound is `plane_identity::plane_gap`). Without it
//! the coplanarity test accepts normals within 1 - 1e-7 in dot product and checks one face's domain
//! corners against a band of at least 1e-6, so planes turned by 0.0001 degrees merge: on the
//! [1,2,3] common of two unit-ten cubes, two pairs of distinct faces became one each (12 faces to 10).
//!
//! Keeping two faces apart is always a valid answer, so the veto cannot refuse an operation by
//! itself. On doubt (no boolean frame, a carrier that is not an affine plane, an unreadable trim)
//! today's decision stands.
use super::FaceRecord;

pub(crate) fn enabled() -> bool {
    crate::switch!("BREP_FACE_MERGE_PLANE_BY_RESOLUTION", true)
}

/// Whether the switch keeps two faces that the coplanarity test would merge.
pub(super) fn keeps_apart(first: &FaceRecord, second: &FaceRecord) -> bool {
    if !enabled() {
        return false;
    }
    let Some(r) = crate::imprint::loopback::working_resolution() else {
        return false;
    };
    let Some(gap) = crate::imprint::plane_identity::plane_gap(first, second) else {
        return false;
    };
    let apart = gap > r;
    if apart && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("face merge plane: faces {} and {} kept apart, gap={gap:e} r={r:e}", first.id, second.id);
    }
    apart
}

