//! `BREP_IMPRINT_RESIDUAL_MERGE_BY_RESOLUTION` (default off): the residual coincident-vertex merge
//! does not reunite two vertices that the imprint registry kept apart under tolerance rule A.1.
//!
//! With `BREP_IMPRINT_REGISTRY_RESOLUTION` on, the registry declines to snap two points farther
//! apart than the working resolution r (`registry_resolution::separate`), and records each pair it
//! declined (`ImprintBuilder::registry_apart`, carried in `JunctionEvidence`). Without this switch,
//! `merge_residual_coincident_vertices` then joined such a pair again whenever the segment between
//! them lay on the union of their surfaces within the weld band. On a revolve that meets its pole it
//! reunited two pole vertices 7.18e-6 = 2.53 r apart, and the junction polish moved the survivor
//! by 7.1e-6, breaking the G2 cap annulus.
//!
//! The veto is the registry's own decision, pair by pair, not a fresh distance test. A blanket
//! "farther than r" veto also stopped the near-parallel double-mints that the merge exists for:
//! on csg_tiny_angle_sweep (a cube against itself turned 0.001 degrees), junction pairs 34 r to
//! 108 r apart were kept apart and the cut refused with a sliver, where today it is correct. The
//! registry did not decline those, so they still merge. Without the registry there are no
//! recorded pairs, and nothing changes.

/// The one reader of the switch, for imprint code that depends on the rule.
pub(in crate::imprint) fn enabled() -> bool {
    crate::switch!("BREP_IMPRINT_RESIDUAL_MERGE_BY_RESOLUTION", true)
}

/// Whether the registry kept vertices `a` and `b` apart, so the residual merge must too.
pub(super) fn apart(registry_apart: &super::HashSet<(u64, u64)>, a: u64, b: u64) -> bool {
    if !enabled() || registry_apart.is_empty() {
        return false;
    }
    let apart = registry_apart.contains(&(a.min(b), a.max(b)));
    if apart && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("residual merge kept apart v{a}/v{b} (registry)");
    }
    apart
}
