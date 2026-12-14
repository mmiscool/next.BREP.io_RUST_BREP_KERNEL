//! `BREP_SSI_NODE_NEAR_MISS` (default off): a saddle witness whose contact
//! refinement misses the tolerance by a hair is still a crossing node.
//!
//! A rod of radius 2 set across one of radius 5,
//! their axes square and 3 apart, so it touches the wider rod inside at one
//! saddle point. The contact refinement settles 1.000e-7 off it against a
//! tolerance of 1.000e-7: just under in the case's own placement, so the
//! march is split there; just over once the suite moves both rods, so the
//! split never happens, the fitted section crosses itself at the node on the
//! thin rod's face and `a ∩ b` takes the whole thin rod (201.06 against
//! 94.63). Within a few tolerances of contact the two carriers cannot be told
//! apart there, so the branches meet at a node either way.

/// The multiple of the tolerance within which a saddle witness that did not
/// refine onto a contact is tried again. A section a hair off a saddle sits
/// a full curvature band from it (`3 √(2 tol / κ)`, the node's own radius),
/// so a few tolerances keep a near miss that is really two separate branches
/// (the torus a micron off its inner equator: ten tolerances) out.
pub(crate) const NEAR_MISS_BAND: f64 = 4.0;

pub(crate) fn enabled() -> bool {
    crate::switch!("BREP_SSI_NODE_NEAR_MISS", false)
}

/// `BREP_DEBUG_FALLBACK_FIRES`: one stderr line per retry, so a suite run can
/// count where the switch reaches (`node-near-miss fire` when the widened
/// refinement found a saddle, `node-near-miss tried` otherwise).
pub(crate) fn count_fire(saddle: bool, witness: crate::Vec3) {
    if crate::env_read::var("BREP_DEBUG_FALLBACK_FIRES").is_ok() {
        eprintln!(
            "node-near-miss {} at ({:.6}, {:.6}, {:.6})",
            if saddle { "fire" } else { "tried" },
            witness.x,
            witness.y,
            witness.z
        );
    }
}
