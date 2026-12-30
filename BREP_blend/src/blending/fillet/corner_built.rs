//! A corner the sequential build made and could not keep (`BREP_FILLET_CORNER_BUILT_REFUSED`).
//!
//! The sequential build rounds each convex corner after the edges, and leaves a corner the rounder
//! declines as the edge fillets meeting there. That is a body nobody asked for, yet closed and
//! valid, so nothing after it objects. Where the rounder declined a shape it does not know, today's
//! answer stays. Where it built the corner and its own validation rejected the result, the body it
//! was built on is not one the corner fits, and the group refuses.
use crate::{KernelRefusal, KernelStage, RefusalClass, Vec3};

/// The group's refusal for a corner at `corner` whose rounding ended in `error`, if the rounder
/// built it and validation rejected what it built.
pub(super) fn refusal(corner: Vec3, error: &KernelRefusal) -> Option<KernelRefusal> {
    if !crate::switch!("BREP_FILLET_CORNER_BUILT_REFUSED", true) {
        return None;
    }
    let built = error.stage == KernelStage::Validate && matches!(&error.class, RefusalClass::Internal { what } if what == "validate");
    if !built {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("corner built: refused at {corner:?}");
    }
    Some(KernelRefusal::internal(
        KernelStage::Validate,
        "corner_built",
        format!(
            "fillet_edges: the corner at ({:.6}, {:.6}, {:.6}) was rounded and the rounding failed validation; the filleted edges alone are not the round asked for: {}",
            corner.x, corner.y, corner.z, error.message
        ),
    ))
}

