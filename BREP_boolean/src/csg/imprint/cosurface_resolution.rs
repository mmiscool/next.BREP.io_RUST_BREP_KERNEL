//! Cosurface boundary exchange identifies entities on two faces. A
//! separating axis beyond source resolution rules out that identification
//! even within the pair classifier's broader contact band (rules A and C).
use super::{FaceRecord, SurfaceClassifyData};

// When a section keeps its own side of the gap, the fragmenter must
// also keep the endpoint image there. Otherwise it can collapse the wall.
pub(super) fn enabled() -> bool {
    crate::switch!("BREP_IMPRINT_COSURFACE_RESOLUTION", true)
        // SNAP also requires LOOPBACK to preserve the closed section.
        && crate::fragment::snap_resolution::enabled()
        // Keeping the caps separate also requires the sliver regions that
        // protect their side strips from the arrangement and weld bands.
        && crate::feature_scale::operand_slivers_mode() == crate::env_read::Mode::On
}

pub(super) fn apart(
    first: &FaceRecord,
    a: &SurfaceClassifyData,
    second: &FaceRecord,
    b: &SurfaceClassifyData,
) -> bool {
    let Some(r) = super::loopback::working_resolution() else {
        return false;
    };
    let (x, y) = (&first.surface, &second.surface);
    // Require at least one affine chart. A planar swept wall on the
    // other side can have a higher-degree parameterization.
    if !(x.is_affine().unwrap_or(false) || y.is_affine().unwrap_or(false))
        || !SurfaceClassifyData::planar_hulls_apart(x, a, y, b, r)
    {
        return false;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!(
            "cosurface apart f={} g={} r={r:e} within2={}",
            first.id,
            second.id,
            !SurfaceClassifyData::planar_hulls_apart(x, a, y, b, 2. * r)
        );
    }
    true
}

