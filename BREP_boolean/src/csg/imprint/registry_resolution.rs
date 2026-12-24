//! Tolerance rule A.1 for point snaps in the imprint registry. The source
//! resolution is expressed in the current operation's working units.

#[path = "registry_resolution/anchor.rs"]
pub(super) mod anchor;
#[path = "registry_resolution/rim.rs"]
pub(super) mod rim;
#[path = "registry_resolution/straight_split.rs"]
pub(crate) mod straight_split;

/// Whether the imprint registry vetoes point snaps beyond the source resolution.
/// The later residual merge must respect the same separation or junction
/// polishing can move a resolved intersection back toward the wrong vertex.
pub fn enabled() -> bool {
    crate::switch!("BREP_IMPRINT_REGISTRY_RESOLUTION", true)
        && super::candidate_node_enabled()
        && crate::feature_scale::ResolvedWedges::enabled()
        && super::junctions::residual_merge_resolution::enabled()
}

pub(super) fn separate(distance: f64) -> bool {
    if !enabled() {
        return false;
    }
    let Some(r) = super::loopback::working_resolution() else {
        return false;
    };
    let separate = distance > r;
    if separate && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("registry cap gap={distance:e} r={r:e}");
    }
    separate
}

/// A canonical parameter image may express the same rim or periodic
/// seam in a different chart. Only object when it folds one proved
/// endpoint onto the other (rule A.1).
pub(crate) fn preserves_image(
    rims: &[[crate::Vec3; 2]],
    face: &crate::FaceRecord,
    vertex: crate::Vec3,
    original: crate::Vec2,
    image: crate::Vec2,
) -> bool {
    if original.x == image.x && original.y == image.y {
        return true;
    }
    let Some(r) = super::loopback::working_resolution() else { return true };
    let Ok(mapped) = face.surface.evaluate(image.x, image.y) else { return true };
    !folds_rim(rims, vertex, mapped, r)
        || !face.surface.evaluate(original.x, original.y)
            .is_ok_and(|point| point.sub(vertex).length() <= r)
}

fn folds_rim(rims: &[[crate::Vec3; 2]], vertex: crate::Vec3, mapped: crate::Vec3, r: f64) -> bool {
    let across = |a: crate::Vec3, b: crate::Vec3| {
        vertex.sub(a).length() <= r && mapped.sub(b).length() <= r
    };
    mapped.sub(vertex).length() > r
        && rims.iter().any(|&[a, b]| across(a, b) || across(b, a))
}

