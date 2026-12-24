//! A touch is not a coincidence (peer suites entry 31: a ball 1e-7 to 1e-6 above a slab or a
//! disc, united with it, came back without the ball). The ball's one face reads Out at its test
//! point, the pole, which stands within the size-derived coincidence band of the slab's top; the
//! coincident-On rescue then took it for a face lying on the slab (the tangent planes there are
//! parallel), and a union drops an On face with opposed normals. An On primary is already probed
//! for this (a step toward each extra point leaves the band at once at a tangency); the rescue
//! was not.
//!
//! `BREP_TANGENT_ON_RESCUE_PROBE` (default off): before the rescue, step a twentieth of the way
//! from the test point toward each extra test point and put the step back on the fragment's own
//! surface (so a curved face lying in a curved bore stays on it). When every step leaves the
//! coincidence band, the contact is a point or a line and the rescue is declined: the In/Out
//! verdict and the extras' vote stand. Only steps whose foot lies inside the fragment's own trim
//! are read. A fragment without extra points, a step that does not project, or no step inside the
//! fragment keeps today's rescue; so does one step that stays in the band (a line contact, a
//! shared patch).
use super::*;

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_TANGENT_ON_RESCUE_PROBE", true)
}

/// Whether the coincident-On rescue is declined for `fragment`: only a touch, as above.
pub(super) fn declines(classifier: &SolidClassifier, fragment: &FaceFragmentRecord, debug: bool) -> Result<bool, KernelRefusal> {
    if !enabled() || fragment.extra_test_points.is_empty() {
        return Ok(false);
    }
    let mut read = 0;
    for &extra in &fragment.extra_test_points {
        let step = fragment.test_point.add(extra.sub(fragment.test_point).scale(0.05));
        let Ok(foot) = crate::project_point_to_surface(&fragment.surface, step) else { return Ok(false) };
        // A step off the fragment (a thin ring's chord crosses its bore) says nothing about it.
        if !crate::fragment::loop_split::record_contains(fragment, Vec2 { x: foot.u, y: foot.v })? {
            continue;
        }
        read += 1;
        if classifier.coincident_on_normal(foot.point).or_refuse(KernelStage::Select, "coincident_on_normal")?.is_some() {
            return Ok(false);
        }
    }
    if read == 0 {
        return Ok(false);
    }
    if debug || crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("tangent rescue declined: face {} touches the other body only at its test point", fragment.source_face_id);
    }
    Ok(true)
}

