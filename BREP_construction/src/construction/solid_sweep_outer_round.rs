//! The regular outer arc of a horn or spindle torus swept across its axis.
//! The untrimmed torus can pinch or fold. This arc never reaches that part.

use super::{assemble_split, split_revolved, BrepSolid, Screw, SolidTool, Vec3, PI, TAU};

pub(super) fn retry(screw: &Screw, tool: &SolidTool) -> Option<BrepSolid> {
    let SolidTool::Revolved {
        axis_origin,
        axis_direction,
        radial,
        meridian,
    } = tool
    else {
        return None;
    };
    if screw.frame.is_some()
        || screw.turns.is_some()
        || screw.omega != 0.0
        || screw.c2 != 0.0
        || screw.c == 0.0
        || screw.e.dot(axis_direction.normalized().ok()?) != 0.0
    {
        return None;
    }
    let split = split_revolved(
        screw,
        *axis_origin,
        *axis_direction,
        *radial,
        meridian,
        true,
    )
    .ok()?;
    let body = assemble_split(*screw, tool, split).ok()?;
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("solid sweep: transverse outer round");
    }
    Some(body)
}

/// In a transverse slide the normal speed is proportional to
/// cos(v) (e·u1 cos(psi) + e·u2 sin(psi)). On the outer half of the
/// meridian circle cos(v) is positive except possibly at an end rim.
/// The same two meridians therefore separate front and back throughout.
pub(super) fn grazing_angles(
    e: Vec3,
    u1: Vec3,
    u2: Vec3,
    start: f64,
    end: f64,
) -> Option<Vec<f64>> {
    let equator = (start / TAU).round() * TAU;
    if !(start < end && start >= equator - PI / 2.0 && end <= equator + PI / 2.0) {
        return None;
    }
    let phase = e.dot(u2).atan2(e.dot(u1));
    let mut roots = vec![
        (phase - PI / 2.0).rem_euclid(TAU),
        (phase + PI / 2.0).rem_euclid(TAU),
    ];
    roots.sort_by(f64::total_cmp);
    Some(roots)
}

