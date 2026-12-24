//! Straight unscaled twists. The first shortcut constructs the level screw
//! directly. The second retains the station loft and certifies its actual
//! wall control nets. Both decline to the ordinary sweep on any uncertainty.
use super::*;
use crate::env_read::Mode;

fn straight(profile: &[NurbsCurve], path: &NurbsCurve) -> Option<(Vec<NurbsCurve>, f64)> {
    if path.degree != 1
        || path.control_points.len() != 2
        || path.knots != [0., 0., 1., 1.]
        || path.control_points.iter().any(|p| p.w != 1.)
    {
        return None;
    }
    let start = path.evaluate(0.).ok()?;
    let delta = path.evaluate(1.).ok()?.sub(start);
    let axis = delta.normalized().ok()?;
    let anchor = profile_anchor_original(profile).ok()?;
    let mut reach = 0_f64;
    for cp in profile.iter().flat_map(|c| &c.control_points) {
        if !(cp.w > 0.) {
            return None;
        }
        reach = reach.max(cp.point().ok()?.sub(start).length());
    }
    let band = 128. * f64::EPSILON * delta.length().max(reach);
    if !(reach > 0.
        && anchor.origin.sub(start).length() <= band
        && anchor.normal.cross(axis).length() <= 128. * f64::EPSILON)
    {
        return None;
    }
    // Use the same start frame as the path sampler. Even with parallel
    // normals, perpendicular() may choose a different coordinate axis.
    let (placed, _) =
        place_section(profile, anchor, SectionPlacement::Transplant, start, axis).ok()?;
    Some((placed, reach))
}

fn candidate(
    profile: &[NurbsCurve],
    path: &NurbsCurve,
    angle: f64,
) -> Option<(BrepSolid, SweepStationReport)> {
    if !angle.is_finite() || angle.abs() < 1e-6 {
        return None;
    }
    let (placed, reach) = straight(profile, path)?;
    // Bound the unit-radius Hermite remainder as well as the ordinary
    // absolute wall error. A pure rotation preserves section area.
    let tolerance = SWEEP_DEFAULT_TOLERANCE.min(4e-10 * reach);
    let swept = sweep_straight_twist(&placed, path, angle, tolerance, false)?;
    let r = swept.report?;
    let accepted = r.ideal_volume > 0.
        && r.volume_residual <= 1e-9 * r.ideal_volume
        && r.wall_deviation <= SWEEP_DEFAULT_TOLERANCE
        && swept.solid.validate().is_empty();
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("twist accept test: {}", if accepted { "accept" } else { "decline" });
    }
    if !accepted {
        return None;
    }
    Some((swept.solid, r))
}

pub(super) fn screw(
    profile: &[NurbsCurve],
    path: &NurbsCurve,
    angle: f64,
    mode: Mode,
    legacy: impl FnOnce() -> Result<BrepSolid, KernelRefusal>,
) -> Result<BrepSolid, KernelRefusal> {
    // The level engine stacks separate wall rows beyond two turns.
    // Avoid constructing them only to decline on face count below.
    if angle.abs() > 2. * std::f64::consts::TAU {
        return legacy();
    }
    let Some((solid, report)) = candidate(profile, path, angle) else {
        return legacy();
    };
    // Avoid changing the number of walls on a stacked multi-row screw.
    if solid.shells.len() != 1 || solid.shells[0].faces.len() != profile.len() + 2 {
        return legacy();
    }
    if brep_geometry::profile::profile_enabled() {
        eprintln!(
            "sweep.twist_screw FIRE stations={} volume_residual={:e}",
            report.budget.stations, report.volume_residual
        );
    }
    if mode == Mode::Check {
        let old = legacy();
        let agrees = old.as_ref().is_ok_and(|s| {
            s.shells.len() == 1
                && s.shells[0].faces.len() == solid.shells[0].faces.len()
                && crate::solid_mass_properties(s).is_ok_and(|m| {
                    (m.volume - report.ideal_volume).abs() <= 1e-5 * report.ideal_volume
                })
        });
        eprintln!(
            "sweep.twist_screw {}",
            if agrees { "agree" } else { "DISAGREE" }
        );
        return old;
    }
    Ok(solid)
}

/// Prove a four-sided loft is a stack of strictly convex quadrilaterals.
/// All columns have the same strictly increasing z spline. At fixed z the
/// four edges are affine segments, each a convex combination of its active
/// control vectors. If every pair of possibly co-active adjacent vectors
/// has positive determinant, bilinearity proves the same at every height.
/// This proof is deliberately local to +Z and polynomial linear walls.
fn convex_levels(s: &BrepSolid) -> bool {
    let [shell] = s.shells.as_slice() else {
        return false;
    };
    if shell.faces.len() != 6 {
        return false;
    }
    let wall = |i: usize| &shell.faces[i % 4].surface;
    let reference = wall(0);
    if reference.control_points.len() != 2 {
        return false;
    }
    let levels = &reference.control_points[0];
    if levels.len() < 2 || !levels.windows(2).all(|p| p[0].z < p[1].z) {
        return false;
    }
    for i in 0..4 {
        let w = wall(i);
        if w.degree_u != 1
            || w.degree_v != reference.degree_v
            || w.knots_v != reference.knots_v
            || w.control_points.len() != 2
            || w.control_points.iter().any(|column| {
                column.len() != levels.len()
                    || column
                        .iter()
                        .zip(levels)
                        .any(|(v, r)| v.w != 1. || v.z != r.z)
            })
        {
            return false;
        }
    }
    for i in 0..4 {
        let w = wall(i);
        let next = wall(i + 1);
        for j in 0..levels.len() {
            let b = w.control_points[1][j];
            let c = next.control_points[0][j];
            if b.x != c.x || b.y != c.y {
                return false;
            }
            let edge = |wall: &NurbsSurface, k: usize| {
                let (p, q) = (wall.control_points[0][k], wall.control_points[1][k]);
                Vec3::new(q.x - p.x, q.y - p.y, 0.)
            };
            let u = edge(w, j);
            for k in j.saturating_sub(w.degree_v)..=(j + w.degree_v).min(levels.len() - 1) {
                let v = edge(next, k);
                if !(u.cross(v).z > 1e-8 * u.length() * v.length()) {
                    return false;
                }
            }
        }
    }
    true
}

pub(super) fn station_loft(
    sections: &[Vec<NurbsCurve>],
    profile: &[NurbsCurve],
    run: &StationRun<'_>,
    angle: f64,
    mode: Mode,
) -> Result<BrepSolid, KernelRefusal> {
    let legacy = || loft_profile_brep(sections);
    let [path] = run.chain else { return legacy() };
    if angle == 0. || run.end_scale.is_some() || profile.len() != 4 {
        return legacy();
    }
    let Some((placed, reach)) = straight(profile, path) else {
        return legacy();
    };
    if !crate::solid_sweep::section_is_simple(&placed, Vec3::Z, reach) {
        return legacy();
    }
    let Ok(s) = crate::loft_topology::loft_profile_brep_unscanned(sections) else {
        return legacy();
    };
    if !convex_levels(&s) {
        return legacy();
    }
    if brep_geometry::profile::profile_enabled() {
        eprintln!("sweep.twist_unscanned FIRE stations={}", sections.len());
    }
    if mode == Mode::Check {
        let old = legacy();
        let identical = old.as_ref().is_ok_and(
            |o| matches!((serde_json::to_vec(o),serde_json::to_vec(&s)),(Ok(a),Ok(b)) if a==b),
        );
        eprintln!(
            "sweep.twist_unscanned {}",
            if identical { "agree" } else { "DISAGREE" }
        );
        return old;
    }
    Ok(s)
}

