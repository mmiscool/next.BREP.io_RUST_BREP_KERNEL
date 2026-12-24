//! Rule out a fold over an entire right circular frustum.
use super::carriers::{shell_displacement, COLLAPSE_FACTOR};
use crate::env_read::Mode;
use crate::offset_regularity::{scan_offset_regularity, Certainty, ScanBudget, TrimRegion};
use crate::{AnalyticSurface, FaceRecord, NurbsSurface, Vec3};

/// Principal curvature is zero along a ruling. Its magnitude around a
/// parallel is |h| / (hypot(h, Δr) r). The radius is linear in v, so
/// using the smaller end and |distance| bounds both offset signs on every
/// trim. Keep three orders of magnitude clear of the scan's collapse bar.
fn lower_bound(surface: &NurbsSurface, distance: f64) -> Option<f64> {
    if surface.degree_u != 2 || surface.degree_v != 1 || surface.control_points.len() != 9 {
        return None;
    }
    let AnalyticSurface::RuledRevolution {
        frame,
        rho0,
        rho1,
        height,
    } = surface.analytic()?
    else {
        return None;
    };
    let radius = rho0.min(*rho1);
    let span = height.hypot(rho1 - rho0);
    let size = span.max(*rho0).max(*rho1);
    let change = distance.abs() * (height.abs() / span);
    let factor = 1. - change / radius;
    // Leave cylinders, tips, ill-conditioned frames and thin charts to
    // the existing paths. No partial-domain or near-axis extrapolation.
    if !(size.is_finite()
        && (rho1 - rho0).abs() > 1e-9 * size.max(1.)
        && radius.min(height.abs()) > 1e-3 * size
        && frame.origin.length() <= 128. * size
        && factor >= 1e3 * COLLAPSE_FACTOR)
    {
        return None;
    }
    // Recognition uses a world-coordinate tolerance. Verify the actual
    // rational net in local coordinates to roundoff, including the knots
    // and weights, before relying on its curvature.
    let line = crate::make_line(
        frame.x_axis.scale(*rho0),
        frame.x_axis.scale(*rho1).add(frame.axis.scale(*height)),
    )
    .ok()?;
    let ideal =
        crate::make_revolution(Vec3::default(), frame.axis, &line, std::f64::consts::TAU).ok()?;
    if surface.knots_u != ideal.knots_u || surface.knots_v != ideal.knots_v {
        return None;
    }
    let roundoff = 128. * f64::EPSILON * size;
    for (row, expected) in surface.control_points.iter().zip(&ideal.control_points) {
        if row.len() != expected.len() {
            return None;
        }
        for (p, q) in row.iter().zip(expected) {
            let delta = Vec3::new(
                (-frame.origin.x).mul_add(p.w, p.x) - q.x,
                (-frame.origin.y).mul_add(p.w, p.y) - q.y,
                (-frame.origin.z).mul_add(p.w, p.z) - q.z,
            );
            if p.w != q.w || !(delta.length() <= roundoff * p.w) {
                return None;
            }
        }
    }
    Some(factor)
}

pub(super) fn regular(face: &FaceRecord, distance: f64, existing: Option<&TrimRegion>) -> bool {
    let mode = crate::mode_switch!("BREP_OFFSET_CONE_FOLD_CERT", true);
    if mode == Mode::Off || distance == 0. {
        return false;
    }
    let Some(bound) = lower_bound(&face.surface, distance) else {
        return false;
    };
    // Keep the carve's pcurve reads and any errors they may report. The
    // collapse caller has already built exactly this region.
    let trim;
    let region = match existing {
        Some(region) => region,
        None => {
            let Ok(region) = TrimRegion::from_face(face) else {
                return false;
            };
            trim = region;
            &trim
        }
    };
    if mode == Mode::Check {
        let shifts = [shell_displacement(face, distance)];
        let mut scan = scan_offset_regularity(
            &face.surface,
            region,
            &shifts,
            COLLAPSE_FACTOR,
            ScanBudget::SHELL_FACE,
        )
        .expect("cone factor check: regularity scan failed");
        assert!(
            scan.sampled > 0
                && scan.collapsed == 0
                && scan.between_collapsed == 0
                && matches!(
                    scan.certify(&face.surface, region, &shifts, COLLAPSE_FACTOR),
                    Certainty::Regular
                ),
            "cone factor check: face {} bound {bound} disagrees with scan {scan:?}",
            face.id
        );
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        let stage = if existing.is_some() {
            "collapse"
        } else {
            "carve"
        };
        eprintln!("cone fold cert: {stage} face={} bound={bound}", face.id);
    }
    true
}

