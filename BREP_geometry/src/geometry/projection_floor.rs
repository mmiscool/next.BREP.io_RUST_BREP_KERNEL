//! Guards for the projection Newton walks.
//!
//! 3c, `BREP_FOOT_STEP_LIMIT_GUARD` (default on (`=0` off)): the curve foot Newton clamps its step to
//! `[-step_limit, step_limit]`, and `f64::clamp` panics on a NaN or reversed bound. A caller
//! that divides a zero interval by a zero range (`blend/chain/closed.rs`, `closest_on_rail`'s
//! `reach`) hands in NaN. With the switch on, a NaN limit reads as no limit and a negative one
//! as its magnitude; any limit that did not panic before reads unchanged, bit for bit.
//!
//! 3a, `BREP_NEWTON_RELATIVE_DET` (mode, default off; geom-b-02): the surface foot Newton stops
//! when `|det| <= 1e-12`, a bar on a length⁴ quantity, so on a patch below about 1e-3 in size it
//! never steps and the foot is the seed. On: it stops only when that bar and
//! [`crate::tolerance::singular_2x2`] agree (the `min` form: ordinary and large patches stay on
//! the legacy test bit for bit). The walk keeps its best iterate, so no answer gets worse.
//!
//! 3b, `BREP_PROJECTION_DEGENERATE_SINE` (mode, default on; geom-b-03, cost only): the global
//! projection calls a foot degenerate (and rescans the dense grid and the ring) when
//! `|su x sv| <= 1e-5 (1 + |su| + |sv|)`, length² against length, so every foot on a small patch
//! is degenerate and every one rescans. On: degenerate when the sine of the tangents is below 1e-5
//! or a tangent is below `FP_FLOOR` times the patch extent. The rescans keep a candidate only
//! when strictly closer, so a foot the new test flags can only improve; one it no longer flags
//! keeps its converged Newton foot, as on an ordinary patch.
//!
//! `=check` on 3a and 3b keeps today's answer and prints one `projection_floor check site=<site>`
//! line where the new test disagrees with the legacy one; [`census`] counts them.
use std::sync::atomic::{AtomicUsize, Ordering};

use crate::env_read::Mode;
use crate::{NurbsSurface, Vec3};

/// The 3a switch's name.
#[allow(dead_code)]
pub(crate) const NEWTON_DET: &str = "BREP_NEWTON_RELATIVE_DET";
/// The 3b switch's name.
#[allow(dead_code)]
pub(crate) const DEGENERATE_SINE: &str = "BREP_PROJECTION_DEGENERATE_SINE";


/// The 3a mode (`BREP_NEWTON_RELATIVE_DET`, default off; off while a legacy rerun is forced).
pub(crate) fn newton_det_mode() -> Mode {
    if crate::relative_floor::legacy_forced() {
        return Mode::Off;
    }
    crate::mode_switch!("BREP_NEWTON_RELATIVE_DET", false)
}

/// The 3b mode (`BREP_PROJECTION_DEGENERATE_SINE`, default on).
pub(crate) fn degenerate_sine_mode() -> Mode {
    crate::mode_switch!("BREP_PROJECTION_DEGENERATE_SINE", true)
}

#[derive(Clone, Copy)]
enum Site {
    NewtonDet,
    DegenerateFewer,
    DegenerateMore,
}

const SITES: [Site; 3] = [Site::NewtonDet, Site::DegenerateFewer, Site::DegenerateMore];

impl Site {
    fn name(self) -> &'static str {
        match self {
            Site::NewtonDet => "newton_relative_det",
            Site::DegenerateFewer => "degenerate_no_longer",
            Site::DegenerateMore => "degenerate_newly",
        }
    }
}

static FIRES: [AtomicUsize; 3] = [const { AtomicUsize::new(0) }; 3];

/// How many times each 3a/3b site disagreed with the legacy test in this process (any mode but off).
pub fn census() -> Vec<(&'static str, usize)> {
    SITES.iter().map(|site| (site.name(), FIRES[*site as usize].load(Ordering::Relaxed))).collect()
}

fn record(mode: Mode, site: Site, detail: std::fmt::Arguments<'_>) {
    FIRES[site as usize].fetch_add(1, Ordering::Relaxed);
    if mode == Mode::Check {
        eprintln!("projection_floor check site={} {detail}", site.name());
    } else if crate::profile::profile_enabled() {
        crate::profile_line!("projection_floor on site={} {detail}", site.name());
    }
}

/// 3a: whether the surface foot Newton treats its symmetric Jacobian `[[j00, j01], [j01, j11]]`
/// as singular. Off and check: the legacy `|det| <= epsilon` (check records a disagreement).
pub(crate) fn newton_singular(mode: Mode, epsilon: f64, det: f64, j00: f64, j01: f64, j11: f64) -> bool {
    let legacy = det.abs() <= epsilon;
    if mode == Mode::Off || !legacy || crate::tolerance::singular_2x2(det, j00, j01, j01, j11) {
        return legacy;
    }
    record(mode, Site::NewtonDet, format_args!("det={det:.3e} j00={j00:.3e} j11={j11:.3e}"));
    mode != Mode::On
}

/// 3b: whether a foot with tangents `su`, `sv` on `surface` is degenerate.
pub(crate) fn degenerate_foot(mode: Mode, surface: &NurbsSurface, su: Vec3, sv: Vec3) -> bool {
    let cross = su.cross(sv).length();
    let legacy = cross <= 1e-5 * (1.0 + su.length() + sv.length());
    if mode == Mode::Off {
        return legacy;
    }
    let (lu, lv) = (su.length(), sv.length());
    let relative = cross <= 1e-5 * lu * lv || {
        let extent = surface_extent(surface);
        lu.min(lv) <= crate::tolerance::FP_FLOOR * extent
    };
    if relative != legacy {
        let site = if legacy { Site::DegenerateFewer } else { Site::DegenerateMore };
        record(mode, site, format_args!("cross={cross:.3e} su={lu:.3e} sv={lv:.3e}"));
    }
    if mode == Mode::On { relative } else { legacy }
}

/// The diagonal of the patch's control hull (dehomogenised), its size for the pole test.
fn surface_extent(surface: &NurbsSurface) -> f64 {
    crate::tolerance::model_scale(
        surface.control_points.iter().flatten().filter_map(|control| control.point().ok()),
    )
}

/// `BREP_FOOT_STEP_LIMIT_GUARD` (default on (`=0` off)).
pub(crate) fn foot_step_limit_guard_on() -> bool {
    crate::switch!("BREP_FOOT_STEP_LIMIT_GUARD", true)
}

/// The bound the foot Newton may clamp its step to: `step_limit` itself when it is a valid
/// bound (not NaN, not negative), infinity for NaN, its magnitude when negative.
#[inline]
pub(crate) fn foot_step_limit(step_limit: f64) -> f64 {
    if step_limit.is_nan() {
        f64::INFINITY
    } else if step_limit < 0.0 {
        -step_limit
    } else {
        step_limit
    }
}


