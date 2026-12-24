//! Relative singularity tests for the curve-curve and curve-surface
//! Newton solves, and the SSI opening-step census. Three mode switches, each default off; every
//! one reads off while [`crate::tolerance::legacy_forced`] holds (the shared legacy rerun) and while
//! this module's own [`force_legacy`] holds.
//!
//! The four re-routing switches (these three and the projection walk's `BREP_NEWTON_RELATIVE_DET`) read off
//! on a thread while [`force_legacy`] holds there: the kernel facade's legacy rerun
//! forces them, and only them, for one rerun of a refused operation. The forcing is thread-local,
//! so another operation is never affected; a rayon job inside an operation that can reach these
//! reads takes the caller's state with [`forced_state`] before it spawns and runs under
//! [`with_forced_state`]: `env_read::Carried` carries it (claim slots, STEP import bodies, the
//! test pool) and the sweep trim's pool rows wrap it themselves.
//!
//! - `BREP_CC_NEWTON_RELATIVE_SINGULAR` (2a, intersect-fragment-01): `newton_closest_pair` stops
//!   and returns its unrefined pair when `|det| <= 1e-12`, a bar on a length⁴ quantity, so a
//!   transverse pair of curves below about 1e-3 in size is never refined and its hit is dropped
//!   by the caller's gap test. On: singular only when the legacy bar AND
//!   [`crate::tolerance::singular_2x2`] (relative to `|j00 j11| + |j01 j10|`) agree, so every
//!   ordinary and large pair stays on the legacy test bit for bit. Fallback (a missed-hit fix, so
//!   doubt keeps today's result): the pair where the legacy test would have stopped is returned
//!   unless the refined pair is strictly closer.
//! - `BREP_CS_SOLVE_RELATIVE_SINGULAR` (2c, intersect-fragment-12): `solve_three`'s bar
//!   `1e-14 * max(scale, 1)³` is absolute below derivative scale 1. On: below scale 1 the bar is
//!   `max(1e-14 scale³, MIN_POSITIVE)` as well (the `min` form; unchanged at scale >= 1). Where the
//!   legacy bar would have taken the 1-D projection step, the Newton step is taken only when its
//!   residual is strictly smaller than that step's.
//! - `BREP_SSI_OPENING_STEP` (2b, intersect-fragment-02): `march_steps` opens at `diagonal / 100`
//!   and refuses steps below `max(100 tol, 1e-6 diagonal)`, so on a pair smaller than about
//!   `1e4 tol` across the loop never takes a step and every start is dropped as a single point
//!   (two 0.2 mm patches at 1e-7 lose their whole section). `=check` counts each such opening by
//!   cause, and each single-point drop. On: [`with_lifted_opening`] opens at the minimum step when
//!   the ceiling allows it, at the trace entry of both tracers (the SSI and the tangent-contact
//!   one), where the legacy opening is still known for the fallback.
//!
//! `=check` on 2a and 2c keeps today's answer and prints one `relative_floor check site=<site>`
//! line per solve where the relative test disagrees with the legacy bar. [`census`] counts them.
use std::sync::atomic::{AtomicUsize, Ordering};

use crate::env_read::Mode;
use crate::tolerance::singular_2x2;

/// The 2a switch's name.
#[allow(dead_code)]
pub(crate) const CC_NEWTON: &str = "BREP_CC_NEWTON_RELATIVE_SINGULAR";
/// The 2c switch's name.
#[allow(dead_code)]
pub(crate) const CS_SOLVE: &str = "BREP_CS_SOLVE_RELATIVE_SINGULAR";
/// The 2b switch's name.
#[allow(dead_code)]
pub(crate) const OPENING: &str = "BREP_SSI_OPENING_STEP";


thread_local! {
    static FORCED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// While alive, the four re-routing switches read off on this thread (nesting counts).
#[must_use = "the forcing ends when the guard drops"]
pub struct ForcedLegacy;

/// Forces the four re-routing switches off on this thread until the guard drops.
pub fn force_legacy() -> ForcedLegacy {
    FORCED.with(|depth| depth.set(depth.get() + 1));
    ForcedLegacy
}

impl Drop for ForcedLegacy {
    fn drop(&mut self) {
        FORCED.with(|depth| depth.set(depth.get().saturating_sub(1)));
    }
}

/// True while [`force_legacy`] holds on this thread, or a shared rerun
/// ([`crate::tolerance::legacy_forced`]) runs on it: the four switches read off then.
pub fn legacy_forced() -> bool {
    FORCED.with(std::cell::Cell::get) > 0 || crate::tolerance::legacy_forced()
}

/// This thread's own forcing (not the shared flag), to hand to a pool job: read once, before spawning.
pub fn forced_state() -> bool {
    FORCED.with(std::cell::Cell::get) > 0
}

/// Runs `job` with exactly `state` (a caller's [`forced_state`]) in place of the running
/// thread's own forcing, and puts the thread's own back after: a pool thread that waits runs
/// other callers' jobs, which must not inherit the forcing nor lose their own.
pub fn with_forced_state<R>(state: bool, job: impl FnOnce() -> R) -> R {
    struct Restore(usize);
    impl Drop for Restore {
        fn drop(&mut self) {
            FORCED.with(|depth| depth.set(self.0));
        }
    }
    let _restore = Restore(FORCED.with(|depth| depth.replace(usize::from(state))));
    job()
}

/// The 2a mode (`BREP_CC_NEWTON_RELATIVE_SINGULAR`, default off).
pub(crate) fn cc_newton_mode() -> Mode {
    if legacy_forced() {
        return Mode::Off;
    }
    crate::mode_switch!("BREP_CC_NEWTON_RELATIVE_SINGULAR", false)
}

/// The 2c mode (`BREP_CS_SOLVE_RELATIVE_SINGULAR`, default off).
pub(crate) fn cs_solve_mode() -> Mode {
    if legacy_forced() {
        return Mode::Off;
    }
    crate::mode_switch!("BREP_CS_SOLVE_RELATIVE_SINGULAR", false)
}

/// The 2b mode (`BREP_SSI_OPENING_STEP`, default off).
pub(crate) fn opening_mode() -> Mode {
    if legacy_forced() {
        return Mode::Off;
    }
    crate::mode_switch!("BREP_SSI_OPENING_STEP", false)
}

/// Whether an operation-level legacy rerun is worth making: one of the four re-routing
/// switches is on. `=check` never changes an answer, so it does not engage.
/// Reads false while a rerun is forcing the legacy arms.
pub fn engaged() -> bool {
    cc_newton_mode() == Mode::On
        || cs_solve_mode() == Mode::On
        || opening_mode() == Mode::On
        || crate::projection::newton_det_mode() == Mode::On
}

#[derive(Clone, Copy)]
enum Site {
    /// 2a: the relative test stepped where the legacy bar stopped.
    CcNewton,
    /// 2c: the relative bar solved where the legacy bar took the 1-D step.
    CsSolve,
    /// 2b: opening step below the minimum, the first step below it (the ceiling at or above it).
    OpeningInitial,
    /// 2b: opening step below the minimum because the ceiling is below it.
    OpeningCeiling,
    /// 2b: a start whose trace kept fewer than two points and was dropped.
    SinglePointDrop,
    /// 2b on: a trace opened at the minimum step.
    OpeningLifted,
    /// 2b on: the lifted trace failed and the legacy opening was traced instead.
    OpeningFallback,
}

const SITES: [Site; 7] = [
    Site::CcNewton,
    Site::CsSolve,
    Site::OpeningInitial,
    Site::OpeningCeiling,
    Site::SinglePointDrop,
    Site::OpeningLifted,
    Site::OpeningFallback,
];

impl Site {
    fn name(self) -> &'static str {
        match self {
            Site::CcNewton => "cc_newton",
            Site::CsSolve => "cs_solve",
            Site::OpeningInitial => "ssi_opening_below_minimum",
            Site::OpeningCeiling => "ssi_ceiling_below_minimum",
            Site::SinglePointDrop => "ssi_single_point_drop",
            Site::OpeningLifted => "ssi_opening_lifted",
            Site::OpeningFallback => "ssi_opening_fallback",
        }
    }
}

static FIRES: [AtomicUsize; 7] = [const { AtomicUsize::new(0) }; 7];

/// How many times each site fired in this process (any mode but off).
pub fn census() -> Vec<(&'static str, usize)> {
    SITES.iter().map(|site| (site.name(), FIRES[*site as usize].load(Ordering::Relaxed))).collect()
}

fn record(mode: Mode, site: Site, detail: std::fmt::Arguments<'_>) {
    FIRES[site as usize].fetch_add(1, Ordering::Relaxed);
    if mode == Mode::Check {
        eprintln!("relative_floor check site={} {detail}", site.name());
    } else if crate::profile::profile_enabled() {
        crate::profile_line!("relative_floor on site={} {detail}", site.name());
    }
}

/// 2a: whether `newton_closest_pair` treats its Jacobian as singular. Off: the legacy
/// `|det| <= epsilon`. On: that and [`singular_2x2`]. Check: the legacy answer, with the
/// disagreement recorded. A disagreement is recorded in on mode too.
pub(crate) fn cc_singular(mode: Mode, epsilon: f64, det: f64, j: [f64; 4]) -> bool {
    let legacy = det.abs() <= epsilon;
    if mode == Mode::Off || !legacy {
        return legacy;
    }
    if singular_2x2(det, j[0], j[1], j[2], j[3]) {
        return true;
    }
    record(mode, Site::CcNewton, format_args!("det={det:.3e} j00={:.3e} j11={:.3e}", j[0], j[3]));
    mode != Mode::On
}

/// 2a fallback: the refined pair only when its gap is strictly smaller than the gap at the pair
/// where the legacy test stopped (that pair is today's answer); NaN keeps today's.
pub(crate) fn closer_pair(
    first: &crate::NurbsCurve,
    second: &crate::NurbsCurve,
    legacy: [f64; 2],
    refined: [f64; 2],
) -> Result<[f64; 2], String> {
    let gap = |[s, t]: [f64; 2]| -> Result<f64, String> { Ok(first.evaluate(s)?.sub(second.evaluate(t)?).length()) };
    Ok(if gap(refined)? < gap(legacy)? { refined } else { legacy })
}

/// 2c: whether `solve_three`'s determinant is singular. `scale` is the sum of the matrix's
/// absolute entries. Returns `(singular, legacy_singular)`: on mode can solve a system the legacy
/// bar calls singular, and the caller then compares the two steps.
pub(crate) fn cs_singular(mode: Mode, det: f64, scale: f64) -> (bool, bool) {
    let legacy = det.abs() <= 1e-14 * scale.max(1.0).powi(3);
    if mode == Mode::Off || !legacy || !(scale < 1.0) {
        return (legacy, legacy);
    }
    let relative = det.abs() <= (1e-14 * scale.powi(3)).max(f64::MIN_POSITIVE);
    if relative {
        return (true, true);
    }
    record(mode, Site::CsSolve, format_args!("det={det:.3e} scale={scale:.3e}"));
    (mode != Mode::On, true)
}

/// 2b step 0: a trace's opening step after the first-step ceiling. Records when it is below the
/// minimum step, by cause; changes nothing.
pub(crate) fn note_opening(mode: Mode, step_size: f64, minimum_step: f64, maximum_step: f64) {
    if mode == Mode::Off || step_size >= minimum_step {
        return;
    }
    let site = if maximum_step < minimum_step { Site::OpeningCeiling } else { Site::OpeningInitial };
    record(mode, site, format_args!("step={step_size:.3e} minimum={minimum_step:.3e} maximum={maximum_step:.3e}"));
}

/// 2b on: a trace whose opening step (after the caller's ceiling) is below the minimum step while
/// the ceiling is at or above it opens at the minimum step instead (the legacy loop never runs a
/// step, and the start is dropped as a single point). Fallback: if the lifted trace fails, the
/// legacy opening is traced and its result returned unchanged, so this never adds a refusal.
/// Off and check trace once with the caller's opening.
pub(crate) fn with_lifted_opening<T>(
    initial_step: f64,
    minimum_step: f64,
    maximum_step: f64,
    mut trace: impl FnMut(f64) -> Result<T, String>,
) -> Result<T, String> {
    let lift = initial_step.min(maximum_step) < minimum_step && minimum_step <= maximum_step;
    if lift && opening_mode() == Mode::On {
        match trace(minimum_step) {
            Ok(traced) => {
                FIRES[Site::OpeningLifted as usize].fetch_add(1, Ordering::Relaxed);
                return Ok(traced);
            }
            Err(error) => {
                record(Mode::On, Site::OpeningFallback, format_args!("error={error}"));
            }
        }
    }
    trace(initial_step)
}

/// 2b step 0: a start whose trace kept fewer than two points (dropped silently today).
pub(crate) fn note_single_point_drop(mode: Mode, points: usize) {
    if mode == Mode::Off {
        return;
    }
    record(mode, Site::SinglePointDrop, format_args!("points={points}"));
}

