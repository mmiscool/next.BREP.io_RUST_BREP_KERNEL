//! Pcurve station bands and the affine inversion's determinant.
//!
//! 4a, `BREP_PCURVE_STATION_SCALE` (geom-b-01), step 0 only: the projected fit keeps a station
//! within `1e-4 (1 + |curve(mid)|)` of the surface and an end within `1e-3 (1 + |curve(mid)|)`,
//! bands that grow with the distance from the world origin, not with the edge. `=check` (and `=1`
//! until step 0 shows a fire on real paths) counts stations and ends the legacy band keeps that a
//! band from the edge's own extent (`max(1e-4, 1e-4 extent)`, `max(1e-3, 1e-3 extent)`, each
//! capped at the legacy value) would drop. Nothing changes. (The plan's fallback, a refit with the
//! legacy bands whenever the extent bands drop a station, would return the loose fit the fix is
//! for; the On rule waits for the census and an owner decision.)
//!
//! 4c, `BREP_PCURVE_AFFINE_RELATIVE_DET` (geom-b-10, default on): an affine carrier whose
//! `|du|² |dv|² - (du · dv)²` is below `1e-18`, a bar on a length⁴ quantity, is called singular,
//! so the whole-curve fit on a plane below about 3e-5 across refuses ("singular affine
//! parameterization"). On: singular only when that bar and `1e-18 |du|² |dv|²` agree (a sine
//! below 1e-9; the `min` form, so ordinary and large planes read as today), and a carrier that is
//! still singular falls through to the sampled lane instead of refusing.
use std::sync::atomic::{AtomicUsize, Ordering};

use crate::env_read::Mode;
use crate::NurbsCurve;

/// The 4c switch's name.
#[allow(dead_code)]
pub(crate) const AFFINE_DET: &str = "BREP_PCURVE_AFFINE_RELATIVE_DET";
/// The 4a switch's name.
#[allow(dead_code)]
pub(crate) const STATION_SCALE: &str = "BREP_PCURVE_STATION_SCALE";

/// `BREP_PCURVE_AFFINE_RELATIVE_DET` (default on).
pub(crate) fn affine_relative_det_on() -> bool {
    crate::switch!("BREP_PCURVE_AFFINE_RELATIVE_DET", true)
}

/// The 4a census mode (`BREP_PCURVE_STATION_SCALE`, default off; counts only).
pub(crate) fn station_scale_mode() -> Mode {
    crate::mode_switch!("BREP_PCURVE_STATION_SCALE", false)
}

/// 4c: whether the affine inversion is singular. Off: `determinant <= 1e-18`.
pub(crate) fn affine_singular(on: bool, determinant: f64, uu: f64, vv: f64) -> bool {
    let legacy = determinant.abs() <= 1e-18;
    if !on || !legacy {
        return legacy;
    }
    let singular = !(determinant.abs() > 1e-18 * uu * vv);
    if !singular {
        AFFINE_RESCUES.fetch_add(1, Ordering::Relaxed);
        if crate::profile::profile_enabled() {
            crate::profile_line!("pcurve_scale on site=affine_relative_det det={determinant:.3e} uu={uu:.3e} vv={vv:.3e}");
        }
    }
    singular
}

static AFFINE_RESCUES: AtomicUsize = AtomicUsize::new(0);
static STATION_DISAGREE: AtomicUsize = AtomicUsize::new(0);
static END_DISAGREE: AtomicUsize = AtomicUsize::new(0);

/// (affine inversions the relative determinant admitted, stations and ends the extent bands would
/// drop) in this process.
pub fn census() -> Vec<(&'static str, usize)> {
    vec![
        ("affine_relative_det", AFFINE_RESCUES.load(Ordering::Relaxed)),
        ("station_scale_disagree", STATION_DISAGREE.load(Ordering::Relaxed)),
        ("endpoint_scale_disagree", END_DISAGREE.load(Ordering::Relaxed)),
    ]
}

/// 4a: the extent bands `(drop, endpoint)` of the edge on `[t0, t1]`, each capped at its legacy
/// band; `None` with the census off.
pub(crate) fn extent_bands(
    mode: Mode,
    curve: &NurbsCurve,
    t0: f64,
    t1: f64,
    legacy_drop: f64,
    legacy_endpoint: f64,
) -> Option<(f64, f64)> {
    if mode == Mode::Off {
        return None;
    }
    let extent = crate::tolerance::curve_model_scale(curve, t0, t1).ok()?;
    Some(((1e-4 * extent).max(1e-4).min(legacy_drop), (1e-3 * extent).max(1e-3).min(legacy_endpoint)))
}

/// 4a: counts a station the legacy bands keep and the extent bands would not.
pub(crate) fn note_station(bands: Option<(f64, f64)>, end: bool, distance: f64, legacy_drop: f64, legacy_endpoint: f64) {
    let Some((drop, endpoint)) = bands else { return };
    let (legacy, extent, counter) = if end {
        (legacy_endpoint, endpoint, &END_DISAGREE)
    } else {
        (legacy_drop, drop, &STATION_DISAGREE)
    };
    if distance <= legacy && distance > extent {
        counter.fetch_add(1, Ordering::Relaxed);
        // Census only: the line is printed under the check mode's `=check` or BREP_PROFILE.
        if station_scale_mode() == Mode::Check || crate::profile::profile_enabled() {
        eprintln!(
            "pcurve_scale check site={} distance={distance:.3e} legacy={legacy:.3e} extent={extent:.3e}",
            if end { "endpoint_scale_disagree" } else { "station_scale_disagree" }
        );
        }
    }
}

