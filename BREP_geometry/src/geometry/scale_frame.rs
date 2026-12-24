//! One vocabulary for size-aware tolerances.
//!
//! The audit found the same three mistakes at about 190 sites: the distance from the world
//! origin used as a part's size (`1 + |p|`, `max |coord|`), a whole-model extent used for a
//! local decision, and absolute floors placed next to size-relative bands. This module keeps
//! three quantities apart, and nothing else here mixes them:
//!
//! 1. **size**: the extent of the local geometry a decision is about ([`model_scale`],
//!    [`curve_model_scale`]). It is translation-invariant. Every acceptance band scales with it.
//! 2. **magnitude**: the largest |coordinate| the arithmetic touches, including what the input
//!    carried before a recentre (`carried_magnitude`). It enters **only** round-off terms
//!    `c·ε·M`, never as a stand-in for size.
//! 3. **feature**: the smallest length a decision must not swallow (a short edge, an offset
//!    distance, a wall). `feature_capped` keeps a floor below it.
//!
//! Every band built here is `min(cap, …)`-shaped, so it can only be tightened by its cap and
//! loosened by a round-off term, which is below the 1e-7 model tolerance on any finite part.
//! A measurement never certifies itself (per-entity tolerances, invariant I1): these helpers
//! size bands; they do not accept geometry.
//!
//! Every predicate is written so that a NaN input declines (returns the cautious answer):
//! `tilt_within` and `band`-style comparisons are false on NaN, `singular_2x2` is true on NaN.
//!
//! Nothing in the kernel calls this module when it lands; area packages consume it behind
//! their own switches.

use std::cell::Cell;
use std::sync::atomic::{AtomicUsize, Ordering};

use crate::tolerance::{curve_model_scale, model_scale, parametric_tolerance, FP_FLOOR};
use crate::{NurbsCurve, NurbsSurface, Vec3};

/// The ulp count [`ScaleFrame::band`] allows for round-off.
pub const BAND_ROUNDOFF_ULPS: f64 = 64.0;

/// The relative factor of [`singular_2x2`]: a determinant within 64 ε of the size of its
/// products is singular.
pub const SINGULAR_RELATIVE_ULPS: f64 = 64.0;

/// The ratio [`feature_capped`] keeps between a floor and the feature it must not swallow.
pub const FEATURE_FLOOR_RATIO: f64 = 16.0;

/// The size and coordinate magnitude of the geometry one decision is about.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScaleFrame {
    /// Extent of the local geometry (bounding-box diagonal), translation-invariant. Never 0,
    /// never NaN: degenerate input reads 1.0 as [`model_scale`] does.
    pub size: f64,
    /// Largest |coordinate| of the geometry. Used only for round-off terms. Never NaN, never
    /// negative.
    pub magnitude: f64,
}

fn finite_or(value: f64, fallback: f64) -> f64 {
    if value.is_finite() {
        value
    } else {
        fallback
    }
}

fn largest_coordinate(point: Vec3) -> f64 {
    let largest = point.x.abs().max(point.y.abs()).max(point.z.abs());
    finite_or(largest, 0.0)
}

impl ScaleFrame {
    /// A frame from a size and a magnitude, sanitised: a size that is not finite and positive
    /// reads 1.0, a magnitude that is not finite and non-negative reads 0.0.
    pub fn new(size: f64, magnitude: f64) -> Self {
        let size = if size.is_finite() && size > 0.0 { size } else { 1.0 };
        let magnitude = if magnitude.is_finite() && magnitude >= 0.0 { magnitude } else { 0.0 };
        Self { size, magnitude }
    }

    /// The frame of a point set: its [`model_scale`] and its largest |coordinate|.
    pub fn of_points(points: impl IntoIterator<Item = Vec3>) -> Self {
        let mut magnitude = 0.0_f64;
        let size = model_scale(points.into_iter().inspect(|point| {
            magnitude = magnitude.max(largest_coordinate(*point));
        }));
        Self::new(size, magnitude)
    }

    /// The frame of an axis-aligned box.
    pub fn of_aabb(low: Vec3, high: Vec3) -> Self {
        Self::of_points([low, high])
    }

    /// The frame of a curve over `[t0, t1]`: [`curve_model_scale`] for the size, and the
    /// largest |coordinate| of the samples and of the dehomogenised control points (the hull
    /// bounds the curve, so the magnitude is never under-read).
    pub fn of_curve(curve: &NurbsCurve, t0: f64, t1: f64) -> Result<Self, String> {
        let size = curve_model_scale(curve, t0, t1)?;
        let mut magnitude = 0.0_f64;
        for control in &curve.control_points {
            if let Ok(point) = control.point() {
                magnitude = magnitude.max(largest_coordinate(point));
            }
        }
        Ok(Self::new(size, magnitude))
    }

    /// The frame of a surface's control hull: the hull diagonal and its largest |coordinate|,
    /// both read from the dehomogenised control points. The hull contains the surface for
    /// positive weights, so the size is an upper bound of the surface's own extent.
    pub fn of_surface(surface: &NurbsSurface) -> Self {
        Self::of_points(
            surface
                .control_points
                .iter()
                .flatten()
                .filter_map(|control| control.point().ok()),
        )
    }

    /// `ulps · ε · max(magnitude, carried_magnitude())`: the round-off a computation at this
    /// frame's coordinates can carry. Non-decreasing in the magnitude.
    pub fn roundoff(&self, ulps: f64) -> f64 {
        ulps.abs() * f64::EPSILON * self.magnitude.max(carried_magnitude())
    }

    /// `min(cap, max(rel · size, roundoff(64)))`: a size-relative band that its cap can only
    /// tighten and round-off can only loosen. Translation-invariant while the round-off term is
    /// below `rel · size`.
    pub fn band(&self, rel: f64, cap: f64) -> f64 {
        cap.min((rel.abs() * self.size).max(self.roundoff(BAND_ROUNDOFF_ULPS)))
    }

    /// A spatial band as a parameter band on a carrier of speed `speed`
    /// ([`parametric_tolerance`]).
    pub fn uv(spatial: f64, speed: f64) -> f64 {
        parametric_tolerance(spatial, speed)
    }
}

/// `floor.min(feature / 16)`: an absolute floor kept below the feature it must not swallow.
/// Bit-identical to `floor` whenever the feature is at least 16 times the floor. A NaN feature
/// leaves the floor unchanged.
pub fn feature_capped(floor: f64, feature: f64) -> f64 {
    floor.min(feature.abs() / FEATURE_FLOOR_RATIO)
}

/// The sine of the angle between two directions, `|a × b| / (|a| |b|)`, read from the cross
/// product and never from `1 − cos` (which loses half the digits near zero). Sign-agnostic:
/// anti-parallel directions read 0. NaN for a zero or non-finite direction.
pub fn sine_between(a: Vec3, b: Vec3) -> f64 {
    let norms = a.length() * b.length();
    if !(norms > 0.0) || !norms.is_finite() {
        return f64::NAN;
    }
    a.cross(b).length() / norms
}

/// True when the positional error a tilt between `a` and `b` causes over `reach` is within
/// `band`: `sin(a, b) · reach <= band`. Parallel and anti-parallel directions both pass (every
/// analytic gate it replaces reads `|cos|`); use [`tilt_within_same_sense`] when the sense
/// matters. False on any NaN, so a doubtful pair declines.
pub fn tilt_within(a: Vec3, b: Vec3, reach: f64, band: f64) -> bool {
    sine_between(a, b) * reach.abs() <= band
}

/// [`tilt_within`] with `a · b > 0` also required.
pub fn tilt_within_same_sense(a: Vec3, b: Vec3, reach: f64, band: f64) -> bool {
    a.dot(b) > 0.0 && tilt_within(a, b, reach, band)
}

/// A relative singularity test for a 2×2 Jacobian `[[j00, j01], [j10, j11]]` with determinant
/// `det`: singular when `|det| <= 64 ε (|j00 j11| + |j01 j10|) + FP_FLOOR²`. The comparison is
/// in the determinant's own units (length⁴ against length⁴), so a small patch is not called
/// singular for being small; the absolute term keeps a zero Jacobian singular. True on NaN.
pub fn singular_2x2(det: f64, j00: f64, j01: f64, j10: f64, j11: f64) -> bool {
    let products = (j00 * j11).abs() + (j01 * j10).abs();
    let bar = SINGULAR_RELATIVE_ULPS * f64::EPSILON * products + FP_FLOOR * FP_FLOOR;
    !(det.abs() > bar)
}

thread_local! {
    /// The largest |coordinate| an operation's input had before an entry guard moved it.
    /// 0 when no guard is active on this thread.
    static CARRIED_MAGNITUDE: Cell<f64> = const { Cell::new(0.0) };
    /// Depth of [`legacy_rerun_on_refusal`] reruns active on this thread.
    static LEGACY_FORCED: Cell<u32> = const { Cell::new(0) };
}

/// The coordinate magnitude an entry guard carried on this thread, or 0.
///
/// It is an upper-bound round-off hint, read only by round-off terms. A reader on a worker
/// thread sees 0, which gives the legacy (tighter) band, never a looser one.
pub fn carried_magnitude() -> f64 {
    CARRIED_MAGNITUDE.with(Cell::get)
}

/// Restores the carried magnitude in force before [`carry_magnitude`] when dropped.
#[must_use = "the carried magnitude is restored when this guard drops"]
pub struct CarriedMagnitudeGuard {
    previous: f64,
}

impl Drop for CarriedMagnitudeGuard {
    fn drop(&mut self) {
        CARRIED_MAGNITUDE.with(|cell| cell.set(self.previous));
    }
}

/// Records `magnitude` as carried on this thread until the guard drops. A nested guard never
/// lowers what an outer guard carried; a value that is not finite and non-negative is ignored.
pub fn carry_magnitude(magnitude: f64) -> CarriedMagnitudeGuard {
    let previous = carried_magnitude();
    if magnitude.is_finite() && magnitude >= 0.0 {
        CARRIED_MAGNITUDE.with(|cell| cell.set(previous.max(magnitude)));
    }
    CarriedMagnitudeGuard { previous }
}

static LEGACY_RERUNS: AtomicUsize = AtomicUsize::new(0);

/// True while a [`legacy_rerun_on_refusal`] rerun is running on this thread: a re-routing
/// switch reads its off arm then.
pub fn legacy_forced() -> bool {
    LEGACY_FORCED.with(Cell::get) > 0
}

/// How many legacy reruns [`legacy_rerun_on_refusal`] has made in this process.
pub fn legacy_rerun_count() -> usize {
    LEGACY_RERUNS.load(Ordering::Relaxed)
}

struct ForceLegacy;

impl ForceLegacy {
    fn engage() -> Self {
        LEGACY_FORCED.with(|depth| depth.set(depth.get() + 1));
        ForceLegacy
    }
}

impl Drop for ForceLegacy {
    fn drop(&mut self) {
        LEGACY_FORCED.with(|depth| depth.set(depth.get().saturating_sub(1)));
    }
}

/// Runs `run`; when it refuses, `engaged` is true (a re-routing switch is on) and no rerun is
/// already in progress, runs it once more with [`legacy_forced`] true, returns that result, and
/// counts the rerun. A passing first run is returned untouched, so passing cases stay
/// bit-identical.
///
/// Only for refusal fixes. A wrong-answer fix must not be wrapped: the rerun would hand back
/// the answer the fix exists to stop.
pub fn legacy_rerun_on_refusal<T, E>(
    engaged: bool,
    site: &'static str,
    mut run: impl FnMut() -> Result<T, E>,
) -> Result<T, E> {
    let first = run();
    if first.is_ok() || !engaged || legacy_forced() {
        return first;
    }
    LEGACY_RERUNS.fetch_add(1, Ordering::Relaxed);
    crate::profile_line!("scale_frame.legacy_rerun site={site}");
    let _force = ForceLegacy::engage();
    run()
}

