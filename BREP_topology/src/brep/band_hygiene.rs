//! Far-from-origin and micro band hygiene in brep. Independent lines,
//! each behind its own default-off switch, so the train drops one without the others.
//!
//! - `BREP_POLE_NORMAL_LOCAL` (props-10): `pole_normal` keeps the round positions within
//!   `1e-6 * (1 + |pole|)` of the pole, about 1 unit at 1e6, so on a small sphere far out every
//!   position counts as the pole and the normals disagree. On: `1e-6 * scale + 64 eps |pole|`,
//!   `scale` the surface's control-hull diagonal floored at 1 (the legacy band for a unit surface
//!   at the origin). A normal the new band loses keeps the legacy answer.
//! - `BREP_CONE_APEX_RELATIVE` (props-12): a cone end narrower than 1e-7 is built as an apex.
//!   On: `1e-7 * min(1, height)`, so a cone 1 or more tall is unchanged and only a shorter one gets a
//!   proportionally smaller cut-off. The oracle is the input geometry (master, 2026-12-19): the
//!   frustum stands only if it builds, validates with no error and its measured volume matches
//!   the frustum's closed form `pi h / 3 (r1^2 + r1 r2 + r2^2)` within a relative 1e-6.
//!   Otherwise the apex cone (legacy) is returned. That is legitimate here: the switch changes
//!   only ends at or under 1e-7, the absolute model tolerance (`tolerance::DEFAULT_MODEL`). The
//!   legacy apex is not compared: where it differs from the closed form, legacy was the wrong answer.
//! - `BREP_CLASSIFY_PROBE_ULP` (props-04, probe offset only): the classifier's ray starts
//!   `1e-3 * band` inside the face; past about 8e6 that is under the coordinates' spacing and the
//!   start does not move. On: `max(1e-3 * band, 4 ulp(|foot|))`, identical below.
//!
//! props-03 (the 3D trim residual, `BREP_TRIM_RESIDUAL_SCALED`) is not here: its only caller
//! reads `None` and `Some(false)` alike (undecided), so the plan's rule (a new answer is used
//! only when it reads clear) leaves it nothing to change.
use crate::Vec3;
use std::sync::atomic::{AtomicUsize, Ordering};

static POLE_KEPT_LEGACY: AtomicUsize = AtomicUsize::new(0);
static POLE_LOCAL: AtomicUsize = AtomicUsize::new(0);
static APEX_RELATIVE: AtomicUsize = AtomicUsize::new(0);
static APEX_FELL_BACK: AtomicUsize = AtomicUsize::new(0);
static PROBE_ULP: AtomicUsize = AtomicUsize::new(0);

/// Fires so far: (pole normals the local band found, pole normals kept legacy after the local
/// band lost them, cones built as frusta under the relative cut-off, of those fallen back to the
/// apex, classifier probes moved to the ulp floor).
pub fn census() -> [usize; 5] {
    [&POLE_LOCAL, &POLE_KEPT_LEGACY, &APEX_RELATIVE, &APEX_FELL_BACK, &PROBE_ULP].map(|c| c.load(Ordering::Relaxed))
}

pub(crate) fn pole_normal_local_on() -> bool {
    switch!("BREP_POLE_NORMAL_LOCAL", true)
}

/// The legacy pole band.
pub(crate) fn legacy_pole_band(pole: Vec3) -> f64 {
    1e-6 * (1.0 + pole.length())
}

/// The local pole band for `surface`.
pub(crate) fn local_pole_band(surface: &crate::NurbsSurface, pole: Vec3) -> f64 {
    let scale = crate::spatial::Aabb::from_surface_controls(surface).map(|b| b.diagonal()).unwrap_or(1.0);
    let scale = if scale.is_finite() { scale.max(1.0) } else { 1.0 };
    1e-6 * scale + 64.0 * f64::EPSILON * pole.length()
}

/// The pole normal under the local band, or the legacy one when the local band loses it.
pub(crate) fn pole_normal(
    surface: &crate::NurbsSurface,
    read: impl Fn(&dyn Fn(Vec3) -> f64) -> Option<Vec3>,
) -> Option<Vec3> {
    if !pole_normal_local_on() {
        return read(&legacy_pole_band);
    }
    match read(&|pole| local_pole_band(surface, pole)) {
        Some(normal) => {
            POLE_LOCAL.fetch_add(1, Ordering::Relaxed);
            Some(normal)
        }
        None => {
            let legacy = read(&legacy_pole_band);
            if legacy.is_some() {
                POLE_KEPT_LEGACY.fetch_add(1, Ordering::Relaxed);
            }
            legacy
        }
    }
}

/// The legacy apex cut-off.
pub(crate) const APEX_CUTOFF: f64 = 1e-7;

/// The apex cut-off for a cone of `height`.
pub(crate) fn apex_cutoff(height: f64) -> f64 {
    if !switch!("BREP_CONE_APEX_RELATIVE", true) || !height.is_finite() || height <= 0.0 {
        return APEX_CUTOFF;
    }
    APEX_CUTOFF * height.min(1.0)
}

/// Builds with the relative cut-off when it differs for these radii, else (and on failure or a
/// volume that is not the frustum's) legacy.
pub(crate) fn cone_with_cutoff(
    radii: [f64; 2],
    height: f64,
    build: impl Fn(f64) -> Result<crate::BrepSolid, String>,
) -> Result<crate::BrepSolid, String> {
    let cutoff = apex_cutoff(height);
    let differs = radii.iter().any(|&r| r > cutoff && r <= APEX_CUTOFF);
    if !differs {
        return build(APEX_CUTOFF);
    }
    match build(cutoff) {
        Ok(built) if validates(&built) && frustum_volume_holds(&built, radii, height) => {
            APEX_RELATIVE.fetch_add(1, Ordering::Relaxed);
            Ok(built)
        }
        _ => {
            APEX_FELL_BACK.fetch_add(1, Ordering::Relaxed);
            build(APEX_CUTOFF)
        }
    }
}

/// Whether `solid`'s measured volume is the frustum's closed form within a relative 1e-6.
pub(crate) fn frustum_volume_holds(solid: &crate::BrepSolid, [r1, r2]: [f64; 2], height: f64) -> bool {
    let expected = std::f64::consts::PI * height / 3.0 * (r1 * r1 + r1 * r2 + r2 * r2);
    match crate::solid_mass_properties(solid) {
        Ok(props) => expected > 0.0 && (props.volume.abs() - expected).abs() <= 1e-6 * expected,
        Err(_) => false,
    }
}

/// Whether `solid` validates with no error-severity issue.
fn validates(solid: &crate::BrepSolid) -> bool {
    solid.validate().iter().all(|issue| issue.severity != "error")
}

/// The classifier's probe start offset from a foot.
pub(crate) fn probe_offset(band: f64, foot: Vec3) -> f64 {
    let legacy = 1e-3 * band;
    if !switch!("BREP_CLASSIFY_PROBE_ULP", true) {
        return legacy;
    }
    let size = foot.length();
    let ulp = if size.is_finite() && size > 0.0 { f64::from_bits(size.to_bits() + 1) - size } else { 0.0 };
    let floor = 4.0 * ulp;
    if floor > legacy {
        PROBE_ULP.fetch_add(1, Ordering::Relaxed);
        floor
    } else {
        legacy
    }
}

