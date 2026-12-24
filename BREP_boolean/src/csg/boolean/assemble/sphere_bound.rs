//! On a full sphere the analytic self-read projects along the radius,
//! converting azimuth and latitude to NURBS coordinates to evaluate the
//! foot. Bound its distance from the same trim image directly instead.
use crate::{AnalyticSurface, NurbsCurve, NurbsSurface, Vec3};

pub(super) fn tracking(
    mode: crate::env_read::Mode,
    s: &NurbsSurface,
    evaluate: &dyn Fn(f64) -> Result<Vec3, String>,
    trim: &NurbsCurve,
    probes: &[f64],
    offer: f64,
) -> Option<f64> {
    let bound = radial_bound(s, evaluate, trim, probes, offer)?;
    if mode == crate::env_read::Mode::Check {
        let read = crate::pcurve::common_station_read(s, evaluate, trim, trim, probes)
            .ok()
            .map(|((tracking, _), _)| tracking);
        eprintln!(
            "sphere bound check: bound={bound:e} read={read:?} offer={offer:e} agree={}",
            read.is_some_and(|v| v <= bound)
        );
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("sphere bound: probes={}", probes.len());
    }
    Some(bound)
}

fn radial_bound(
    s: &NurbsSurface,
    evaluate: &dyn Fn(f64) -> Result<Vec3, String>,
    trim: &NurbsCurve,
    probes: &[f64],
    offer: f64,
) -> Option<f64> {
    let AnalyticSurface::Sphere { frame, radius } = s.analytic()? else {
        return None;
    };
    let r = *radius;
    if probes.is_empty() {
        return None;
    }
    let pad = super::analytic_bound::padding(s, frame.origin, r, offer, || {
        crate::make_sphere_surface_framed(Vec3::default(), r, frame.axis, Some(frame.x_axis)).ok()
    })?;
    let mut bound = 0.0_f64;
    for &t in probes {
        let p = evaluate(t).ok()?;
        let q = p.sub(frame.origin);
        let d = q.length();
        if !(d > 0.5 * r && d < 2.0 * r) {
            return None;
        }
        let foot = q.scale(r / d);
        let uv = trim.evaluate(t).ok()?;
        let image = s.evaluate_extended(uv.x, uv.y).ok()?;
        let distance = image.sub(frame.origin).sub(foot).length() + pad;
        if !(distance <= offer) {
            return None;
        }
        bound = bound.max(distance);
    }
    Some(bound)
}

