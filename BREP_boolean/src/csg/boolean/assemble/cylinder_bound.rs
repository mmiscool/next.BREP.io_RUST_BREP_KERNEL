//! The self-read on an analytic cylinder uses the global foot. The
//! radial projection, clamped to the two ends, gives that same foot
//! without recovering its rational angle and evaluating a second
//! surface point at every station. Only use it to prove a clean trim.
use super::*;
use crate::{AnalyticSurface, NurbsSurface};

pub(super) fn tracking(
    s: &NurbsSurface,
    evaluate: &dyn Fn(f64) -> Result<Vec3, String>,
    trim: &NurbsCurve,
    probes: &[f64],
    offer: f64,
) -> Option<f64> {
    let AnalyticSurface::RuledRevolution {
        frame,
        rho0,
        rho1,
        height,
    } = s.analytic()?
    else {
        return None;
    };
    let (r, h) = (*rho0, *height);
    let scale = r + h.abs();
    if !(rho0 == rho1 && r > 1e-5 * scale && h.abs() > 1e-5 * scale && !probes.is_empty()) {
        return None;
    }
    let pad = super::analytic_bound::padding(s, frame.origin, scale, offer, || {
        let start = frame.x_axis.scale(r);
        let line = crate::make_line(start, start.add(frame.axis.scale(h))).ok()?;
        crate::make_revolution(Vec3::default(), frame.axis, &line, std::f64::consts::TAU).ok()
    })?;
    let mut bound = 0.0_f64;
    for &t in probes {
        let p = evaluate(t).ok()?;
        let q = p.sub(frame.origin);
        let z = q.dot(frame.axis);
        let radial = q.sub(frame.axis.scale(z));
        let rho = radial.length();
        if !(rho > 0.5 * r && q.length() <= 2. * scale) {
            return None;
        }
        let foot = frame
            .axis
            .scale((z / h).clamp(0., 1.) * h)
            .add(radial.scale(r / rho));
        let uv = trim.evaluate(t).ok()?;
        let image = s.evaluate_extended(uv.x, uv.y).ok()?;
        let distance = image.sub(frame.origin).sub(foot).length() + pad;
        if !(distance <= offer) {
            return None;
        }
        bound = bound.max(distance);
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("cylinder bound: probes={}", probes.len());
    }
    Some(bound)
}

