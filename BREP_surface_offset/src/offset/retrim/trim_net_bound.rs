//! An analytic section is computed on an ideal primitive. Recognition may
//! accept a stored rational net a little off that primitive, for example
//! after translating to a distant work frame and back. On a failed trim fit,
//! account for this *measured* discrepancy independently of the fit budget.
use crate::{AnalyticSurface, NurbsCurve, NurbsSurface, Vec3};
use std::f64::consts::{FRAC_PI_2, TAU};

fn ideal(surface: &NurbsSurface) -> Option<NurbsSurface> {
    let (f, meridian) = match surface.analytic()? {
        AnalyticSurface::Sphere { frame: f, radius } => (
            f,
            crate::make_arc(f.origin, f.x_axis, f.axis, *radius, -FRAC_PI_2, FRAC_PI_2).ok()?,
        ),
        AnalyticSurface::RuledRevolution {
            frame: f,
            rho0,
            rho1,
            height,
        } if (rho0 - rho1).abs() < 1e-12 * rho0.abs() => {
            let p = f.origin.add(f.x_axis.scale(*rho0));
            (f, crate::make_line(p, p.add(f.axis.scale(*height))).ok()?)
        }
        _ => return None,
    };
    crate::make_revolution(f.origin, f.axis, &meridian, TAU).ok()
}

// Identical bases and identical positive weights give the same normalized
// rational coefficients at each parameter. The difference is a convex
// combination of the dehomogenized control differences.
fn gap(a: &NurbsSurface, b: &NurbsSurface) -> Option<f64> {
    if a.degree_u != b.degree_u
        || a.degree_v != b.degree_v
        || a.knots_u != b.knots_u
        || a.knots_v != b.knots_v
        || a.control_points.len() != b.control_points.len()
    {
        return None;
    }
    let mut worst = 0.0_f64;
    for (row, other) in a.control_points.iter().zip(&b.control_points) {
        if row.len() != other.len() {
            return None;
        }
        for (p, q) in row.iter().zip(other) {
            if !(p.w > 0.0 && p.w.is_finite() && p.w == q.w) {
                return None;
            }
            // Subtract before dividing by the common weight to avoid
            // cancellation of two large rounded Cartesian coordinates.
            let d = Vec3::new(p.x - q.x, p.y - q.y, p.z - q.z).length() / p.w;
            if !d.is_finite() {
                return None;
            }
            worst = worst.max(d);
        }
    }
    // Cover the subtraction, norm and division above.
    Some(worst * (1.0 + 16.0 * f64::EPSILON))
}

pub(super) fn retry(
    surface: &NurbsSurface,
    station: &dyn Fn(f64) -> Result<Vec3, String>,
    tolerance: f64,
    scale: f64,
) -> Option<NurbsCurve> {
    let canonical = ideal(surface)?;
    let delta = gap(surface, &canonical)?;
    // Restrict the additional error to a hundredth of the general
    // pcurve budget and one part in 10^10 of this body, whichever is tighter.
    let cap = (scale * 1e-10).min(0.01 * crate::pcurve::PCURVE_REFINEMENT_TOLERANCE);
    if !(scale.is_finite() && delta > 0. && delta <= cap) {
        return None;
    }
    let trim = crate::pcurve::analytic_station_pcurve(&canonical, station, tolerance).ok()?;

    // Identical wrapped directions allow the same period shifts. The
    // control bound does not extend to extrapolated parameters.
    let (cu, cv) = surface.closed_directions().ok()?;
    if (cu, cv) != canonical.closed_directions().ok()? {
        return None;
    }
    let [u0, u1] = surface.domain_u().ok()?;
    let [v0, v1] = surface.domain_v().ok()?;
    for p in &trim.control_points {
        let uv = p.point().ok()?;
        if !(p.w.is_finite()
            && p.w > 0.0
            && uv.x.is_finite()
            && uv.y.is_finite()
            && (cu || (u0..=u1).contains(&uv.x))
            && (cv || (v0..=v1).contains(&uv.y)))
        {
            return None;
        }
    }
    // Verify against the untouched net at both ends and three interior
    // Gauss points of each span, distinct from the fitter's four witnesses.
    for span in trim.knots.windows(2) {
        if span[0] >= span[1] {
            continue;
        }
        for f in [0., 0.1127016653792583, 0.5, 0.8872983346207417, 1.] {
            let t = span[0] + f * (span[1] - span[0]);
            let uv = trim.evaluate(t).ok()?;
            let residual = surface
                .evaluate_extended(uv.x, uv.y)
                .ok()?
                .sub(station(t).ok()?)
                .length();
            if !(residual <= tolerance + delta) {
                return None;
            }
        }
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("analytic trim net bound accepted delta={delta:e}");
    }
    Some(trim)
}
