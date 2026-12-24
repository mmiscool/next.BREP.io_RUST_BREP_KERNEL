//! A complete azimuth with an open meridian needs a signed tube angle.
//! The stored chart remains a Revolution for projection. Only the STEP
//! representation uses this equivalent portion of a ring torus.

use super::{
    AnalyticSurface, NurbsSurface, PartialConeTorus, PartialConeTorusKind, RevolutionFrame, Vec3,
};
use std::f64::consts::TAU;

pub(super) fn recognize(surface: &NurbsSurface) -> Option<PartialConeTorus> {
    let AnalyticSurface::Revolution {
        frame,
        generatrix,
        spans: 4,
        sweep,
    } = surface.analytic()?
    else {
        return None;
    };
    let eps = 64. * f64::EPSILON;
    if (*sweep - TAU).abs() > eps * TAU
        || generatrix.degree != 2
        || !matches!(generatrix.control_points.len(), 3 | 5 | 7 | 9)
        || generatrix.domain().ok()? != [0., 1.]
    {
        return None;
    }
    // Work at the first ring's centre. Three meridian points nominate a
    // circle. It must reconstruct every pole and weight, including the
    // off-curve poles between the ends of each rational quadratic span.
    let axis = frame.axis;
    let x = frame.y_axis.cross(axis).normalized().ok()?;
    let meridian = |t| {
        let p = generatrix.evaluate(t).ok()?.sub(frame.origin);
        Some([p.dot(x), p.dot(axis)])
    };
    let [a, b, c] = [meridian(0.)?, meridian(0.5)?, meridian(1.)?];
    let local = |p: [f64; 2]| [p[0] - a[0], p[1] - a[1]];
    let [dr, dz] = brep_geometry::circumcenter_2d([0., 0.], local(b), local(c))?;
    let major = a[0] + dr;
    let height = a[1] + dz;
    let minor = dr.hypot(dz);
    let mut magnitude = 0.0f64;
    for pole in surface.control_points.iter().flatten() {
        let p = pole.point().ok()?;
        magnitude = magnitude.max(p.x.abs()).max(p.y.abs()).max(p.z.abs());
    }
    let band = eps * magnitude;
    if !(minor > band && major - minor > band) {
        return None;
    }
    let start = (-dz).atan2(-dr);
    let [u, v] = local(b);
    let [s, t] = local(c);
    let sign = (u * t - v * s).signum();
    // The middle weight retains angular precision far from the origin.
    let poles = &generatrix.control_points;
    let weight = poles[1].w / poles[0].w;
    if !(weight > eps && weight < 1.) {
        return None;
    }
    let half_span = weight.acos();
    let turn = (poles.len() - 1) as f64 * half_span;
    if !(turn > eps && turn < TAU - eps) {
        return None;
    }
    // A fillet can store more than a quadrant in one span. Reproduce
    // its span count explicitly. The tangent intersection lies on the
    // bisector at distance minor / cos(half_span) from the centre.
    let spans = (poles.len() - 1) / 2;
    let mut knots = vec![0.; 3];
    for i in 1..spans {
        knots.extend([i as f64 / spans as f64; 2]);
    }
    knots.extend([1.; 3]);
    let profile: Vec<_> = (0..poles.len())
        .map(|i| {
            let (sin, cos) = (start + sign * i as f64 * half_span).sin_cos();
            let w = if i % 2 == 0 { 1. } else { weight };
            let rho = major + minor * cos / w;
            let z = height + minor * sin / w;
            (rho, z, w)
        })
        .collect();
    // Check the tensor product directly. Reusing the solid builder's
    // near-axis snap here could reproduce a collapsed off-curve control
    // instead of proving the exact torus.
    let circle = crate::make_arc(Vec3::ZERO, x, axis.cross(x), 1., 0., TAU).ok()?;
    if surface.degree_u != 2
        || surface.degree_v != 2
        || surface.knots_u != circle.knots
        || surface.knots_v != knots
        || surface.control_points.len() != circle.control_points.len()
    {
        return None;
    }
    for (row, azimuth) in surface.control_points.iter().zip(&circle.control_points) {
        if row.len() != profile.len() {
            return None;
        }
        let radial = azimuth.point().ok()?;
        for (p, &(rho, z, w)) in row.iter().zip(&profile) {
            let expected = radial.scale(rho).add(axis.scale(z));
            let delta = p.point().ok()?.sub(frame.origin).sub(expected);
            if !((p.w - azimuth.w * w).abs() <= eps && delta.length() <= band) {
                return None;
            }
        }
    }
    Some(PartialConeTorus {
        frame: RevolutionFrame {
            origin: frame.origin.add(axis.scale(height)),
            axis,
            x_axis: x,
            y_axis: axis.cross(x),
        },
        angular_is_u: true,
        sweep: TAU,
        kind: PartialConeTorusKind::Torus {
            major,
            minor,
            meridian_start: start,
            meridian_sweep: turn * sign,
        },
    })
}

