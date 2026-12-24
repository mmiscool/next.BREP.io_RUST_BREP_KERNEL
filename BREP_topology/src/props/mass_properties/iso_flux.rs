//! Scalar integrals over a single isoparametric rectangle on a canonical
//! surface of revolution. Coordinates are relative to the shell reference.
//!
//! The scalar, eager and shell readers use the same pair so a cache hit
//! cannot change the result. The nine moment integrals keep their existing
//! quadrature. The centroid uses those moments divided by the new volume.
use super::{FaceRecord, Vec3};
use brep_geometry::analytic_surface::{AnalyticSurface, RevolutionFrame};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, TAU};

#[derive(Clone, Copy)]
enum Profile {
    Line(f64, f64, f64),
    Circle(f64, f64),
}

const CIRCLE: [(f64, f64); 9] = [
    (1., 0.),
    (1., 1.),
    (0., 1.),
    (-1., 1.),
    (-1., 0.),
    (-1., -1.),
    (0., -1.),
    (1., -1.),
    (1., 0.),
];
fn weight(i: usize) -> f64 {
    if i % 2 == 0 {
        1.
    } else {
        FRAC_1_SQRT_2
    }
}
fn knots(k: &[f64], spans: usize) -> bool {
    k.len() == 2 * spans + 4
        && k.iter()
            .enumerate()
            .all(|(i, &t)| t == (i.saturating_sub(1) / 2).min(spans) as f64 / spans as f64)
}

// Recognition alone allows residuals. Also verify the exact knot layout,
// relative weights and every pole against the carrier used in the integral.
fn chart(face: &FaceRecord) -> Option<(&RevolutionFrame, Profile)> {
    let s = &face.surface;
    if s.degree_u != 2 || s.control_points.len() != 9 || !knots(&s.knots_u, 4) {
        return None;
    }
    let (frame, profile, n, scale) = match *s.analytic()? {
        AnalyticSurface::RuledRevolution {
            ref frame,
            rho0,
            rho1,
            height,
        } if s.degree_v == 1
            && s.knots_v == [0., 0., 1., 1.]
            && rho0 >= 0.
            && rho1 >= 0.
            && height != 0. =>
        {
            (
                frame,
                Profile::Line(rho0, rho1, height),
                2,
                height.abs().min(rho0.max(rho1)),
            )
        }
        AnalyticSurface::Sphere { ref frame, radius }
            if s.degree_v == 2 && knots(&s.knots_v, 2) =>
        {
            (frame, Profile::Circle(0., radius), 5, radius)
        }
        AnalyticSurface::Torus {
            ref frame,
            major_radius,
            minor_radius,
        } if s.degree_v == 2 && knots(&s.knots_v, 4) => (
            frame,
            Profile::Circle(major_radius, minor_radius),
            9,
            // Horn and spindle tori lack a strictly positive inner radius.
            minor_radius.min(major_radius - minor_radius),
        ),
        _ => return None,
    };
    if !(scale > 0. && scale.is_finite()) {
        return None;
    }
    let (x, y, z) = (frame.x_axis, frame.y_axis, frame.axis);
    let eps = 64. * f64::EPSILON;
    if !([x, y, z].iter().all(|v| (v.length() - 1.).abs() <= eps)
        && x.dot(y).abs() <= eps
        && x.dot(z).abs() <= eps
        && y.dot(z).abs() <= eps
        && x.cross(y).dot(z) > 0.)
    {
        return None;
    }
    let round = 128. * f64::EPSILON;
    for (i, row) in s.control_points.iter().enumerate() {
        if row.len() != n {
            return None;
        }
        let e = frame
            .x_axis
            .scale(CIRCLE[i].0)
            .add(frame.y_axis.scale(CIRCLE[i].1));
        for (j, p) in row.iter().enumerate() {
            let (rho, z) = match profile {
                Profile::Line(a, b, h) => {
                    if j == 0 {
                        (a, 0.)
                    } else {
                        (b, h)
                    }
                }
                Profile::Circle(major, r) => {
                    let (c, s) = CIRCLE[j];
                    if n == 5 {
                        (r * s, -r * c)
                    } else {
                        (major + r * c, r * s)
                    }
                }
            };
            let expected = frame.origin.add(e.scale(rho)).add(frame.axis.scale(z));
            let w = if n == 2 {
                weight(i)
            } else {
                weight(i) * weight(j)
            };
            if !((p.w - w).abs() <= round * w
                && p.point().ok()?.sub(expected).length() <= round * scale)
            {
                return None;
            }
        }
    }
    Some((frame, profile))
}

// Each rational quadratic quarter-turn has a nonuniform angle map.
fn angle(t: f64, spans: usize) -> f64 {
    let q = t * spans as f64;
    let f = q.fract();
    q.floor() * FRAC_PI_2 + 2. * (f * FRAC_1_SQRT_2).atan2((1. - f) + f * FRAC_1_SQRT_2)
}

pub(super) fn scalars(face: &FaceRecord, reference: Vec3) -> Option<(f64, f64)> {
    if !crate::switch!("BREP_MASS_ISO_FLUX", true) {
        return None;
    }
    read(face, reference)
}

fn read(face: &FaceRecord, reference: Vec3) -> Option<(f64, f64)> {
    let (frame, profile) = chart(face)?;
    // A very narrow exact trim can fail the relative roundoff budget.
    // Only the forward case has an existing exact winding proof.
    let [u0, u1, v0, v1] = match super::polygons::iso_rectangle_trim_roundoff(face).ok()? {
        Some(rect) => rect,
        None if face.same_sense => super::polygons::iso_rectangle_trim(face).ok()??,
        None => return None,
    };
    if !(0. <= u0 && u0 < u1 && u1 <= 1. && 0. <= v0 && v0 < v1 && v1 <= 1.) {
        return None;
    }
    let a = angle(u0, 4);
    let b = angle(u1, 4);
    let span = b - a;
    let average = if u0 == 0. && u1 == 1. {
        Vec3::default()
    } else {
        let mid = 0.5 * (a + b);
        frame
            .x_axis
            .scale(mid.cos())
            .add(frame.y_axis.scale(mid.sin()))
            .scale(2. * (span * 0.5).sin() / span)
    };
    let d = frame.origin.sub(reference);
    // For meridian (rho,z) the oriented element is rho*(z' e - rho' axis).
    // Store the integrals of each component before integrating azimuth.
    let (area, radial, axial, local) = match profile {
        Profile::Line(r0, r1, h) => {
            let slope = r1 - r0;
            let moment = (v1 - v0) * (r0 + slope * (0.5 * (v0 + v1)));
            (
                moment * h.hypot(slope),
                moment * h,
                -moment * slope,
                moment * h * r0,
            )
        }
        Profile::Circle(major, r) => {
            let sphere = major == 0.;
            let phi = |v| {
                if sphere {
                    angle(v, 2) - FRAC_PI_2
                } else {
                    angle(v, 4)
                }
            };
            let (lo, hi) = (phi(v0), phi(v1));
            let full = !sphere && v0 == 0. && v1 == 1.;
            let length = if full { TAU } else { hi - lo };
            let mid = (lo + hi) * 0.5;
            let chord = if full { 0. } else { 2. * (length * 0.5).sin() };
            let cos = mid.cos() * chord;
            let sin = mid.sin() * chord;
            let double = if full { 0. } else { 0.5 * length.sin() };
            let cos2 = 0.5 * length + double * (2. * mid).cos();
            let cs = double * (2. * mid).sin();
            let area = r * (major * length + r * cos);
            let radial = r * (major * cos + r * cos2);
            let axial = r * (major * sin + r * cs);
            (area, radial, axial, r * area + major * radial)
        }
    };
    let sense = if face.same_sense { 1. } else { -1. };
    let volume = sense * span * (local + radial * d.dot(average) + axial * d.dot(frame.axis)) / 3.;
    let area = span * area;
    (area > 0. && area.is_finite() && volume.is_finite()).then_some((area, volume))
}

