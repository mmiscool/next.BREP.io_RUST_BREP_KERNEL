//! Rigid discs on a straight spine. Cubic interpolation of the rotation
//! contracts the disc between stations even with an exactly straight path.
//! Carry the original semicircles using the bounded Hermite motion instead.
use super::*;
use crate::env_read::Mode;

// Recognize two canonical rational semicircles by every pole and weight,
// not just by points on the boundary. A noncanonical input stays on its
// normal route. Require a single clamped, forward straight Bezier spine.
fn dimensions(profile: &[NurbsCurve], path: &NurbsCurve) -> Option<(f64, f64)> {
    let [a, b] = profile else { return None };
    let n = path.degree + 1;
    if n < 2
        || path.control_points.len() != n
        || path.knots.len() != 2 * n
        || !path.knots[..n].iter().all(|k| *k == 0.)
        || !path.knots[n..].iter().all(|k| *k == 1.)
    {
        return None;
    }
    let start = path.evaluate(0.).ok()?;
    let delta = path.evaluate(1.).ok()?.sub(start);
    let normal = delta.normalized().ok()?;
    let length = delta.length();
    let mut previous = f64::NEG_INFINITY;
    for cp in &path.control_points {
        let d = cp.point().ok()?.sub(start);
        let z = d.dot(normal);
        if !(cp.w == 1.
            && z > previous
            && d.sub(normal.scale(z)).length() <= 128. * f64::EPSILON * length)
        {
            return None;
        }
        previous = z;
    }
    let x = a.evaluate(0.).ok()?;
    let y = a.evaluate(1.).ok()?;
    let u = x.sub(y).scale(0.5);
    let center = y.add(u);
    let radius = u.length();
    let v = a.evaluate(0.5).ok()?.sub(center);
    let band = 256. * f64::EPSILON * radius;
    if !(radius > 0.
        && center.sub(start).dot(normal).abs() <= band
        && u.dot(normal).abs() <= band
        && v.dot(normal).abs() <= band
        && (v.length() - radius).abs() <= band
        && u.dot(v).abs() <= radius * band)
    {
        return None;
    }
    let poles = [u, u.add(v), v, v.sub(u), u.scale(-1.)];
    for (half, sign) in [(a, 1.), (b, -1.)] {
        if half.degree != 2
            || half.knots != [0., 0., 0., 0.5, 0.5, 1., 1., 1.]
            || half.control_points.len() != 5
        {
            return None;
        }
        for (i, (p, expected)) in half.control_points.iter().zip(poles).enumerate() {
            let w = if i % 2 == 0 {
                1.
            } else {
                std::f64::consts::FRAC_1_SQRT_2
            };
            if !((p.w - w).abs() <= 4. * f64::EPSILON
                && p.point()
                    .ok()?
                    .sub(center.add(expected.scale(sign)))
                    .length()
                    <= band)
            {
                return None;
            }
        }
    }
    Some((radius, length))
}

pub(super) fn sweep(
    profile: &[NurbsCurve],
    path: &NurbsCurve,
    angle: f64,
    tolerance: f64,
    mode: Mode,
) -> Option<SweptChain> {
    let (radius, length) = dimensions(profile, path)?;
    let volume = std::f64::consts::PI * radius * radius * length;
    let candidate = sweep_straight_twist(profile, path, angle, tolerance.min(4e-9 * radius), true)
        .filter(|s| {
            s.report.as_ref().is_some_and(|r| {
                r.wall_deviation <= tolerance && (r.built_volume - volume).abs() <= 1e-9 * volume
            }) && s.solid.shells.len() == 1
                && s.solid.shells[0].faces.len() == 4
                && s.solid.validate().is_empty()
        });
    if mode == Mode::Check || brep_geometry::profile::profile_enabled() {
        eprintln!(
            "sweep.rigid_disc certified={} fallback={} volume={volume:e}",
            candidate.is_some(),
            mode == Mode::On && candidate.is_none()
        );
    }
    // Precision improvement only. On a failed certificate the caller
    // continues with its ordinary station loft, just as in check mode.
    if mode == Mode::Check {
        return None;
    }
    candidate
}

