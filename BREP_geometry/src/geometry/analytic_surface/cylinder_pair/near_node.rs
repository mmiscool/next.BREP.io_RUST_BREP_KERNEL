//! Regular intersections of nearly equal cylinders close to a tangent node.
//! Slicing along the common perpendicular gives two independent circle
//! chords. Parameterizing the slice by sin² keeps the folds smooth without
//! subtracting nearly equal terms in the discriminant of a ruling.

use super::*;

type Cylinder = (Vec3, Vec3, f64);

/// A shape recognized as cylindrical can differ from its candidate by the
/// recognition tolerance. A near-node decision needs the control net to
/// agree with a cylinder down to arithmetic error.
fn exact_cylinder(surface: &NurbsSurface, band: f64) -> Option<()> {
    let AnalyticSurface::RuledRevolution { frame, rho0, rho1, height } = surface.analytic()? else { return None };
    if (rho0 - rho1).abs() > band {
        return None;
    }
    let start = frame.origin.add(frame.x_axis.scale(*rho0));
    let end = start.add(frame.axis.scale(*height));
    let line = crate::make_line(start, end).ok()?;
    let exact = make_revolution(frame.origin, frame.axis, &line, std::f64::consts::TAU).ok()?;
    if surface.knots_u != exact.knots_u || surface.knots_v != exact.knots_v
        || surface.control_points.len() != exact.control_points.len()
        || surface.control_points.iter().zip(&exact.control_points).any(|(row, expected)| row.len() != expected.len())
    {
        return None;
    }
    for (actual, target) in surface.control_points.iter().flatten().zip(exact.control_points.iter().flatten()) {
        if (actual.w - target.w).abs() > 128.0 * f64::EPSILON
            || actual.point().ok()?.sub(target.point().ok()?).length() > band
        {
            return None;
        }
    }
    Some(())
}

/// Radius of one slice chord and its derivative with respect to the angle.
/// At a fold the sine-squared parameter has a finite one-sided derivative.
fn chord(offsets: [f64; 2], rise: f64, fall: f64, span: f64, dz: f64) -> (f64, f64) {
    let low = offsets[0] + rise;
    let high = offsets[1] + fall;
    let radius = (low * high).sqrt();
    let derivative = if low == 0.0 {
        std::f64::consts::FRAC_PI_2 * (span * high).sqrt()
    } else if high == 0.0 {
        -std::f64::consts::FRAC_PI_2 * (span * low).sqrt()
    } else {
        dz * (high - low) / (2.0 * radius)
    };
    (radius, derivative)
}

/// Append cubic Hermite spans. Independent interior stations compare the
/// interpolated curve with the closed form in model coordinates.
fn fit_spans(
    sample: &impl Fn(f64) -> (Vec3, Vec3),
    [lo, hi]: [f64; 2],
    depth: u8,
    tolerance: f64,
    spans: &mut Vec<(f64, [Vec3; 4])>,
) -> Option<()> {
    let (a, da) = sample(lo);
    let (d, dd) = sample(hi);
    let step = hi - lo;
    let b = a.add(da.scale(step / 3.0));
    let c = d.sub(dd.scale(step / 3.0));
    let fits = [0.06943184420297371_f64, 0.25, 0.5, 0.75, 0.9305681557970262].into_iter().all(|u| {
        let v = 1.0 - u;
        let estimate = a.scale(v.powi(3)).add(b.scale(3.0 * u * v * v))
            .add(c.scale(3.0 * u * u * v)).add(d.scale(u.powi(3)));
        estimate.sub(sample(lo + u * step).0).length() <= tolerance
    });
    if fits {
        spans.push((hi, [a, b, c, d]));
        return Some(());
    }
    if depth == 20 || spans.len() >= 2048 {
        return None;
    }
    let mid = (lo + hi) * 0.5;
    fit_spans(sample, [lo, mid], depth + 1, tolerance, spans)?;
    fit_spans(sample, [mid, hi], depth + 1, tolerance, spans)
}

pub(super) fn section(
    surface_a: &NurbsSurface,
    surface_b: &NurbsSurface,
    (origin_a, axis_a, radius_a): Cylinder,
    (origin_b, axis_b, radius_b): Cylinder,
    tolerance: f64,
) -> Option<Vec<NurbsCurve>> {
    let cross = axis_a.cross(axis_b);
    let sine = cross.length();
    if sine <= 1e-3 {
        return None;
    }
    let normal = cross.scale(1.0 / sine);
    let lateral = normal.cross(axis_a);
    let origins = origin_b.sub(origin_a);
    let cosine = axis_a.dot(axis_b);
    let spacing = origins.dot(normal);
    let band = 128.0 * f64::EPSILON * (1.0 + origin_a.length() + origin_b.length());
    let radius_difference = (radius_a - radius_b).abs();
    let gap = (spacing.abs() - radius_difference).abs();
    // The cylinders' radius difference and node separation both lie within
    // the same narrow band. A large cylinder grazing a smaller one on its
    // inside keeps the ordinary internal-contact path.
    if radius_difference > 2.0 * tolerance + band {
        return None;
    }
    // A real internal or external tangent contact remains with the node
    // path. Far from both contacts the ordinary section already suffices.
    if !(gap > 8.0 * band && gap <= 2.0 * tolerance)
        || (spacing.abs() - (radius_a + radius_b)).abs() <= 8.0 * band
    {
        return None;
    }
    exact_cylinder(surface_a, band)?;
    exact_cylinder(surface_b, band)?;

    let lower_b = spacing - radius_b;
    let upper_b = spacing + radius_b;
    let lower = (-radius_a).max(lower_b);
    let upper = radius_a.min(upper_b);
    let span = upper - lower;
    if span <= 0.0 {
        return None;
    }
    let offsets_a = [lower + radius_a, radius_a - upper];
    let offsets_b = [lower - lower_b, upper_b - upper];
    let lower_flip = if -radius_a > lower_b { 1 } else { 2 };
    let upper_flip = if radius_a < upper_b { 1 } else { 2 };
    let centre = origin_a.add(axis_a.scale((origins.dot(axis_a) - cosine * origins.dot(axis_b)) / (sine * sine)));
    let point = |height: f64, a: f64, b: f64| {
        normal.scale(height).add(lateral.scale(a)).add(axis_a.scale((cosine * a - b) / sine))
    };
    let sample = |t: f64, signs: usize| {
        let (sin, cos) = if t == 0.0 { (0.0, 1.0) } else if t == 1.0 { (1.0, 0.0) }
            else { (t * std::f64::consts::FRAC_PI_2).sin_cos() };
        let rise = span * sin * sin;
        let fall = span * cos * cos;
        let dz = std::f64::consts::PI * span * sin * cos;
        let (a, da) = chord(offsets_a, rise, fall, span, dz);
        let (b, db) = chord(offsets_b, rise, fall, span, dz);
        let sa = if signs & 1 == 0 { 1.0 } else { -1.0 };
        let sb = if signs & 2 == 0 { 1.0 } else { -1.0 };
        (centre.add(point(lower + rise, sa * a, sb * b)), point(dz, sa * da, sb * db))
    };

    let mut visited = [false; 4];
    let mut curves = Vec::new();
    for start in 0..4 {
        if visited[start] {
            continue;
        }
        let mut knots = vec![0.0; 4];
        let mut controls = vec![crate::Vec4::from_point(sample(0.0, start).0, 1.0)];
        let mut signs = start;
        // Change the sign of the chord that vanishes at each fold. This
        // joins two quadrants per loop when both folds are on one cylinder
        // and four when the folds alternate between the two cylinders.
        for quarter in 0..4 {
            let reversed = quarter % 2 == 1;
            let local = |t| {
                if reversed {
                    let (position, tangent) = sample(1.0 - t, signs);
                    (position, tangent.scale(-1.0))
                } else {
                    sample(t, signs)
                }
            };
            let mut spans = Vec::new();
            fit_spans(&local, [0.0, 1.0], 0, tolerance * 0.05, &mut spans)?;
            for (end, points) in spans {
                knots.extend([quarter as f64 + end; 3]);
                controls.extend(points[1..].iter().map(|&point| crate::Vec4::from_point(point, 1.0)));
            }
            visited[signs] = true;
            signs ^= if reversed { lower_flip } else { upper_flip };
            if signs == start {
                break;
            }
        }
        knots.push(*knots.last()?);
        curves.push(NurbsCurve::new(3, knots, controls).ok()?);
    }
    Some(curves)
}
