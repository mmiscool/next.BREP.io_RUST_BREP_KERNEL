//! Closed-form extrema used by the least-box query.

use super::{FaceRecord, GrowingBox, Vec3, axis_of, trim_class};
use crate::PolygonClass;
use crate::{
    AnalyticSurface, NurbsCurve, NurbsSurface, Vec4, make_arc, make_revolution,
    poly::solve_quadratic, topology::EdgeRecord,
};

fn positive_control(p: &Vec4) -> bool {
    p.w.is_finite() && p.w > 0.0 && p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

fn finite(point: Vec3) -> bool {
    [point.x, point.y, point.z]
        .iter()
        .all(|value| value.is_finite())
}

fn is_line(curve: &NurbsCurve) -> bool {
    curve.degree == 1
        && curve.control_points.len() == 2
        && curve.control_points.iter().all(positive_control)
}

pub(super) fn edge(edge: &EdgeRecord, into: &mut GrowingBox) -> bool {
    let Some([low, high]) = curve_bounds(&edge.curve, edge.t0, edge.t1).and_then(|bounds| bounds.0)
    else {
        return false;
    };
    into.take(low);
    into.take(high);
    true
}

fn curve_bounds(curve: &NurbsCurve, start: f64, end: f64) -> Option<GrowingBox> {
    if !is_line(curve) {
        return quadratic_bounds(curve, start, end);
    }
    let [first, last] = curve.domain().ok()?;
    if !(first..=last).contains(&start) || !(first..=last).contains(&end) {
        return None;
    }
    let a = curve.evaluate(start).ok().filter(|&p| finite(p))?;
    let b = curve.evaluate(end).ok().filter(|&p| finite(p))?;
    // A positive-weight linear span traces the segment monotonically. Keep
    // its actual trimmed endpoints, which can differ from the topological
    // vertices on an imported solid.
    let mut bounds = GrowingBox(None);
    bounds.take(a);
    bounds.take(b);
    Some(bounds)
}

/// Coordinate extrema of each clipped rational quadratic Bézier span. A
/// circle or ellipse arc in this representation uses the same derivative
/// roots, without a sampled test to infer its carrier or a search for angles.
fn quadratic_bounds(curve: &NurbsCurve, start: f64, end: f64) -> Option<GrowingBox> {
    let controls = &curve.control_points;
    if curve.degree != 2
        || controls.len() < 3
        || controls.len() % 2 == 0
        || !controls.iter().all(positive_control)
        || !start.is_finite()
        || !end.is_finite()
    {
        return None;
    }
    let [domain_start, domain_end] = curve.domain().ok()?;
    let knots = &curve.knots;
    let n = knots.len();
    if knots[..3] != [domain_start; 3]
        || knots[n - 3..] != [domain_end; 3]
        || knots[3..n - 3]
            .chunks_exact(2)
            .any(|pair| pair[0] != pair[1])
    {
        return None;
    }
    let (low, high) = (start.min(end), start.max(end));
    if low < domain_start || high > domain_end {
        return None;
    }
    let mut bounds = GrowingBox(None);
    for span in 0..(controls.len() - 1) / 2 {
        let first = knots[2 * span + 2];
        let last = knots[2 * span + 4];
        if last <= first {
            return None;
        }
        let (a, b) = (low.max(first), high.min(last));
        if a > b {
            continue;
        }
        for parameter in [a, b] {
            bounds.take(curve.evaluate(parameter).ok().filter(|&p| finite(p))?);
        }
        let [p0, p1, p2] = <[Vec4; 3]>::try_from(&controls[2 * span..2 * span + 3]).ok()?;
        let max_weight = p0.w.max(p1.w).max(p2.w);
        let [w0, w1, w2] = [p0.w, p1.w, p2.w].map(|w| w / max_weight);
        if w0.min(w1).min(w2) < f64::MIN_POSITIVE.sqrt() {
            return None;
        }
        let (p0, p1, p2) = (p0.point().ok()?, p1.point().ok()?, p2.point().ok()?);
        for axis in 0..3 {
            let (x0, x1, x2) = (axis_of(p0, axis), axis_of(p1, axis), axis_of(p2, axis));
            // Bernstein coefficients of (N' W - N W') / 2, where N / W
            // is the coordinate on the span. Form control differences first
            // to keep a large common translation out of the discriminant.
            let d = [
                w0 * w1 * (x1 - x0),
                0.5 * w0 * w2 * (x2 - x0),
                w1 * w2 * (x2 - x1),
            ];
            if d.iter().any(|v| !v.is_finite()) {
                return None;
            }
            if d.iter().all(|&v| v >= 0.0) || d.iter().all(|&v| v <= 0.0) {
                continue;
            }
            let scale = d[0].abs().max(d[1].abs()).max(d[2].abs());
            let [d0, d1, d2] = d.map(|d| d / scale);
            for root in solve_quadratic(d0, 2.0 * (d1 - d0), d0 - 2.0 * d1 + d2) {
                if root > 0.0 && root < 1.0 {
                    let t = first + (last - first) * root;
                    if t > a && t < b {
                        bounds.take(curve.evaluate(t).ok().filter(|&p| finite(p))?);
                    }
                }
            }
        }
    }
    Some(bounds)
}

fn covered(face: &FaceRecord, into: &GrowingBox) -> bool {
    let Some([low, high]) = into.0 else {
        return false;
    };
    !face.surface.control_points.is_empty()
        && face.surface.control_points.iter().flatten().all(|p| {
            positive_control(p)
                && p.point().is_ok_and(|p| {
                    p.x >= low.x
                        && p.x <= high.x
                        && p.y >= low.y
                        && p.y <= high.y
                        && p.z >= low.z
                        && p.z <= high.z
                })
        })
}

pub(super) fn face(face: &FaceRecord, tolerance: f64, into: &mut GrowingBox) -> bool {
    // With positive weights the entire patch is inside its control hull.
    if covered(face, into) {
        return true;
    }
    let bounds =
        bilinear_trim(face).or_else(|| revolution(face, face.surface.analytic()?, tolerance));
    let Some([low, high]) = bounds.and_then(|bounds| bounds.0) else {
        return false;
    };
    into.take(low);
    into.take(high);
    true
}

fn trim_segments(face: &FaceRecord) -> Option<Vec<[[f64; 2]; 2]>> {
    if face.loops.is_empty() {
        return None;
    }
    let [u0, u1] = face.surface.domain_u().ok()?;
    let [v0, v1] = face.surface.domain_v().ok()?;
    let uv_in_domain = |p: [f64; 2]| (u0..=u1).contains(&p[0]) && (v0..=v1).contains(&p[1]);
    let mut segments = Vec::new();
    for edge_loop in &face.loops {
        let mut first = None;
        let mut previous = None;
        for coedge in &edge_loop.coedges {
            let curve = &coedge.pcurve;
            if !is_line(curve) {
                return None;
            }
            curve.domain().ok()?;
            let a = curve.control_points[0].point().ok()?;
            let b = curve.control_points[1].point().ok()?;
            let (a, b) = ([a.x, a.y], [b.x, b.y]);
            if !uv_in_domain(a) || !uv_in_domain(b) || previous.is_some_and(|p| p != a) {
                return None;
            }
            first.get_or_insert(a);
            previous = Some(b);
            segments.push([a, b]);
        }
        if first.is_none() || previous != first {
            return None;
        }
    }
    Some(segments)
}

fn bilinear_trim(face: &FaceRecord) -> Option<GrowingBox> {
    let surface = &face.surface;
    if surface.degree_u != 1 || surface.degree_v != 1 {
        return None;
    }
    let [row0, row1] = surface.control_points.as_slice() else {
        return None;
    };
    let ([p00, p01], [p10, p11]) = (row0.as_slice(), row1.as_slice()) else {
        return None;
    };
    // A single span with equal weights is bilinear, even on a warped patch.
    // Each coordinate has either a saddle or a flat direction at an interior
    // critical point, so its extrema belong to the trim's boundary.
    let weight = p00.w;
    if [p00, p01, p10, p11]
        .into_iter()
        .any(|p| !positive_control(p) || p.w != weight)
    {
        return None;
    }
    let [u0, u1] = surface.domain_u().ok()?;
    let [v0, v1] = surface.domain_v().ok()?;
    let (du, dv) = (u1 - u0, v1 - v0);
    if !du.is_finite() || !dv.is_finite() || du <= 0.0 || dv <= 0.0 {
        return None;
    }
    let (p00, p01, p10, p11) = (
        p00.point().ok()?,
        p01.point().ok()?,
        p10.point().ok()?,
        p11.point().ok()?,
    );
    let along_u = p10.sub(p00);
    let along_v = p01.sub(p00);
    let mixed = p11.sub(p10).sub(along_v);
    let mut bounds = GrowingBox(None);
    for [a, b] in trim_segments(face)? {
        let evaluate = |uv: [f64; 2]| surface.evaluate(uv[0], uv[1]).ok().filter(|&p| finite(p));
        bounds.take(evaluate(a)?);
        bounds.take(evaluate(b)?);
        // A straight line in UV is quadratic in each world coordinate.
        let (u, v) = ((a[0] - u0) / du, (a[1] - v0) / dv);
        let (su, sv) = ((b[0] - a[0]) / du, (b[1] - a[1]) / dv);
        let linear = along_u
            .scale(su)
            .add(along_v.scale(sv))
            .add(mixed.scale(u * sv + v * su));
        let quadratic = mixed.scale(su * sv);
        if !finite(linear) || !finite(quadratic) {
            return None;
        }
        for axis in 0..3 {
            let t = -0.5 * axis_of(linear, axis) / axis_of(quadratic, axis);
            if t > 0.0 && t < 1.0 {
                bounds.take(evaluate(std::array::from_fn(|i| a[i] + (b[i] - a[i]) * t))?);
            }
        }
    }
    Some(bounds)
}

/// Compare the recognized sphere or torus to the stored net in the same
/// parameterization. Recognition alone can accept a near carrier. Bound
/// the displacement of the two rational blends on the whole domain and
/// allow the stationary parameters only when the residual is roundoff-scale.
fn same_roundoff_carrier(
    surface: &NurbsSurface,
    carrier: &AnalyticSurface,
    tolerance: f64,
) -> Option<()> {
    let (frame, meridian) = match carrier {
        AnalyticSurface::Sphere { frame, radius } => {
            let half_pi = std::f64::consts::FRAC_PI_2;
            (
                frame,
                make_arc(
                    frame.origin,
                    frame.x_axis,
                    frame.axis,
                    *radius,
                    -half_pi,
                    half_pi,
                ),
            )
        }
        AnalyticSurface::Torus {
            frame,
            major_radius,
            minor_radius,
        } => {
            let centre = frame.origin.add(frame.x_axis.scale(*major_radius));
            (
                frame,
                make_arc(
                    centre,
                    frame.x_axis,
                    frame.axis,
                    *minor_radius,
                    0.0,
                    std::f64::consts::TAU,
                ),
            )
        }
        _ => return None,
    };
    let expected = make_revolution(
        frame.origin,
        frame.axis,
        &meridian.ok()?,
        std::f64::consts::TAU,
    )
    .ok()?;
    if surface.degree_u != expected.degree_u
        || surface.degree_v != expected.degree_v
        || surface.knots_u != expected.knots_u
        || surface.knots_v != expected.knots_v
        || surface.control_points.len() != expected.control_points.len()
    {
        return None;
    }
    let mut min_weight = f64::INFINITY;
    let mut weight_gap: f64 = 0.0;
    let mut net_gap: f64 = 0.0;
    let mut extent: f64 = 0.0;
    for (stored, expected) in surface.control_points.iter().zip(&expected.control_points) {
        if stored.len() != expected.len() {
            return None;
        }
        for (p, q) in stored.iter().zip(expected) {
            if !positive_control(p) || !positive_control(q) {
                return None;
            }
            min_weight = min_weight.min(p.w);
            weight_gap = weight_gap.max((p.w - q.w).abs());
            let q_local = q.point().ok()?.sub(frame.origin);
            extent = extent.max(q_local.length());
            let delta =
                Vec3::new(p.x - q.x, p.y - q.y, p.z - q.z).sub(frame.origin.scale(p.w - q.w));
            let length = delta.length();
            if !length.is_finite() || !extent.is_finite() {
                return None;
            }
            net_gap = net_gap.max(length);
        }
    }
    // The common nonnegative spline basis sums to 1. Divide the homogeneous
    // residual by the smallest stored weight after removing the term from
    // the difference in denominators.
    let gap = (net_gap + weight_gap * extent) / min_weight;
    let scale = 1.0 + frame.origin.length() + extent;
    (scale.is_finite() && gap <= (128.0 * f64::EPSILON * scale).min(tolerance / 8.0)).then_some(())
}

fn revolution(face: &FaceRecord, carrier: &AnalyticSurface, tolerance: f64) -> Option<GrowingBox> {
    if !tolerance.is_finite() || tolerance < 0.0 {
        return None;
    }
    let surface = &face.surface;
    match carrier {
        AnalyticSurface::RuledRevolution { .. } => {
            if surface.degree_v != 1
                || surface
                    .control_points
                    .iter()
                    .any(|row| row.len() != 2 || !row.iter().all(positive_control))
            {
                return None;
            }
        }
        AnalyticSurface::Sphere { .. } | AnalyticSurface::Torus { .. } => {
            same_roundoff_carrier(surface, carrier, tolerance)?;
        }
        _ => return None,
    }
    let mut bounds = GrowingBox(None);
    // Build the boundary directly on the surface. This avoids treating a
    // separate, possibly fitted 3D edge as proof about the pcurve's image.
    for [a, b] in trim_segments(face)? {
        let (curve, start, end) = if a[0] == b[0] {
            (surface.iso_curve_u(a[0]).ok()?, a[1], b[1])
        } else if a[1] == b[1] {
            (surface.iso_curve_v(a[1]).ok()?, a[0], b[0])
        } else {
            return None;
        };
        let [low, high] = curve_bounds(&curve, start, end)?.0?;
        bounds.take(low);
        bounds.take(high);
    }
    match carrier {
        // Each fixed-azimuth ruling is a straight segment. Every connected
        // part of it on the trimmed face attains its extremes on the trim.
        AnalyticSurface::RuledRevolution { .. } => {}
        AnalyticSurface::Sphere { .. } => {
            let (centre, radius) = carrier.sphere_geometry()?;
            for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
                for sign in [1.0, -1.0] {
                    let point = centre.add(axis.scale(sign * radius));
                    take_stationary(face, carrier, point, tolerance, false, &mut bounds)?;
                }
            }
        }
        AnalyticSurface::Torus {
            frame,
            major_radius,
            minor_radius,
        } => {
            if *major_radius <= *minor_radius {
                return None;
            }
            for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
                let z = axis.dot(frame.axis);
                let perpendicular = axis.sub(frame.axis.scale(z));
                let length = perpendicular.length();
                if length == 0.0 {
                    // Along a fixed latitude this coordinate is constant.
                    // A nonempty latitude interval in the closed trim polygon
                    // reaches its ends on the trim, including the chart seam.
                    continue;
                }
                if length < 1e-12 {
                    return None;
                }
                for azimuth in [1.0, -1.0] {
                    let radial = perpendicular.scale(azimuth / length);
                    let r = axis.dot(radial);
                    let length = r.hypot(z);
                    for sign in [1.0, -1.0] {
                        let tube = sign * minor_radius / length;
                        let point = frame
                            .origin
                            .add(radial.scale(major_radius + tube * r))
                            .add(frame.axis.scale(tube * z));
                        take_stationary(face, carrier, point, tolerance, true, &mut bounds)?;
                    }
                }
            }
        }
        _ => return None,
    }
    Some(bounds)
}

fn take_stationary(
    face: &FaceRecord,
    carrier: &AnalyticSurface,
    point: Vec3,
    tolerance: f64,
    periodic_v: bool,
    bounds: &mut GrowingBox,
) -> Option<()> {
    let foot = carrier.project(&face.surface, point)?;
    let roundoff = 128.0 * f64::EPSILON * (1.0 + point.length());
    if !finite(foot.point) || !foot.distance.is_finite() || foot.distance > tolerance.max(roundoff)
    {
        return None;
    }
    let seam_alias = |t: f64| {
        let seam = 64.0 * f64::EPSILON;
        if t <= seam {
            Some(1.0)
        } else if t >= 1.0 - seam {
            Some(0.0)
        } else {
            None
        }
    };
    for u in std::iter::once(foot.u).chain(seam_alias(foot.u)) {
        let v_alias = periodic_v.then(|| seam_alias(foot.v)).flatten();
        for v in std::iter::once(foot.v).chain(v_alias) {
            if trim_class(face, [u, v], tolerance).ok()? != PolygonClass::Outside {
                bounds.take(face.surface.evaluate(u, v).ok().filter(|&p| finite(p))?);
            }
        }
    }
    Some(())
}

