//! A plane intersecting a translated polynomial strip has an exact spline
//! image. Use the march to choose the bounded interval and its direction.
use super::*;
use crate::Vec4;

pub(super) fn section(
    faces: [&FaceRecord; 2],
    run: &[Vec3],
    tolerance: f64,
    prior: &NurbsCurve,
) -> Option<(NurbsCurve, [NurbsCurve; 2])> {
    let a = &faces[0].surface;
    let b = &faces[1].surface;
    let (wall, plane, swap) = if a.is_affine().ok()? {
        (b, a, true)
    } else {
        (a, b, false)
    };
    if run.len() < 3 || !plane.is_affine().ok()? || !(tolerance.is_finite() && tolerance > 0.) {
        return None;
    }
    let net = &wall.control_points;
    let (rulings_u, degree, knots, range, count) = match (wall.degree_u, wall.degree_v) {
        (1, n) if n > 1 && net.len() == 2 => (
            true,
            n,
            &wall.knots_v,
            wall.domain_u().ok()?,
            net.first()?.len(),
        ),
        (n, 1) if n > 1 && net.iter().all(|row| row.len() == 2) => {
            (false, n, &wall.knots_u, wall.domain_v().ok()?, net.len())
        }
        _ => return None,
    };
    // A common polynomial basis gives a linear parameter image via
    // Greville abscissae. Rational profiles need a different UV image.
    if plane
        .control_points
        .iter()
        .chain(net)
        .flatten()
        .any(|p| p.w != 1.)
    {
        return None;
    }
    let point = |i: usize, j: usize| {
        if rulings_u {
            net[i][j].point().ok()
        } else {
            net[j][i].point().ok()
        }
    };
    let shift = point(1, 0)?.sub(point(0, 0)?);
    let origin = plane.control_points[0][0].point().ok()?;
    // is_affine allows small bilinear terms. Only project along a
    // constant normal if that term is itself at roundoff scale.
    let plane_u = plane.control_points[1][0].point().ok()?;
    let plane_v = plane.control_points[0][1].point().ok()?;
    let far = plane.control_points[1][1].point().ok()?;
    let warp = far.sub(plane_u).sub(plane_v.sub(origin)).length();
    let magnitude = origin.length() + plane_u.length() + plane_v.length() + far.length();
    if !(warp <= tolerance.min(64. * f64::EPSILON * magnitude)) {
        return None;
    }
    let normal = plane_u
        .sub(origin)
        .cross(plane_v.sub(origin))
        .normalized()
        .ok()?;
    let rate = normal.dot(shift);
    if !(rate.abs() > shift.length() * f64::EPSILON.sqrt()) {
        return None;
    }
    let mut world = Vec::with_capacity(count);
    let mut uv = Vec::with_capacity(count);
    let mut bound = 0_f64;
    for j in 0..count {
        let x = point(0, j)?;
        let y = point(1, j)?;
        let defect = y.sub(x).sub(shift).length();
        if !(defect <= 64. * f64::EPSILON * (x.length() + y.length() + shift.length())) {
            return None;
        }
        bound = bound.max(defect);
        let t = origin.sub(x).dot(normal) / rate;
        let s = range[0] + t * (range[1] - range[0]);
        let g = knots[j + 1..=j + degree].iter().sum::<f64>() / degree as f64;
        let image = if rulings_u {
            Vec3::new(s, g, 0.)
        } else {
            Vec3::new(g, s, 0.)
        };
        uv.push(Vec4::from_point(image, 1.));
        world.push(Vec4::from_point(x.add(shift.scale(t)), 1.));
    }
    if bound > tolerance {
        return None;
    }
    let section = NurbsCurve::new(degree, knots.clone(), world).ok()?;
    let chart = NurbsCurve::new(degree, knots.clone(), uv).ok()?;
    // No new root selection. Require a single directed interval tracking
    // every station of this clipped run.
    let foot = |p| {
        let hit = project_point_to_curve(&section, p).ok()?;
        (hit.distance <= tolerance).then_some(hit.u)
    };
    // The march may stop just outside a ruling boundary. In that case
    // solve its actual intersection with the plane in the generator
    // parameter. Clamping a UV coordinate would break the common lift.
    let endpoint = |p| {
        let mut t = foot(p)?;
        let coord = |q: Vec3| if rulings_u { q.x } else { q.y };
        let x = coord(chart.evaluate(t).ok()?);
        let target = x.clamp(range[0], range[1]);
        if x == target {
            return Some(t);
        }
        let [lo, hi] = section.domain().ok()?;
        let pad = 64. * f64::EPSILON * range[0].abs().max(range[1].abs());
        for _ in 0..6 {
            let d = chart.derivatives_small(t, 1).ok()?;
            let error = coord(d[0]) - target;
            if error.abs() <= pad {
                return Some(t);
            }
            t -= error / coord(d[1]);
            if !(lo <= t && t <= hi && section.evaluate(t).ok()?.sub(p).length() <= tolerance) {
                return None;
            }
        }
        None
    };
    let start = endpoint(run[0])?;
    let end = endpoint(*run.last()?)?;
    let mut last = start;
    let head = section.evaluate(start).ok()?;
    let tail = section.evaluate(end).ok()?;
    for (j, &p) in run.iter().enumerate().take(run.len() - 1).skip(1) {
        let t = foot(p)?;
        // A boundary seed may sit next to the march's own estimate of
        // the same end. An exterior foot is covered by the bounded
        // interval only if the actual end itself fits that station.
        if (j == 1 && (t - start) * (end - start) <= 0. && p.sub(head).length() <= tolerance)
            || (j + 2 == run.len()
                && (t - end) * (start - end) <= 0.
                && p.sub(tail).length() <= tolerance)
        {
            continue;
        }
        if !(if end > start {
            last < t && t < end
        } else {
            end < t && t < last
        }) {
            return None;
        }
        last = t;
    }
    let trim = |c: &NurbsCurve| {
        let mut c = crate::trimmed_curve::trimmed_curve(c, start.min(end), start.max(end)).ok()?;
        if start > end {
            c = c.reversed().ok()?;
        }
        let [lo, hi] = c.domain().ok()?;
        let k = c.knots.iter().map(|t| (t - lo) / (hi - lo)).collect();
        NurbsCurve::new(c.degree, k, c.control_points).ok()
    };
    let curve = trim(&section)?;
    let on_wall = trim(&chart)?;
    let on_plane = crate::pcurve::affine_pcurve_on_range(plane, &curve, 0., 1., true, tolerance)
        .ok()??
        .curve;
    let charts = if swap {
        [on_plane, on_wall]
    } else {
        [on_wall, on_plane]
    };
    for (face, pc) in faces.iter().zip(&charts) {
        let u = face.surface.domain_u().ok()?;
        let v = face.surface.domain_v().ok()?;
        for p in &pc.control_points {
            let p = p.point().ok()?;
            for (x, [lo, hi]) in [(p.x, u), (p.y, v)] {
                let pad = 64. * f64::EPSILON * lo.abs().max(hi.abs());
                if !(x >= lo - pad && x <= hi + pad) {
                    return None;
                }
            }
        }
    }
    for (t, p) in [(0., run[0]), (1., *run.last()?)] {
        if !(curve.evaluate(t).ok()?.sub(p).length() <= tolerance) {
            return None;
        }
    }
    let mut residual = 0_f64;
    for pair in curve.knots.windows(2).filter(|pair| pair[0] < pair[1]) {
        for j in 0..=4 {
            let t = pair[0] + (pair[1] - pair[0]) * (j as f64 / 4.);
            let p = curve.evaluate(t).ok()?;
            for (face, pc) in faces.iter().zip(&charts) {
                let xy = pc.evaluate(t).ok()?;
                let gap = face.surface.evaluate(xy.x, xy.y).ok()?.sub(p).length();
                if !(gap <= tolerance) {
                    return None;
                }
                residual = residual.max(gap);
            }
        }
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        let before = super::driver::knot_interior_carrier_upper(prior, a, b);
        eprintln!(
            "ruled plane fit {}x{} before={before:e} after={residual:e} shift_defect={bound:e}",
            faces[0].id, faces[1].id
        );
    }
    Some((curve, charts))
}

