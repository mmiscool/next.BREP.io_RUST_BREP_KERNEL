//! Equal signed-offset magnitudes on three affine planes give a single
//! linear system. Check the feet on the actual carriers before committing.
use super::{offset_plane_triple, CornerBall, CornerFace, Vec3};

// Match the network's normalization before testing the patch directions.
// A new seat for an already exact octant can perturb translated trims.
fn orthogonal(ball: &CornerBall) -> Option<bool> {
    let [a, b, c] = ball.contacts.as_slice() else {
        return None;
    };
    let u = a.point.sub(ball.center).normalized().ok()?;
    let v = b.point.sub(ball.center).normalized().ok()?;
    let w = c.point.sub(ball.center).normalized().ok()?;
    Some(
        [u.dot(v), v.dot(w), w.dot(u)]
            .iter()
            .all(|d| d.abs() <= ball.octant_dot),
    )
}

pub(super) fn refine(
    faces: &[CornerFace<'_>],
    original: &CornerBall,
    tolerance: f64,
) -> Option<CornerBall> {
    if orthogonal(original)? {
        return None;
    }
    let ball = solve(faces, original.center, tolerance)?;
    if !orthogonal(&ball)? {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("corner ball: exact three-plane solve");
    }
    Some(ball)
}

fn solve(faces: &[CornerFace<'_>], anchor: Vec3, tolerance: f64) -> Option<CornerBall> {
    let [first, second, third] = faces else {
        return None;
    };
    let radius = first.rho.abs();
    if !(radius > 0.
        && radius.is_finite()
        && second.rho.abs() == radius
        && third.rho.abs() == radius
        && tolerance.is_finite()
        && tolerance > 0.)
    {
        return None;
    }

    let plane = |face: &CornerFace<'_>| {
        let crate::AnalyticSurface::Plane {
            origin,
            u_dir,
            v_dir,
            u_domain,
            v_domain,
        } = face.face.surface.analytic()?
        else {
            return None;
        };
        let normal = u_dir.cross(*v_dir).normalized().ok()?;
        Some((*origin, *u_dir, *v_dir, normal, u_domain[0], v_domain[0]))
    };
    let planes = [plane(first)?, plane(second)?, plane(third)?];
    let normals = planes.map(|(_, _, _, n, ..)| n);
    // Subtract the old seat before projecting. Each right-hand side
    // measures the remaining offset error in the seat's local frame.
    let distances = std::array::from_fn(|i| planes[i].0.sub(anchor).dot(normals[i]) + faces[i].rho);
    let center = offset_plane_triple(anchor, normals, distances).ok()?;

    // Dual basis on each affine chart. Re-entrant corners can legitimately
    // meet the extension of a plane, so do not clamp to the trim rectangle.
    let mut params = [0.; 6];
    for (uv, (origin, u, v, normal, u0, v0)) in params.chunks_exact_mut(2).zip(planes) {
        let delta = center.sub(origin);
        let det = u.cross(v).dot(normal);
        uv[0] = u0 + delta.cross(v).dot(normal) / det;
        uv[1] = v0 + u.cross(delta).dot(normal) / det;
    }
    if !params.iter().all(|x| x.is_finite()) {
        return None;
    }
    let points = super::centers(faces, &params).ok()?;
    if !points.iter().all(|&p| p.sub(center).length() <= tolerance) {
        return None;
    }
    let error = points[1..]
        .iter()
        .map(|p| p.sub(points[0]).length())
        .fold(0.0_f64, f64::max);
    if error > tolerance {
        return None;
    }
    let mut ball = super::finish(faces, &params, center, error, tolerance).ok()?;
    // Rule B. Carry this solve's length stop through the normalization
    // of the contact vectors. Leave room for make_arc to normalize the
    // two directions once more before checking their dot against 1e-9.
    ball.octant_dot = (tolerance / radius).clamp(super::OCTANT_DOT, 1e-9 - 16. * f64::EPSILON);
    Some(ball)
}

