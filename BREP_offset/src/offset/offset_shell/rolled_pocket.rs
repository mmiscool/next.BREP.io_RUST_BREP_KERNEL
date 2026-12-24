//! Within a cylindrical recess in a convex support, the rolling ball
//! touches the wall, a rim or the floor. Build that boundary while both
//! rim planes are still available, before a sharp offset can fill the bore.
use super::blind_dimple::{plug, volume_agrees};
use super::blind_floor::{end_plane, Profile};
use super::*;

pub(crate) fn rolled_pocket(source: &BrepSolid, d: f64) -> Option<BrepSolid> {
    let [shell] = source.shells.as_slice() else {
        return None;
    };
    let through = source.genus == 1;
    if !(source.genus == 0 || through) {
        return None;
    }
    let mut walls = shell.faces.iter().filter(|f| {
        matches!(f.surface.analytic(), Some(AnalyticSurface::RuledRevolution {rho0, rho1, height, ..})
            if rho0 == rho1 && f.same_sense != (*height > 0.))
    });
    let wall = walls.next()?;
    if walls.next().is_some() || wall.loops.len() != 1 {
        return None;
    }
    let AnalyticSurface::RuledRevolution { frame, rho0, .. } = wall.surface.analytic()? else {
        return None;
    };
    let r = *rho0;
    let (filled, mouth, end) = plug(source, wall, frame.axis, !through, through)?;
    let (centre, out) = end_plane(source, mouth, frame.origin, frame.axis)?;
    let (base, n) = end_plane(source, end, frame.origin, frame.axis)?;
    let h = centre.sub(base).dot(out);
    if !(h > 0.
        && r > 0.
        && d > 0.
        && d.is_finite()
        && (out.dot(n) < 0.) == through
        && volume_agrees(source, &filled, r, h)?)
    {
        return None;
    }
    let (mut body, top, bottom) = if filled.shells[0]
        .faces
        .iter()
        .all(|f| matches!(f.surface.analytic(), Some(AnalyticSurface::Plane { .. })))
    {
        // The existing floor builder already handles an open blind
        // cylinder on a polyhedron without a Boolean.
        if !through && d < r {
            return None;
        }
        let (body, images) =
            crate::blend::convex_parallel::convex_polyhedron_parallel(&filled, d).ok()??;
        (
            body,
            images.iter().position(|i| *i == Some(mouth))?,
            images.iter().position(|i| *i == Some(end)),
        )
    } else {
        let record = super::super::pipe_parallel::pipe_parallel(&filled, d)?;
        let face = |id| {
            record
                .face_images
                .iter()
                .position(|i| i.source_face_id == id)
        };
        (record.solid, face(mouth)?, face(end))
    };
    let m = crate::solid_mass_properties(&body).ok()?;
    let q = if through { 0. } else { (d - h).max(0.) };
    let u = if through || h >= d {
        d
    } else {
        (h * (2. * d - h)).sqrt()
    };
    // Collapse rule C. End on axis only at actual closure. Keep
    // every positive radius, including those below model resolution.
    let closed = r <= u;
    let (q, u) = if closed {
        (((d - r) * (d + r)).sqrt(), r)
    } else {
        (q, u)
    };
    let s = r - u;
    let profile = |centre, out| Profile {
        centre,
        out,
        r,
        h,
        d,
        q,
        u,
    };
    let exit = if through && !closed {
        Some(bottom?)
    } else {
        None
    };
    body = profile(centre, out).build(body, top, exit, true)?;
    if through && closed {
        body = profile(base, n).build(body, bottom?, None, true)?;
    }
    if !body.validate().is_empty() {
        return None;
    }
    // Integrate pi*(r-d*sin(t))^2 along the circular part, plus
    // the cylinder. A blind pocket also gets the disc at its floor.
    let count = if through { 2. } else { 1. };
    let len = if closed {
        0.
    } else if through {
        h
    } else {
        (h - d).max(0.)
    };
    let phi = u.atan2(q);
    let (sin, cos) = phi.sin_cos();
    let removed = PI
        * (s * s * len
            + count
                * d
                * (r * r * (1. - cos) - r * d * (phi - sin * cos)
                    + d * d * (2. / 3. - cos + cos.powi(3) / 3.)));
    let change = PI
        * (2. * s * len
            + count * (2. * d * (r * phi - d + q) - r * r)
            + if through { 0. } else { s * s });
    let actual = crate::solid_mass_properties(&body).ok()?;
    if !((actual.volume - (m.volume - removed)).abs() <= 1e-8 * m.volume
        && (actual.surface_area - (m.surface_area + change)).abs() <= 1e-8 * m.surface_area)
    {
        return None;
    }
    Some(body)
}

// A rim can meet the axis with its penultimate control very near it.
// The ordinary turn rejects such an ambiguous generatrix. Here the
// meridian is constructed in the outward/radial plane and its end is
// known. Tensor its signed radial coordinates with a unit circle.
// Each axial control contributes a constant column at the pole.
pub(super) fn turn(
    centre: Vec3,
    out: Vec3,
    x: Vec3,
    curve: &crate::NurbsCurve,
    pole: bool,
) -> Option<crate::NurbsSurface> {
    let circle = make_arc(Vec3::default(), x, out.cross(x), 1., 0., 2. * PI).ok()?;
    let mut net = Vec::new();
    for p in &circle.control_points {
        let radial = p.point().ok()?;
        let mut row = Vec::new();
        for (i, c) in curve.control_points.iter().enumerate() {
            let w = p.w * c.w;
            let delta = c.point().ok()?.sub(centre);
            let a = centre.add(out.scale(delta.dot(out)));
            let rho = if pole && i + 1 == curve.control_points.len() {
                0.
            } else {
                delta.dot(x)
            };
            if !(w > 0. && w.is_finite() && rho >= 0.) {
                return None;
            }
            row.push(crate::Vec4::from_point(a.add(radial.scale(rho)), w));
        }
        net.push(row);
    }
    crate::NurbsSurface::new(
        circle.degree,
        curve.degree,
        circle.knots,
        curve.knots.clone(),
        net,
    )
    .ok()
}

