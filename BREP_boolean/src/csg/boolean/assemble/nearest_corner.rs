//! How near one point can come to all the faces a vertex bounds.
//!
//! Faces that ought to share a corner need not: planes turned by a typed 116.565 degrees miss their
//! common point by a micron, and no vertex can then stand on all of them. The distance a vertex may
//! be blamed for is what it stands off beyond the least that any point could.
use crate::{AnalyticSurface, NurbsSurface, RevolutionFrame, Vec3};

/// The tangent planes are taken anew this many times, and weighed this many times on each.
const PLANES: usize = 8;
const WEIGHTS: usize = 200;

/// The nearest point to `point` on the carrier of `surface`, and the unit normal there.
/// A corner stands on the borders of its faces' patches, and the nearest point of a patch is then
/// the border, not the carrier. A carrier goes on past its patch only where that is exact: planes,
/// cylinders and cones, and any surface of revolution about its axis. A profile that is not
/// straight, and every other surface, ends where the patch does.
fn foot(surface: &NurbsSurface, point: Vec3) -> Option<(Vec3, Vec3)> {
    if let Some(on_carrier) = surface.analytic().and_then(|carrier| continued(carrier, point)) {
        return Some(on_carrier);
    }
    let found = crate::project_point_to_surface(surface, point).ok()?;
    Some((found.point, surface.normal(found.u, found.v).ok()?))
}

/// How far `point` lies past the border of a `surface` that cannot be continued: its nearest point is
/// then on the border and not below it, and its distance says where the patch ends, not how far the
/// point stands off. `None` where the nearest point is inside the patch, or the carrier goes on. A
/// seam is a border of the parameters only, and nothing lies past it.
pub(super) fn past_border(surface: &NurbsSurface, point: Vec3) -> Option<f64> {
    if surface.analytic().and_then(|carrier| continued(carrier, point)).is_some() {
        return None;
    }
    let found = crate::project_point_to_surface(surface, point).ok()?;
    let at_end = |at: f64, [start, end]: [f64; 2]| at - start <= 1e-9 * (end - start) || end - at <= 1e-9 * (end - start);
    (at_end(found.u, surface.domain_u().ok()?) || at_end(found.v, surface.domain_v().ok()?)).then_some(())?;
    let normal = surface.normal(found.u, found.v).ok()?;
    let away = point.sub(found.point);
    Some(away.sub(normal.scale(away.dot(normal))).length())
}

/// [`foot`] on a carrier that goes on exactly; `None` where it does not.
fn continued(carrier: &AnalyticSurface, point: Vec3) -> Option<(Vec3, Vec3)> {
    // On the straight profile through (`rho`, 0) and (`rho` + `out`, `up`), in the point's own meridian.
    let straight = |frame: &RevolutionFrame, rho: f64, out: f64, up: f64, base: f64| {
        let (radial, at, z) = meridian(frame, point)?;
        let t = ((at - rho) * out + (z - base) * up) / (out * out + up * up);
        let (foot, height) = (rho + t * out, base + t * up);
        // Past a cone's apex the carrier has no nearest point in this meridian.
        (foot > 0.0).then_some(())?;
        let normal = radial.scale(up).sub(frame.axis.scale(out)).normalized().ok()?;
        Some((frame.origin.add(radial.scale(foot)).add(frame.axis.scale(height)), normal))
    };
    match carrier {
        AnalyticSurface::Plane { origin, u_dir, v_dir, .. } => {
            let normal = u_dir.cross(*v_dir).normalized().ok()?;
            Some((point.sub(normal.scale(point.sub(*origin).dot(normal))), normal))
        }
        AnalyticSurface::RuledRevolution { frame, rho0, rho1, height } => straight(frame, *rho0, rho1 - rho0, *height, 0.0),
        AnalyticSurface::Revolution { frame, generatrix, .. } => {
            let mut profile = Vec::with_capacity(generatrix.control_points.len());
            for control in &generatrix.control_points {
                let d = control.point().ok()?.sub(frame.origin);
                (d.dot(frame.y_axis).abs() <= 64.0 * f64::EPSILON * d.length().max(1.0)).then_some(())?;
                profile.push((d.dot(frame.x_axis), d.dot(frame.axis)));
            }
            if let ([(r0, z0), (r1, z1)], 1) = (profile.as_slice(), generatrix.degree) {
                return straight(frame, *r0, r1 - r0, z1 - z0, *z0);
            }
            let (radial, at, z) = meridian(frame, point)?;
            let turned = frame.origin.add(frame.x_axis.scale(at)).add(frame.axis.scale(z));
            let found = crate::project_point_to_curve(generatrix, turned).ok()?;
            let [start, end] = generatrix.domain().ok()?;
            let inside = 1e-9 * (end - start);
            (found.u > start + inside && found.u < end - inside).then_some(())?;
            let foot = generatrix.evaluate(found.u).ok()?.sub(frame.origin);
            let along = generatrix.derivatives(found.u, 1).ok()?[1];
            let (out, up) = (along.dot(frame.x_axis), along.dot(frame.axis));
            let normal = radial.scale(up).sub(frame.axis.scale(out)).normalized().ok()?;
            Some((frame.origin.add(radial.scale(foot.dot(frame.x_axis))).add(frame.axis.scale(foot.dot(frame.axis))), normal))
        }
        // Whole in both directions: the patch is the carrier.
        AnalyticSurface::Sphere { .. } | AnalyticSurface::Torus { .. } => None,
    }
}

/// The direction from the axis to `point`, its distance from the axis and its height.
fn meridian(frame: &RevolutionFrame, point: Vec3) -> Option<(Vec3, f64, f64)> {
    let d = point.sub(frame.origin);
    let z = d.dot(frame.axis);
    let out = d.sub(frame.axis.scale(z));
    Some((out.normalized().ok()?, out.length(), z))
}

/// The worst distance from `point` to the carriers.
pub(super) fn worst(surfaces: &[&NurbsSurface], point: Vec3) -> Option<f64> {
    surfaces.iter().try_fold(0.0f64, |worst, surface| Some(worst.max(foot(surface, point)?.0.sub(point).length())))
}

/// How far `from` stands off the worst of the carriers of `surfaces`, the least worst distance found
/// near it, and the point that is met at. Every value tried is the distance of a real point, so the
/// least is never below what is possible. `None` where a surface cannot be read.
///
/// The least worst distance to planes is Lawson's: least squares, each plane weighed by its own
/// distance over and over, until those that hold the point apart stand equally far. A curved surface
/// is its tangent plane at the nearest point, and the plane is then taken anew from there. Where
/// faces cross at a slight angle the first point can stand farther off than the start, by the bend
/// of the faces over the way there, so the search goes on from it.
pub(super) fn nearest(surfaces: &[&NurbsSurface], from: Vec3) -> Option<(f64, f64, Vec3)> {
    let stands = worst(surfaces, from)?;
    let mut best = (stands, from);
    let mut at = from;
    for _ in 0..PLANES {
        let mut planes = Vec::with_capacity(surfaces.len());
        for surface in surfaces {
            let (point, normal) = foot(surface, at)?;
            planes.push((normal, point.sub(at).dot(normal)));
        }
        at = at.add(step(&planes)?);
        let now = worst(surfaces, at)?;
        if now < best.0 {
            best = (now, at);
        }
    }
    Some((stands, best.0, best.1))
}

/// The step to the point nearest all `planes`, each a unit normal and its height above the start.
fn step(planes: &[(Vec3, f64)]) -> Option<Vec3> {
    let farthest = |x: Vec3| planes.iter().map(|(n, d)| (n.dot(x) - d).abs()).fold(0.0, f64::max);
    let mut weights = vec![1.0 / planes.len() as f64; planes.len()];
    let mut best = (farthest(Vec3::default()), Vec3::default());
    for _ in 0..WEIGHTS {
        // The normal equations, with a trace of the identity: where the planes leave a direction
        // free, or all but free, the point stays instead of running along it.
        let mut rows = [Vec3::X.scale(1e-10), Vec3::Y.scale(1e-10), Vec3::Z.scale(1e-10)];
        let mut right = Vec3::default();
        for ((n, d), w) in planes.iter().zip(&weights) {
            rows = [rows[0].add(n.scale(w * n.x)), rows[1].add(n.scale(w * n.y)), rows[2].add(n.scale(w * n.z))];
            right = right.add(n.scale(w * d));
        }
        let [a, b, c] = rows;
        let volume = a.dot(b.cross(c));
        if !(volume.abs() > 0.0) {
            return None;
        }
        let x = b.cross(c).scale(right.x).add(c.cross(a).scale(right.y)).add(a.cross(b).scale(right.z)).scale(1.0 / volume);
        let now = farthest(x);
        if now < best.0 {
            best = (now, x);
        }
        let mut total = 0.0;
        for ((n, d), w) in planes.iter().zip(&mut weights) {
            *w *= (n.dot(x) - d).abs();
            total += *w;
        }
        // Every plane that still counts passes through the point.
        if !(total > 1e-300) {
            break;
        }
        weights.iter_mut().for_each(|w| *w /= total);
    }
    Some(best.1)
}

