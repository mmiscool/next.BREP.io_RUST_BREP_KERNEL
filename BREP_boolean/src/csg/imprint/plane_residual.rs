//! Repeated supports slow the mean projection down. A small change in
//! position can leave a large gap to a plane. Only revisit movable affine
//! junctions whose ordinary polish actually missed the residual target.

use super::{project_point_to_surface, NurbsSurface, Vec3};

const ROUND_OFF: f64 = 64.0 * f64::EPSILON;

struct Plane {
    normal: Vec3,
    offset: f64,
}

fn patch_vectors(surface: &NurbsSurface) -> Option<(Vec3, Vec3, Vec3)> {
    let a = surface.control_points[0][0].point().ok()?;
    let u = surface.control_points[1][0].point().ok()?.sub(a);
    let v = surface.control_points[0][1].point().ok()?.sub(a);
    Some((a, u, v))
}

impl Plane {
    fn at(surface: &NurbsSurface, origin: Vec3) -> Option<Self> {
        let (a, u, v) = patch_vectors(surface)?;
        let normal = u
            .normalized()
            .ok()?
            .cross(v.normalized().ok()?)
            .normalized()
            .ok()?;
        Some(Self {
            normal,
            offset: normal.dot(a.sub(origin)),
        })
    }

    fn same_as(&self, other: &Self, tolerance: f64) -> bool {
        let sign = self.normal.dot(other.normal).signum();
        let scale = tolerance.max(self.offset.abs()).max(other.offset.abs());
        self.normal.cross(other.normal).length() <= ROUND_OFF
            && (self.offset - sign * other.offset).abs() <= ROUND_OFF * scale
    }
}

// Check the unclamped coordinates first. Projection alone can miss a
// solution just outside a finite patch by clamping its foot to the rim.
fn on_patch(surface: &NurbsSurface, point: Vec3, tolerance: f64) -> Option<()> {
    let (a, u, v) = patch_vectors(surface)?;
    let n = u.cross(v);
    let d = point.sub(a);
    let inside = |x: f64| (-ROUND_OFF..=1.0 + ROUND_OFF).contains(&x);
    if !inside(d.cross(v).dot(n) / n.length_squared())
        || !inside(u.cross(d).dot(n) / n.length_squared())
    {
        return None;
    }
    (project_point_to_surface(surface, point).ok()?.distance <= tolerance).then_some(())
}

fn solve(surfaces: &[&NurbsSurface], origin: Vec3, tolerance: f64) -> Option<Vec3> {
    let mut distinct = Vec::<Plane>::new();
    for s in surfaces {
        let plane = Plane::at(s, origin)?;
        if !distinct.iter().any(|q| plane.same_as(q, tolerance)) {
            distinct.push(plane);
        }
    }
    if distinct.len() < 3 {
        return None;
    }
    // Pivot on the most transverse second normal, then on the largest
    // determinant. Unit normals make the conditioning test independent
    // of the patches' dimensions. Work about the current iterate.
    let a = &distinct[0];
    let area = |p: &Plane| a.normal.cross(p.normal).length_squared();
    let b = distinct.iter().max_by(|p, q| area(p).total_cmp(&area(q)))?;
    let ab = a.normal.cross(b.normal);
    let volume = |p: &Plane| ab.dot(p.normal).abs();
    let c = distinct
        .iter()
        .max_by(|p, q| volume(p).total_cmp(&volume(q)))?;
    let det = ab.dot(c.normal);
    if !det.is_finite() || det.abs() <= f64::EPSILON.sqrt() {
        return None;
    }
    let delta = b
        .normal
        .cross(c.normal)
        .scale(a.offset)
        .add(c.normal.cross(a.normal).scale(b.offset))
        .add(ab.scale(c.offset))
        .scale(det.recip());
    let point = origin.add(delta);
    // Duplicate planes may cover different regions. Check every original
    // patch, including any extra constraints outside the chosen triple.
    for surface in surfaces {
        on_patch(surface, point, tolerance)?;
    }
    Some(point)
}

pub(super) fn refine(
    surfaces: &[&NurbsSurface],
    before: Vec3,
    ordinary: Vec3,
    residual: f64,
    tolerance: f64,
    maximum_move: f64,
) -> Option<Vec3> {
    if residual <= tolerance || !surfaces.iter().all(|s| s.is_affine() == Ok(true)) {
        return None;
    }
    let candidate =
        solve(surfaces, ordinary, tolerance).filter(|q| q.sub(before).length() <= maximum_move);
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!(
            "plane junction: n={} residual={residual:e} tolerance={tolerance:e} candidate={candidate:?}",
            surfaces.len()
        );
    }
    candidate
}

