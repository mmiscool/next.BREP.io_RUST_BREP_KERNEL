//! Exact solid operations used by the offline weld fixture check.
use crate::model::{Bounds3, LinkShape, Point3, RigidTransform};
use brep_kernel::{AffineTransform, BrepSolid, Vec3};

fn vec3(p: Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

fn point(p: Vec3) -> Point3 {
    Point3::new(p.x, p.y, p.z)
}

pub(crate) fn transform(solid: &BrepSolid, pose: RigidTransform) -> Result<BrepSolid, String> {
    let [x, y, z] = pose.rotation;
    let t = pose.translation;
    let matrix = AffineTransform::new([
        x[0], x[1], x[2], t.x, y[0], y[1], y[2], t.y, z[0], z[1], z[2], t.z, 0., 0., 0., 1.,
    ])?;
    brep_kernel::transform_brep(solid, matrix, false)
}

pub(crate) fn control_envelope(
    solid: &BrepSolid,
    origin: Point3,
    direction: Point3,
) -> Result<(Bounds3, f64), String> {
    let vertices = solid.vertices.iter().map(|v| Ok(point(v.point)));
    let controls = solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .flat_map(|face| face.surface.control_points.iter().flatten())
        .map(|control| {
            if !control.w.is_finite() || control.w <= 0. {
                return Err("surface control hull has an invalid weight".into());
            }
            control.point().map(point)
        });
    let mut bounds = Bounds3::empty();
    let mut radius: f64 = 0.;
    for p in vertices.chain(controls) {
        let p = p?;
        if !p.is_finite() {
            return Err("no finite solid envelope".into());
        }
        bounds.include(p);
        // The radial norm is convex in the positive-weight control hull.
        radius = radius.max(p.sub(origin).cross(direction).length());
    }
    if bounds.is_empty() || !radius.is_finite() {
        return Err("no finite solid envelope".into());
    }
    Ok((bounds, radius))
}

pub(crate) fn link_shape(shape: &LinkShape) -> Result<BrepSolid, String> {
    match *shape {
        LinkShape::Box { min, max } => {
            let size = max.sub(min);
            brep_kernel::make_box_brep(vec3(min), size.x, size.y, size.z)
        }
        LinkShape::Cylinder {
            base,
            axis,
            radius,
            height,
        } => brep_kernel::make_cylinder_brep(vec3(base), vec3(axis), radius, height),
    }
}

pub(crate) struct Measurement {
    pub gap: f64,
    pub volume: f64,
    pub point_on_second: Option<Point3>,
}

pub(crate) fn measure(
    first: (&BrepSolid, Option<RigidTransform>),
    second: (&BrepSolid, Option<RigidTransform>),
    clearance: f64,
    tolerance: f64,
) -> Result<Measurement, String> {
    let a = first.1.map(|pose| transform(first.0, pose)).transpose()?;
    let b = second.1.map(|pose| transform(second.0, pose)).transpose()?;
    let (a, b) = (
        a.as_ref().unwrap_or(first.0),
        b.as_ref().unwrap_or(second.0),
    );
    let measured = brep_kernel::solid_interference(a, b, tolerance).map_err(|e| e.to_string())?;
    if !measured.gap.is_finite() || !measured.volume.is_finite() {
        return Err("exact solid query returned no finite measurement".into());
    }
    let point_on_second = if measured.volume > 0. || measured.gap <= clearance + tolerance {
        contact(a, b, clearance, tolerance, measured.volume > 0.).map(point)
    } else {
        None
    };
    Ok(Measurement {
        gap: measured.gap,
        volume: measured.volume,
        point_on_second,
    })
}

fn contact(
    a: &BrepSolid,
    b: &BrepSolid,
    clearance: f64,
    tolerance: f64,
    overlap: bool,
) -> Option<Vec3> {
    for (from, to, from_is_obstacle) in [(a, b, false), (b, a, true)] {
        let points: Vec<_> = from.vertices.iter().map(|v| v.point).collect();
        if let Ok(witnesses) = brep_kernel::solid_closest_points(to, &points, tolerance) {
            if let Some((p, q)) = points
                .into_iter()
                .zip(witnesses)
                .find(|(p, q)| p.sub(*q).length() <= clearance + tolerance)
            {
                return Some(if from_is_obstacle { p } else { q });
            }
        }
    }
    if overlap {
        let common = brep_kernel::boolean_operation(
            a,
            b,
            brep_kernel::BooleanOperation::Intersect,
            &Default::default(),
        )
        .ok()?;
        // Select an actual point of the intersection on the obstacle boundary.
        let points: Vec<_> = common.vertices.iter().map(|v| v.point).collect();
        return points.into_iter().find_map(|p| {
            let foot = brep_kernel::nearest_boundary_point(b, p, tolerance).ok()??;
            (foot.distance <= tolerance).then_some(foot.point)
        });
    }
    None
}
