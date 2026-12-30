//! Exact solid operations used by the offline weld fixture check.
use crate::model::{Bounds3, LinkShape, Point3, RigidTransform};
use brep_kernel::{AffineTransform, BrepSolid, FaceRecord, KnotDirection, NurbsSurface, Vec3};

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
    envelope(solid, origin, direction, false)
}

/// A tighter control hull for a deposit that will be rotated through an arc.
/// Knot insertion preserves the carrier and can pull its control hull
/// substantially closer to a round wall. Trim extensions retain their bounds.
pub(crate) fn deposit_radius(solid: &BrepSolid, origin: Point3, direction: Point3) -> Option<f64> {
    envelope(solid, origin, direction, true).ok().map(|(_, radius)| radius)
}

fn envelope(
    solid: &BrepSolid,
    origin: Point3,
    direction: Point3,
    refine: bool,
) -> Result<(Bounds3, f64), String> {
    let mut bounds = Bounds3::empty();
    let mut radius: f64 = 0.;
    let mut include = |p: Point3| {
        if !p.is_finite() {
            return Err("no finite solid envelope".to_string());
        }
        bounds.include(p);
        // The radial norm is convex, so the hull's corners bound it.
        radius = radius.max(p.sub(origin).cross(direction).length());
        Ok(())
    };
    for vertex in &solid.vertices {
        include(point(vertex.point))?;
    }
    for face in solid.shells.iter().flat_map(|shell| &shell.faces) {
        let refined = if refine { refine_carrier(&face.surface) } else { None };
        let carrier = refined.as_ref().unwrap_or(&face.surface);
        for control in carrier.control_points.iter().flatten() {
            if !control.w.is_finite() || control.w <= 0. {
                return Err("surface control hull has an invalid weight".into());
            }
            include(point(control.point()?))?;
        }
        if let Some(corners) = trim_extension_corners(face)? {
            for corner in corners {
                include(point(corner))?;
            }
        }
    }
    if bounds.is_empty() || !radius.is_finite() {
        return Err("no finite solid envelope".into());
    }
    Ok((bounds, radius))
}

fn refine_carrier(surface: &NurbsSurface) -> Option<NurbsSurface> {
    let mids = |knots: &[f64], degree: usize| {
        if degree < 2 {
            return Vec::new();
        }
        knots[degree..knots.len() - degree].windows(2)
            .filter(|span| span[1] > span[0])
            .map(|span| span[0] + (span[1] - span[0]) * 0.5)
            .collect()
    };
    let u = mids(&surface.knots_u, surface.degree_u);
    let v = mids(&surface.knots_v, surface.degree_v);
    if u.len() + v.len() > 64 || u.is_empty() && v.is_empty() {
        return None;
    }
    let refined = surface.refine_knots(KnotDirection::U, &u).ok()?;
    refined.refine_knots(KnotDirection::V, &v).ok()
}

/// A positive-weight carrier hull covers its stored chart. Trims can also
/// wrap a seam or ask the kernel for the extension past an open chart edge.
fn trim_extension_corners(face: &FaceRecord) -> Result<Option<[Vec3; 4]>, String> {
    let surface = &face.surface;
    let domain = [surface.domain_u()?, surface.domain_v()?];
    let mut range = domain;
    for trim in face.loops.iter().flat_map(|ring| &ring.coedges) {
        for control in &trim.pcurve.control_points {
            if !control.w.is_finite() || control.w <= 0. {
                return Err(format!("face {} has an invalid trim weight", face.id));
            }
            let uv = control.point()?;
            for (uv, [low, high]) in [uv.x, uv.y].into_iter().zip(&mut range) {
                if !uv.is_finite() {
                    return Err(format!("face {} has a nonfinite trim", face.id));
                }
                *low = (*low).min(uv);
                *high = (*high).max(uv);
            }
        }
    }
    if range == domain {
        return Ok(None);
    }
    let (closed_u, closed_v) = surface.closed_directions()?;
    for (axis, wraps) in [closed_u, closed_v].into_iter().enumerate() {
        if wraps {
            range[axis] = domain[axis];
        }
    }
    if range == domain {
        return Ok(None);
    }
    let net = &surface.control_points;
    if surface.degree_u != 1 || surface.degree_v != 1 || net.len() != 2
        || net.iter().any(|row| row.len() != 2)
        || net.iter().flatten().any(|control| control.w != net[0][0].w)
    {
        return Err(format!("face {} has a trim outside the bounded surface chart", face.id));
    }
    // On a single equal-weight bilinear patch the kernel extends the same
    // polynomial. Its image over the expanded rectangle is in this hull.
    let [[u0, u1], [v0, v1]] = range;
    Ok(Some([
        surface.evaluate_extended(u0, v0)?,
        surface.evaluate_extended(u0, v1)?,
        surface.evaluate_extended(u1, v0)?,
        surface.evaluate_extended(u1, v1)?,
    ]))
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

/// Prove the solids are separated throughout the motion allowance around this
/// pose. A boundary proof alone also permits one solid wholly inside another.
pub(crate) fn separated(
    first: (&BrepSolid, Option<RigidTransform>),
    second: (&BrepSolid, Option<RigidTransform>),
    distance: f64,
    tolerance: f64,
) -> Option<bool> {
    let a = first.1.map(|pose| transform(first.0, pose)).transpose().ok()?;
    let b = second.1.map(|pose| transform(second.0, pose)).transpose().ok()?;
    let (a, b) = (a.as_ref().unwrap_or(first.0), b.as_ref().unwrap_or(second.0));
    if brep_kernel::solid_separation(a, b, distance, tolerance).ok()?.0 != brep_kernel::Separation::Apart {
        return Some(false);
    }
    for (inner, outer) in [(a, b), (b, a)] {
        for shell in &inner.shells {
            let face = shell.faces.first()?;
            let uv = if let Some(edge) = face.loops.iter().flat_map(|ring| &ring.coedges).next() {
                let [start, _] = edge.pcurve.domain().ok()?;
                let uv = edge.pcurve.evaluate(start).ok()?;
                [uv.x, uv.y]
            } else {
                let [u0, u1] = face.surface.domain_u().ok()?;
                let [v0, v1] = face.surface.domain_v().ok()?;
                [u0 * 0.5 + u1 * 0.5, v0 * 0.5 + v1 * 0.5]
            };
            let point = face.surface.evaluate(uv[0], uv[1]).ok()?;
            if brep_kernel::classify_point(point, outer, tolerance).ok()?.class != brep_kernel::PointClass::Out {
                return Some(false);
            }
        }
    }
    Some(true)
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
