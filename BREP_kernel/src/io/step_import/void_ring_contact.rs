//! A void can graze a cylindrical skin along a ring. A full revolution's
//! positive-weight meridian hull gives a radial bound around the common axis.
use super::*;
use crate::Vec2;
use brep_geometry::analytic_surface::RevolutionFrame;
use brep_geometry::curve::bezier_decompose_raw;

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_STEP_VOID_RING_CONTACT", false)
}

fn radial_from_axis(point: Vec3, frame: &RevolutionFrame) -> Vec3 {
    let offset = point.sub(frame.origin);
    offset.sub(frame.axis.scale(offset.dot(frame.axis)))
}

fn on_trim(face: &FaceRecord, point: Vec3, band: f64) -> Option<Vec3> {
    let foot = crate::project_point_to_surface(&face.surface, point).ok()?;
    if foot.distance > band
        || crate::parameter_point_in_face(face, Vec2 { x: foot.u, y: foot.v }, 1e-9).ok()? == crate::PolygonClass::Outside
    {
        return None;
    }
    let normal = face.surface.normal(foot.u, foot.v).ok()?;
    Some(if face.same_sense { normal } else { normal.scale(-1.0) })
}

/// Reconstruct the full revolution around the cylinder's axis and verify its
/// entire net at roundoff scale. A sampled fit or a nearby, skew axis cannot
/// certify the radial bound.
fn meridian(surface: &NurbsSurface, frame: &RevolutionFrame, band: f64) -> Option<NurbsCurve> {
    if surface.degree_u != 2 || surface.control_points.len() != 9 {
        return None;
    }
    let curve = NurbsCurve::new(surface.degree_v, surface.knots_v.clone(), surface.control_points[0].clone()).ok()?;
    let from = radial_from_axis(surface.control_points[0][0].point().ok()?, frame);
    let quarter = radial_from_axis(surface.control_points[2][0].point().ok()?, frame);
    let sense = from.cross(quarter).dot(frame.axis);
    if sense.abs() <= band * band {
        return None;
    }
    let rebuilt = crate::make_revolution(frame.origin, frame.axis.scale(sense.signum()), &curve, std::f64::consts::TAU).ok()?;
    if rebuilt.knots_u != surface.knots_u || rebuilt.knots_v != surface.knots_v {
        return None;
    }
    for (actual, expected) in surface.control_points.iter().flatten().zip(rebuilt.control_points.iter().flatten()) {
        if (actual.w - expected.w).abs() > 128.0 * f64::EPSILON * actual.w.max(expected.w)
            || actual.point().ok()?.sub(expected.point().ok()?).length() > band
        {
            return None;
        }
    }
    Some(curve)
}

fn meridian_radii(curve: &NurbsCurve, frame: &RevolutionFrame, band: f64) -> Option<Vec<f64>> {
    let radial = radial_from_axis(curve.control_points[0].point().ok()?, frame).normalized().ok()?;
    curve.control_points.iter().map(|control| {
        let offset = radial_from_axis(control.point().ok()?, frame);
        let rho = offset.dot(radial);
        (rho > band && offset.sub(radial.scale(rho)).length() <= band).then_some(rho)
    }).collect()
}

/// Bound signed distance from the cylinder in the meridian. A strict control
/// on each positive-weight span keeps the contact to isolated levels of the
/// meridian, so the revolution cannot share a cylindrical strip with the skin.
fn meridian_stays_inside(curve: &NurbsCurve, radii: &[f64], cylinder_radius: f64, inside: f64, band: f64) -> bool {
    let distances: Vec<_> = radii.iter().map(|rho| inside * (rho - cylinder_radius)).collect();
    if distances.iter().any(|gap| *gap < -band) || !distances.iter().any(|gap| gap.abs() <= band) {
        return false;
    }
    let weighted: Vec<_> = distances.iter().zip(&curve.control_points).map(|(gap, point)| {
        [gap * point.w, point.w]
    }).collect();
    let Some(spans) = bezier_decompose_raw(&curve.knots, &weighted, curve.degree, [0.0; 2], |a, b, t| {
        [a[0] * t + b[0] * (1.0 - t), a[1] * t + b[1] * (1.0 - t)]
    }) else { return false };
    spans.iter().all(|span| span.iter().any(|[gap, weight]| *gap > band * weight))
}

fn face_uses_vertex(face: &FaceRecord, vertex_id: u64, edges: &HashMap<u64, &EdgeRecord>) -> bool {
    face.loops.iter().flat_map(|loop_record| &loop_record.coedges).any(|coedge| {
        edges.get(&coedge.edge_id).is_some_and(|edge| edge.start_vertex_id == vertex_id || edge.end_vertex_id == vertex_id)
    })
}

fn against_cylinder(
    outer: &FaceRecord,
    inner: &[&FaceRecord],
    point: Vec3,
    frame: &RevolutionFrame,
    rho0: f64,
    rho1: f64,
) -> Option<()> {
    let band = 512.0 * f64::EPSILON * point.length().max(frame.origin.length()).max(rho0).max(rho1).max(1.0);
    let radial = radial_from_axis(point, frame);
    if band > 1e-9 * rho0.min(rho1) || (rho0 - rho1).abs() > band || (radial.length() - rho0).abs() > band {
        return None;
    }
    let curve = meridian(&outer.surface, frame, band)?;
    if meridian_radii(&curve, frame, band)?.iter().any(|rho| (rho - rho0).abs() > band) {
        return None;
    }
    let radial_unit = radial.normalized().ok()?;
    let skin_normal = on_trim(outer, point, band)?;
    let facing = skin_normal.dot(radial_unit);
    if facing.abs() < 1.0 - 1e-8 {
        return None;
    }
    for face in inner {
        if on_trim(face, point, band)?.dot(skin_normal) > -1.0 + 1e-8 {
            return None;
        }
        let curve = meridian(&face.surface, frame, band)?;
        let radii = meridian_radii(&curve, frame, band)?;
        if !meridian_stays_inside(&curve, &radii, rho0, -facing.signum(), band) {
            return None;
        }
    }
    Some(())
}

pub(super) fn cylindrical_void_contact(
    outer: &ShellRecord,
    inner: &ShellRecord,
    vertex_id: u64,
    point: Vec3,
    edges: &HashMap<u64, &EdgeRecord>,
) -> bool {
    let nearby: Vec<_> = inner.faces.iter().filter(|face| face_uses_vertex(face, vertex_id, edges)).collect();
    !nearby.is_empty() && outer.faces.iter().any(|face| {
        let Some(crate::AnalyticSurface::RuledRevolution { frame, rho0, rho1, .. }) = face.surface.analytic() else {
            return false;
        };
        against_cylinder(face, &nearby, point, frame, *rho0, *rho1).is_some()
    })
}

