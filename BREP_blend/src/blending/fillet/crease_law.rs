//! Radius interpolation along the elliptical intersection of two
//! perpendicular cylinders. Preserve the edge table to avoid introducing
//! slope changes into the contacts on the curved supports.
use super::*;

fn cylinder(face: &FaceRecord) -> Option<(Vec3, Vec3, f64)> {
    use crate::AnalyticSurface;
    match face.surface.analytic()? {
        AnalyticSurface::RuledRevolution { frame, rho0, rho1, .. } => {
            ((rho0 - rho1).abs() <= 1e-12 * rho0).then_some((frame.origin, frame.axis.normalized().ok()?, *rho0))
        }
        AnalyticSurface::Revolution { frame, generatrix, .. } => {
            if generatrix.degree != 1 || generatrix.control_points.len() != 2 {
                return None;
            }
            let p = generatrix.control_points[0].point().ok()?;
            let q = generatrix.control_points[1].point().ok()?;
            let axis = frame.axis.normalized().ok()?;
            let delta = q.sub(p);
            let r = p.sub(frame.origin).cross(axis).length();
            (delta.cross(axis).length() <= 1e-12 * delta.length()).then_some((frame.origin, axis, r))
        }
        _ => None,
    }
}

fn quarter_crease(solid: &BrepSolid, point: Vec3) -> Option<()> {
    let id = resolve_edge_by_point(solid, point).ok()?;
    let (edge, mates) = super::analyze::edge_and_faces(solid, id).ok()?;
    let [first, second] = mates.as_slice() else { return None };
    let (a, u, r) = cylinder(first)?;
    let (b, v, s) = cylinder(second)?;
    let tol = 1e-9 * r;
    let normal = u.cross(v);
    if !(r > 0. && (r - s).abs() < tol && u.dot(v).abs() < 1e-10 && b.sub(a).dot(normal).abs() < tol) {
        return None;
    }
    let pin = a.add(u.scale(b.sub(a).dot(u)));
    let p = edge.curve.evaluate(edge.t0).ok()?.sub(pin);
    let q = edge.curve.evaluate(edge.t1).ok()?.sub(pin);
    // At a tangent end the common radial lies on the normal to both
    // axes. At the square end each cylinder's radial follows the other axis.
    let (tangent, square, vertex) = if p.dot(normal).abs() > q.dot(normal).abs() {
        (p, q, edge.end_vertex_id)
    } else {
        (q, p, edge.start_vertex_id)
    };
    if !(tangent.cross(normal).length() < tol && (tangent.length() - r).abs() < tol
        && square.dot(normal).abs() < tol && (square.dot(u).abs() - r).abs() < tol && (square.dot(v).abs() - r).abs() < tol) {
        return None;
    }
    // Keep the quadrant through the specified pair of endpoints.
    // On this branch the common radial coordinate and the axial
    // coordinates have fixed signs between the two limits.
    let mid = edge.curve.evaluate((edge.t0 + edge.t1) * 0.5).ok()?.sub(pin);
    if mid.dot(tangent) <= 0. || mid.dot(square) <= 0. {
        return None;
    }
    use crate::blend::edge::{boundary_edge_at_vertex, end_face_id};
    let x = boundary_edge_at_vertex(solid, first, vertex, id).ok()?;
    let y = boundary_edge_at_vertex(solid, second, vertex, id).ok()?;
    let stop = end_face_id(solid, first.id, second.id, x, y).ok()?;
    let face = solid.shells.iter().flat_map(|s| &s.faces).find(|f| f.id == stop)?;
    let (axis, _) = super::full_round::plane_of(face)?;
    (normal.cross(axis).length() < 1e-10).then_some(())
}

pub(super) fn build(
    solid: &BrepSolid,
    point: Vec3,
    edge_names: Option<&[String]>,
    link: &ChainLink,
    law: &crate::law::RadiusLaw,
    name: Option<&str>,
    entry: &str,
) -> Option<BrepSolid> {
    let (a, b) = law.linear_ends()?;
    if !(a > 0.0 && b > 0.0 && (a - b).abs() > 1e-12 * (1.0 + a.max(b))) {
        return None;
    }
    quarter_crease(solid, point)?;
    // On an isolated edge the law follows increasing edge parameter.
    // Re-sampling the cumulative lengths on a coarser grid perturbs
    // the fitted boundary between the rolling-ball stations.
    let stops: Vec<_> = link.arc.iter().map(|&(t, length)| {
        (t, law.radius_at_fraction(length / link.length))
    }).collect();
    let body = fillet_edges_variable_impl(solid, &[point], edge_names, &[stops], false, name, entry, false).ok()?;
    if !body.validate().is_empty() {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_CREASE_LAW") {
        eprintln!("crease law: radius {a} to {b} length {} pick {point:?}", link.length);
    }
    Some(body)
}
