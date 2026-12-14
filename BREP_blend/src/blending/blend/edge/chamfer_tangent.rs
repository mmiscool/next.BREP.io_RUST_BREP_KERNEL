//! At a tangent groove the normal section has zero opening angle.
//! There is no ball bisector, but the chord on the cylinder departs
//! from its tangent plane by d²/(2R), towards the cylinder axis.
//! This gives opposite sides for the two mates. The usual distance
//! solver computes both contacts, trims the faces and checks the result.
use super::*;

pub(super) fn build(
    solid: &BrepSolid,
    edge: &EdgeRecord,
    mates: [(&FaceRecord, usize, &CoedgeRecord); 2],
    distance: f64,
    name: Option<&str>,
) -> Option<BrepSolid> {
    if edge.curve.degree != 1 || edge.start_vertex_id == edge.end_vertex_id {
        return None;
    }
    let plane = mates.iter().position(|m| matches!(m.0.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })))?;
    let (origin, axis, radius) = crate::blend::corner::cylinder_wall_carrier(&mates[1 - plane].0.surface)?;
    let t = 0.5 * (edge.t0 + edge.t1);
    let point = edge.curve.evaluate(t).ok()?;
    let tangent = edge.curve.unit_tangent(t, edge.t0, edge.t1).ok()?;
    if axis.cross(tangent).length() > 1e-9 || !(0.0 < distance && distance < radius) {
        return None;
    }
    let to_axis = origin.sub(point);
    let radial = to_axis.sub(axis.scale(to_axis.dot(axis))).normalized().ok()?;
    let mut signs = [0.0; 2];
    let mut into = [Vec3::default(); 2];
    for (i, &(face, _, coedge)) in mates.iter().enumerate() {
        let [u, v] = edge_uv_on_face(coedge, edge, t).ok()?;
        let normal = raw_normal(&face.surface, u, v).ok()?;
        if normal.cross(radial).length() > 1e-9 {
            return None;
        }
        into[i] = crate::fillet::into_face_direction(face, point, tangent, point, tangent, 0.25 * distance).ok()?;
        signs[i] = normal.dot(radial).signum() * if i == plane { distance } else { -distance };
    }
    if into[0].sub(into[1]).length() > 1e-9 {
        return None;
    }
    let [first, second] = [0, 1].map(|i| BlendMate {
        face: mates[i].0,
        loop_index: mates[i].1,
        coedge: mates[i].2,
        rho: signs[i],
    });
    let body = crate::blend::setback::chamfer_line::along(edge.id, || {
        blend_open_edge_mated(solid, edge, &first, &second, &|_| distance, Some(distance), true, name)
    }).ok()?;
    body.validate().is_empty().then_some(body)
}
