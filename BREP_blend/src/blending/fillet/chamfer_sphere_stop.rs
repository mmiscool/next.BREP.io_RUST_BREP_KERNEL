//! A tangent walk on a sphere can include the meridian seam at
//! the end of a rim. Only a true sphere seam may be skipped. All
//! remaining edges must belong to a single plane/sphere intersection.
use super::*;
use crate::fillet::{analyze, sphere_rim};

pub(super) fn retry(
    solid: &BrepSolid,
    points: &[Vec3],
    distances: [f64; 2],
    name: Option<&str>,
) -> Option<BrepSolid> {
    if !sphere_rim::sphere_rim_on() || distances[0] != distances[1] {
        return None;
    }
    let ids = points.iter().map(|p| resolve_edge_by_point(solid, *p).ok()).collect::<Option<Vec<_>>>()?;
    let (seams, rim): (Vec<_>, Vec<_>) = ids.into_iter().partition(|&id| sphere_rim::is_ball_seam(solid, id));
    let id = *rim.first()?;
    let (edge, faces) = analyze::edge_and_faces(solid, id).ok()?;
    if edge.start_vertex_id == edge.end_vertex_id || faces.len() != 2
        || !faces.iter().any(|f| matches!(f.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })))
    {
        return None;
    }
    for seam in seams {
        let (seam, _) = analyze::edge_and_faces(solid, seam).ok()?;
        let ends = [seam.start_vertex_id, seam.end_vertex_id];
        if !solid.edges.iter().any(|e| rim.contains(&e.id)
            && (ends.contains(&e.start_vertex_id) || ends.contains(&e.end_vertex_id))) {
            return None;
        }
    }
    let shape = sphere_rim::Shape::Chamfer { faces: [faces[0].id, faces[1].id], distances };
    let body = crate::fillet::chamfer_extent::chamfer_section::on_circle(|| {
        sphere_rim::build_run(solid, id, &rim, shape, name)
    })?;
    body.validate().is_empty().then_some(body)
}
