//! Extend a turned support across a smooth parallel before solving its
//! chord. The join is allowed to replace the spline wall, never the cap.
//! Keep the requested distances attached to the original sides.
use super::*;

pub(super) fn retry(
    solid: &BrepSolid,
    points: &[Vec3],
    names: Option<&[String]>,
    distances: [f64; 2],
    name: Option<&str>,
) -> Option<BrepSolid> {
    let cap = |body: &BrepSolid, id| {
        let (edge, faces) = crate::fillet::analyze::edge_and_faces(body, id).ok()?;
        if edge.start_vertex_id != edge.end_vertex_id || faces.len() != 2 {
            return None;
        }
        let k = faces.iter().position(|face| matches!(face.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })))?;
        let wall = &faces[1 - k].surface;
        if wall.degree_v != 3 || !matches!(wall.analytic(), Some(crate::AnalyticSurface::Revolution { .. })) {
            return None;
        }
        Some((k, faces[k].id))
    };
    if points.is_empty() || (points.len() > 1 && distances[0] != distances[1]) {
        return None;
    }
    let before = points.iter().map(|p| {
        let id = resolve_edge_by_point(solid, *p).ok()?;
        let (side, plane) = cap(solid, id)?;
        Some((id, side, plane))
    }).collect::<Option<Vec<_>>>()?;
    let (_, first, common) = before[0];
    if before.iter().any(|&(_, _, face)| face != common) {
        return None;
    }
    let wall_chord = distances[1 - first];
    let local = local_cap(solid, common);
    let solid = local.as_ref().unwrap_or(solid);
    if local.is_some() {
        if let Ok(body) = chamfer_edges_asymmetric_once(solid, points, names, distances[0], distances[1], name) {
            if body.validate().is_empty() {
                return Some(body);
            }
        }
    }
    let joined = crate::fillet::revolved_support::merge_supports(solid, points, wall_chord, true)?;
    let mut d = distances;
    for (&(id, side, plane), &point) in before.iter().zip(points) {
        let (after, cap_id) = cap(&joined, id)?;
        if cap_id != plane || resolve_edge_by_point(&joined, point).ok()? != id {
            return None;
        }
        if side != after {
            d.swap(0, 1);
        }
    }
    let body = chamfer_edges_asymmetric_once(&joined, points, names, d[0], d[1], name).ok()?;
    body.validate().is_empty().then_some(body)
}

// A small annulus cut from a large plane can have UV increments at
// the chord solver's precision. Give an affine plane a chart around
// its trim hull, translating every parameter curve by the same amount.
fn local_cap(solid: &BrepSolid, id: u64) -> Option<BrepSolid> {
    let mut result = solid.clone();
    let face = result.shells.iter_mut().flat_map(|s| &mut s.faces).find(|f| f.id == id)?;
    let cap = &face.surface;
    if cap.degree_u != 1 || cap.degree_v != 1 || cap.knots_u.len() != 4 || cap.knots_v.len() != 4
        || cap.control_points.iter().flatten().any(|p| p.w != 1.)
    {
        return None;
    }
    let corner = |i: usize, j: usize| cap.control_points[i][j].point().ok();
    let twist = corner(0, 0)?.sub(corner(0, 1)?).sub(corner(1, 0)?.sub(corner(1, 1)?));
    if twist.length() > 1e-10 {
        return None;
    }
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    for ce in face.loops.iter().flat_map(|l| &l.coedges) {
        for p in &ce.pcurve.control_points {
            if !(p.w > 0.) { return None; }
            for (k, t) in [p.x / p.w, p.y / p.w].iter().copied().enumerate() {
                lo[k] = lo[k].min(t);
                hi[k] = hi[k].max(t);
            }
        }
    }
    let domains = [cap.domain_u().ok()?, cap.domain_v().ok()?];
    for k in 0..2 {
        let [a, b] = domains[k];
        let span = hi[k] - lo[k];
        if !(span > 0. && b - a > 2. * span && a <= lo[k] && hi[k] <= b) {
            return None;
        }
        lo[k] = a.max(lo[k] - 0.25 * span);
        hi[k] = b.min(hi[k] + 0.25 * span);
    }
    let knots = |k: usize| vec![0., 0., hi[k] - lo[k], hi[k] - lo[k]];
    let mut rows = Vec::new();
    for u in [lo[0], hi[0]] {
        let mut row = Vec::new();
        for v in [lo[1], hi[1]] {
            row.push(crate::Vec4::from_point(cap.evaluate(u, v).ok()?, 1.));
        }
        rows.push(row);
    }
    let chart = crate::NurbsSurface::new(1, 1, knots(0), knots(1), rows).ok()?;
    if !matches!(chart.analytic(), Some(crate::AnalyticSurface::Plane { .. })) {
        return None;
    }
    face.surface = chart;
    for ce in face.loops.iter_mut().flat_map(|l| &mut l.coedges) {
        for p in ce.pcurve.control_points_mut() {
            p.x -= lo[0] * p.w;
            p.y -= lo[1] * p.w;
        }
    }
    result.validate().is_empty().then_some(result)
}
