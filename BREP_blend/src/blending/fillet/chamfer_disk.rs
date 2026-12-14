//! On an exposed spherical disk the section can pass near a chart
//! pole. Place both poles behind the cone and the seam on the far side
//! of the ball. The material loop must remain a disk in the new chart.
use super::*;
use crate::AnalyticSurface;
use crate::fillet::analyze::edge_and_faces;

pub(super) fn rechart(solid: &BrepSolid, point: Vec3) -> Option<BrepSolid> {
    let id = resolve_edge_by_point(solid, point).ok()?;
    let (_, faces) = edge_and_faces(solid, id).ok()?;
    let sphere = faces.iter().find(|f| matches!(f.surface.analytic(), Some(AnalyticSurface::Sphere { .. })))?;
    let cone = faces.iter().find(|f| f.id != sphere.id)?;
    let AnalyticSurface::Sphere { frame, radius } = sphere.surface.analytic()? else { return None };
    let AnalyticSurface::RuledRevolution { frame: axis, .. } = cone.surface.analytic()? else { return None };
    if !sphere.same_sense || sphere.loops.len() != 1 {
        return None;
    }
    let radial = frame.origin.sub(axis.origin);
    let out = radial.sub(axis.axis.scale(radial.dot(axis.axis))).normalized().ok()?;
    let pole = axis.axis.cross(out).normalized().ok()?;
    let chart = crate::make_sphere_brep_framed(frame.origin, *radius, pole, Some(out.scale(-1.))).ok()?;
    let target = chart.shells.first()?.faces.first()?;
    let AnalyticSurface::Sphere { frame: moved, radius: r } = target.surface.analytic()? else { return None };
    let scale = frame.origin.length().max(*radius);
    if moved.origin.sub(frame.origin).length().max((r - radius).abs()) > 16. * f64::EPSILON * scale {
        return None;
    }
    let mut disk = sphere.loops[0].clone();
    let mut cuts = Vec::new();
    disk.coedges.retain(|ce| {
        if crate::fillet::sphere_rim::is_ball_seam(solid, ce.edge_id) {
            cuts.push(ce.edge_id);
            false
        } else {
            true
        }
    });
    // Discard only the chart's own meridian pair and collapsed poles.
    // Other trims have to belong to the cone and close without a cut.
    if cuts.is_empty() || disk.coedges.is_empty() {
        return None;
    }
    let mut cut_vertices = Vec::new();
    for edge in solid.edges.iter().filter(|e| cuts.contains(&e.id)) {
        if !edge.degenerate {
            let mut sides = sphere.loops[0].coedges.iter().filter(|c| c.edge_id == edge.id);
            if sides.next()?.forward == sides.next()?.forward || sides.next().is_some() {
                return None;
            }
        }
        cut_vertices.extend([edge.start_vertex_id, edge.end_vertex_id]);
    }
    for ce in &mut disk.coedges {
        let (edge, adjacent) = edge_and_faces(solid, ce.edge_id).ok()?;
        if !adjacent.iter().any(|f| f.id == cone.id) || edge.degenerate {
            return None;
        }
        let (a, b) = (edge.t0, edge.t1);
        if [a, b] != edge.curve.domain().ok()? {
            return None;
        }
        let guide = |t: f64| {
            let p = edge.curve.evaluate(a + (b - a) * t).ok()?;
            let foot = target.surface.analytic()?.project(&target.surface, p)?;
            Some([foot.u, foot.v])
        };
        let uv = crate::blend::chain::project_piece_pcurve_within_knot_retry(
            &edge.curve, &target.surface, false, false, Some(&guide), &[],
        ).ok()?;
        if !uv.control_points.iter().all(|w| w.w > 0. && w.point().is_ok_and(|q| {
            q.x > 1e-7 && q.y > 1e-7 && q.x < 1. - 1e-7 && q.y < 1. - 1e-7
        })) {
            return None;
        }
        let [first, last] = uv.domain().ok()?;
        let rail = |t| edge.curve.evaluate(a + (t - first) * (b - a) / (last - first));
        let (miss, _, _, _) = crate::blend::track_fit::read_shipped_pcurve(
            &target.surface, &rail, &uv, first, last,
        ).ok()?;
        if !(miss <= 1e-7) {
            return None;
        }
        ce.pcurve = if ce.forward { uv } else { uv.reversed().ok()? };
    }
    // A reversed loop would retain the complement of the spherical disk.
    let area = crate::blend::chain::signed_area(&disk.coedges).ok()?;
    let full = crate::blend::chain::signed_area(&target.loops.first()?.coedges).ok()?;
    if !(area * full > 1e-10) {
        return None;
    }
    let mut changed = solid.clone();
    let patch = changed.shells.iter_mut().flat_map(|s| &mut s.faces).find(|f| f.id == sphere.id)?;
    patch.surface = target.surface.clone();
    patch.loops = vec![disk];
    changed.edges.retain(|e| !cuts.contains(&e.id));
    changed.vertices.retain(|v| !cut_vertices.contains(&v.id)
        || changed.edges.iter().any(|e| e.start_vertex_id == v.id || e.end_vertex_id == v.id));
    if crate::debug_flag!("BREP_DEBUG_CHAMFER_ROOT") {
        eprintln!("chamfer sphere disk: carried the material loop to a new chart");
    }
    changed.validate().is_empty().then_some(changed)
}
