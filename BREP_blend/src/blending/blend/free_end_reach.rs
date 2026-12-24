//! How far a straight edge's rows must run past a free end.
//!
//! The overshoot ladder is a fraction of the edge's length, at most 0.45 of
//! it. Where the edge ends on a round face met at a shallow angle the rail
//! runs on a distance set by that face and the blend's size, not by the edge:
//! an edge shorter than about twice that distance never got rows to its end.
use super::edge::boundary_edge_at_vertex;
use super::network::tangent_away_from;
use super::stations::{edge_uv_on_face, raw_normal, BlendMate};
use crate::topology::{BrepSolid, EdgeRecord, FaceRecord};
use crate::{AnalyticSurface, Vec3};

pub(crate) fn free_end_reach_on() -> bool {
    crate::switch!("BREP_FILLET_FREE_END_REACH", false)
}

/// Where the ball at the straight edge's vertex touches its two flat mates,
/// each as an offset from the vertex.
fn contacts(edge: &EdgeRecord, mates: [&BlendMate<'_>; 2], t: f64) -> Option<[Vec3; 2]> {
    let mut normals = [Vec3::default(); 2];
    for (normal, mate) in normals.iter_mut().zip(mates) {
        if !matches!(mate.face.surface.analytic(), Some(AnalyticSurface::Plane { .. })) {
            return None;
        }
        let uv = edge_uv_on_face(mate.coedge, edge, t).ok()?;
        *normal = raw_normal(&mate.face.surface, uv[0], uv[1]).ok()?;
    }
    // The centre a n1 + b n2 stands `rho` off each mate along its normal.
    let (k, [r1, r2]) = (normals[0].dot(normals[1]), mates.map(|mate| mate.rho));
    let det = 1.0 - k * k;
    if det < 1e-9 {
        return None;
    }
    let centre = normals[0].scale((r1 - k * r2) / det).add(normals[1].scale((r2 - k * r1) / det));
    Some([centre.sub(normals[0].scale(r1)), centre.sub(normals[1].scale(r2))])
}

/// The distance past the free ends of `edge`, as a fraction of its span, at
/// which the last of its rails meets its mate's end boundary; 0 where no rail
/// needs any. `free` says which of the two ends have no corner.
pub(super) fn free_end_reach(solid: &BrepSolid, edge: &EdgeRecord, first: &BlendMate<'_>, second: &BlendMate<'_>, free: [bool; 2]) -> f64 {
    if !free_end_reach_on() || super::setback::active().is_some() {
        return 0.0;
    }
    let scale = crate::solid_scale(solid);
    if edge.curve.straight_segment(1e-9 * scale).is_none() {
        return 0.0;
    }
    let mut reach = 0.0f64;
    for (slot, (vertex, t, far)) in [(edge.start_vertex_id, edge.t0, edge.t1), (edge.end_vertex_id, edge.t1, edge.t0)].into_iter().enumerate() {
        if !free[slot] {
            continue;
        }
        let (Ok(at), Ok(other)) = (edge.curve.evaluate(t), edge.curve.evaluate(far)) else { continue };
        let span = at.sub(other).length();
        let (Ok(away), Some(offsets)) = (at.sub(other).normalized(), contacts(edge, [first, second], t)) else { continue };
        for (mate, offset) in [first, second].into_iter().zip(offsets) {
            let boundary = boundary_edge_at_vertex(solid, mate.face, vertex, edge.id)
                .ok()
                .and_then(|id| solid.edges.iter().find(|candidate| candidate.id == id));
            let Some(boundary) = boundary else { continue };
            let from = at.add(offset);
            let Ok(rail) = crate::make_line(from, from.add(away.scale(4.0 * scale))) else { continue };
            let Ok(hits) = crate::intersect_curves(&rail, &boundary.curve, 1e-7) else { continue };
            let (low, high) = (boundary.t0.min(boundary.t1), boundary.t0.max(boundary.t1));
            let nearest = hits
                .into_iter()
                .filter(|hit| hit.t >= low - 1e-9 && hit.t <= high + 1e-9)
                .map(|hit| hit.point.sub(from).dot(away))
                .filter(|run| *run > 0.0)
                .min_by(f64::total_cmp);
            if let Some(run) = nearest {
                reach = reach.max(run / span);
            }
        }
    }
    if reach > *super::network::OVERSHOOTS.last().unwrap_or(&0.0) {
        super::record_count("count.network.free_end_reach", 1);
    }
    reach
}

/// Whether an edge of the body runs on smoothly from `edge` at `vertex`: a
/// mate's next boundary edge, or the crease of two rounds made on the mates.
pub(crate) fn runs_on_smoothly(solid: &BrepSolid, edge: &EdgeRecord, vertex: u64) -> bool {
    let Ok(own) = tangent_away_from(edge, vertex) else { return false };
    solid
        .edges
        .iter()
        .filter(|next| next.id != edge.id && (next.start_vertex_id == vertex || next.end_vertex_id == vertex))
        .any(|next| tangent_away_from(next, vertex).is_ok_and(|other| 1.0 + own.dot(other) <= 1e-6))
}
