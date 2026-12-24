//! The end wall a lone blend's cutter leaves standing on the result.
//!
//! The cutter stops square to the edge. Where the edge ends on that very
//! plane the wall is the end face's own material; where it runs on smoothly
//! into an unselected neighbour the square cap is the blend's end. Anywhere
//! else the wall is a bulkhead inside the part: the blend stopped short of
//! the face it should end on, and the body is refused.
use super::analyze::{edge_and_faces, EdgeCross, EdgePath};
use super::*;
use crate::blend::free_end_reach::runs_on_smoothly;
use crate::topology::{EdgeRecord, FaceRecord};

/// A refusal where a face of `walls`, left on the result by the cutter of
/// `edge_id`, lies on no face the edge ends on and caps no smooth neighbour.
pub(super) fn check(solid: &BrepSolid, edge_id: u64, cross: &EdgeCross, walls: &[&FaceRecord], edges: &[EdgeRecord]) -> Result<(), KernelRefusal> {
    if !crate::blend::free_end_reach::free_end_reach_on() || !matches!(cross.path, EdgePath::Straight { .. }) {
        return Ok(());
    }
    let (edge, _) = edge_and_faces(solid, edge_id)?;
    let Some(r) = crate::Resolution::of(&[solid]).map(|resolution| resolution.r) else {
        return Ok(());
    };
    let ends = [(edge.start_vertex_id, edge.t0), (edge.end_vertex_id, edge.t1)];
    for wall in walls {
        let mut points = Vec::new();
        for coedge in wall.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
            let Some(bound) = edges.iter().find(|candidate| candidate.id == coedge.edge_id) else { continue };
            for k in 0..=4 {
                points.push(bound.curve.evaluate(bound.t0 + (bound.t1 - bound.t0) * k as f64 / 4.0).or_refuse(KernelStage::Validate, "end_wall")?);
            }
        }
        let Some(first) = points.first().copied() else { continue };
        let mut nearest = (f64::INFINITY, ends[0]);
        for end in ends {
            let distance = edge.curve.evaluate(end.1).or_refuse(KernelStage::Validate, "end_wall")?.sub(first).length();
            if distance < nearest.0 {
                nearest = (distance, end);
            }
        }
        let (vertex, _) = nearest.1;
        let at_vertex = |face: &&FaceRecord| {
            face.loops.iter().flat_map(|loop_record| &loop_record.coedges).any(|coedge| {
                solid.edges.iter().any(|e| e.id == coedge.edge_id && (e.start_vertex_id == vertex || e.end_vertex_id == vertex))
            })
        };
        let on = |face: &FaceRecord| {
            points.iter().all(|point| crate::blend::planar_chart::extended_foot(&face.surface, *point).is_ok_and(|foot| foot.2 <= r))
        };
        let lies_on_an_end_face = solid.shells.iter().flat_map(|shell| &shell.faces).filter(at_vertex).any(on);
        if lies_on_an_end_face || runs_on_smoothly(solid, edge, vertex) {
            continue;
        }
        crate::blend::record_count("count.cutter.end_wall_refused", 1);
        return Err(KernelRefusal::unsupported(
            KernelStage::Validate,
            "cutter_end_wall",
            format!("blend: edge {edge_id} could only be cut square at vertex {vertex}, short of the face it ends on"),
        ));
    }
    Ok(())
}
