//! `BREP_ASSEMBLY_VERTEX_OFF_CARRIERS_REFUSED` (default off): a body with a vertex the operation put
//! in the wrong place is refused, not returned.
//!
//! [`super::vertices`] measures every vertex it touches against the carriers of its faces and moves
//! the ones it can. A vertex it cannot place stays where it was, and nothing after it looks again:
//! validation compares edges with vertices, not vertices with surfaces, and the volume of such a
//! body is right to rounding. Two rods end to end, one 3e-3 beside the other towards both seams,
//! came back with two joint vertices 7 `r` off a rim.
//!
//! What a vertex may stand off its faces is what the faces leave open: the least worst distance any
//! point has to them ([`super::nearest_corner`]), and `r` beyond it. Faces turned by a rounded angle
//! miss each other by more than `r`, and their corner is then in place. Where they miss by more than
//! [`FEATURE`] `r`, two corners that both have to stay were made one, and that is refused as well.
//! A vertex whose faces cannot be read is let be, and so is one an operand
//! brought already standing past the border of a face that cannot be continued, a spline: its
//! distance says where the face ends. A corner the operation itself put past such a border is measured
//! to the border.
//! The pass lists no vertex within its own bar, 1e-7 at most by default, so on operands with a
//! diagonal under 1, where `r` is smaller than that, the refusal acts from the bar and not from `r`.
//!
//! `BREP_VERTEX_OFF_CARRIERS_COUNT` prints every vertex listed farther than `r`, and those let be
//! at such a border, whatever the switch.
use super::nearest_corner::{nearest, past_border};
use crate::{BrepSolid, KernelRefusal, KernelStage, NurbsSurface, Vec3};

/// A feature of this many `r` stays.
pub(super) const FEATURE: f64 = 10.0;

pub(super) fn refusal(solid: &BrepSolid, off: &[(u64, f64)], operands: &[&BrepSolid]) -> Option<KernelRefusal> {
    if off.is_empty() {
        return None;
    }
    let on = crate::switch!("BREP_ASSEMBLY_VERTEX_OFF_CARRIERS_REFUSED", false);
    let count = crate::debug_flag!("BREP_VERTEX_OFF_CARRIERS_COUNT");
    if !on && !count {
        return None;
    }
    let r = brep_topology::Resolution::of(operands)?.r;
    let mut worst: Option<(u64, f64, f64)> = None;
    for &(id, _) in off.iter().filter(|(_, distance)| *distance > r) {
        // The pass measures to the faces' patches; what counts is the carriers they lie on.
        let Some((at, surfaces)) = faces_at(solid, id) else { continue };
        let past = surfaces.iter().filter_map(|surface| past_border(surface, at)).fold(0.0, f64::max);
        if past > r && brought(operands, at, past, r) {
            if count {
                eprintln!("OFFCARRIERS vertex {id} unread at a spline border, {past:.3e} ({:.1} r) past it, r {r:.3e}", past / r);
            }
            continue;
        }
        let Some((distance, least, point)) = nearest(&surfaces, at) else { continue };
        let (moved, faces) = (point.sub(at).length(), surfaces.len());
        let misplaced = distance > least + r || least > FEATURE * r;
        if count {
            eprintln!(
                "OFFCARRIERS vertex {id} off {distance:.3e} ({:.1} r) least {least:.3e} ({:.2} r) moved {moved:.3e} faces {faces} r {r:.3e} {}",
                distance / r,
                least / r,
                if misplaced { "MISPLACED" } else { "in place" }
            );
        }
        if misplaced && worst.is_none_or(|(_, before, _)| distance > before) {
            worst = Some((id, distance, least));
        }
    }
    let (id, distance, least) = worst.filter(|_| on)?;
    // The n-ary boolean tries its operands pair by pair after a refusal of the "boolean assembly".
    Some(KernelRefusal::internal(
        KernelStage::Validate,
        "vertex_off_carriers",
        format!(
            "boolean assembly: a corner of the result (vertex {id}) stands {distance:.3e} off a face it bounds, where its faces come within {least:.3e} of one point, past the resolution {r:.3e}"
        ),
    ))
}

/// Whether an operand has a corner at `at` that stands as far `past` a border of its own faces.
fn brought(operands: &[&BrepSolid], at: Vec3, past: f64, r: f64) -> bool {
    operands.iter().any(|solid| {
        solid.vertices.iter().filter(|vertex| vertex.point.sub(at).length() <= r).any(|vertex| {
            faces_at(solid, vertex.id)
                .is_some_and(|(at, surfaces)| surfaces.iter().filter_map(|surface| past_border(surface, at)).any(|own| own >= past - r))
        })
    })
}

/// Where a vertex stands, and the surfaces of the faces it bounds.
pub(super) fn faces_at(solid: &BrepSolid, id: u64) -> Option<(Vec3, Vec<&NurbsSurface>)> {
    let vertex = solid.vertices.iter().find(|vertex| vertex.id == id)?;
    let at_vertex: Vec<u64> = solid.edges.iter().filter(|e| e.start_vertex_id == id || e.end_vertex_id == id).map(|e| e.id).collect();
    let surfaces = solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .filter(|face| face.loops.iter().flat_map(|lp| &lp.coedges).any(|coedge| at_vertex.contains(&coedge.edge_id)))
        .map(|face| &face.surface)
        .collect();
    Some((vertex.point, surfaces))
}
