//! `BREP_ASSEMBLY_VERTEX_OFF_CARRIERS_REFUSED` (default off): a body whose vertex the settling pass
//! left farther off a carrier than the operands' resolution `r` is refused, not returned.
//!
//! [`super::vertices`] measures every vertex it touches against the carriers of its faces and moves
//! the ones it can. A vertex it cannot place stays where it was, and nothing after it looks again:
//! validation compares edges with vertices, not vertices with surfaces, and the volume of such a
//! body is right to rounding. Two rods end to end, one 3e-3 beside the other towards both seams,
//! came back with two joint vertices 7 `r` off a rim.
//!
//! Nothing is measured here. A vertex standing within `r` of an operand's own vertex is let be: it
//! is where the input put it, however far that is off the input's surfaces.
//! The pass lists no vertex within its own bar, 1e-7 at most by default, so on operands with a
//! diagonal under 1, where `r` is smaller than that, the refusal acts from the bar and not from `r`.
//!
//! `BREP_VERTEX_OFF_CARRIERS_COUNT` prints the worst such vertex of each body, whatever the switch.
use crate::{BrepSolid, KernelRefusal, KernelStage};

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
    let given = |id: u64| {
        let Some(vertex) = solid.vertices.iter().find(|vertex| vertex.id == id) else { return true };
        operands.iter().flat_map(|operand| &operand.vertices).any(|own| own.point.sub(vertex.point).length() <= r)
    };
    let &(id, distance) = off.iter().filter(|(id, distance)| *distance > r && !given(*id)).max_by(|a, b| a.1.total_cmp(&b.1))?;
    if count {
        eprintln!("OFFCARRIERS vertex {id} off {distance:.3e} r {r:.3e}");
    }
    on.then(|| {
        KernelRefusal::internal(
            KernelStage::Validate,
            "vertex_off_carriers",
            format!("boolean assembly: vertex {id} stands {distance:.3e} off a surface it bounds, past the resolution {r:.3e}"),
        )
    })
}
