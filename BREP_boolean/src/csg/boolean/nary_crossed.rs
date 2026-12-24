//! One arrangement of three or more operands can weld a corner where two
//! sections meet a third surface off its true place: the body closes and
//! validates, but keeps edges far shorter than its features, and a loop
//! through them crosses itself. Taken a pair at a time the same operands meet
//! cleanly. The pairwise body answers only where its corners and edges
//! stand on the operands, it is valid, no loop of it crosses itself and it holds
//! the same volume; else the arrangement's stands.
use super::{
    boolean_operation, perturb_in_place::{faces_of, on_face, EDGE_SAMPLES}, without_perturbation, BooleanOperation,
    BooleanOptions,
};
use crate::BrepSolid;

/// An edge this many resolutions long or less may be what a weld off its
/// place left (the case above: 2.5 to 26). Only then is the body scanned: the
/// scan costs several times a small cut.
const WELD_LEFTOVER: f64 = 100.0;

fn has_a_leftover(solid: &BrepSolid, r: f64) -> bool {
    let at: std::collections::BTreeMap<u64, crate::Vec3> = solid.vertices.iter().map(|vertex| (vertex.id, vertex.point)).collect();
    solid.edges.iter().filter(|edge| !edge.degenerate && edge.start_vertex_id != edge.end_vertex_id).any(|edge| {
        match (at.get(&edge.start_vertex_id), at.get(&edge.end_vertex_id)) {
            (Some(a), Some(b)) => a.sub(*b).length() <= WELD_LEFTOVER * r,
            _ => false,
        }
    })
}

pub(super) fn pairwise(
    arranged: &BrepSolid,
    operands: &[BrepSolid],
    operation: BooleanOperation,
    options: &BooleanOptions,
) -> Option<BrepSolid> {
    if operands.len() < 3 || !crate::switch!("BREP_NARY_CROSSED_LOOP_PAIRWISE", false) {
        return None;
    }
    let r = brep_topology::Resolution::of(&operands.iter().collect::<Vec<_>>())?.r;
    if !has_a_leftover(arranged, r) || !crate::loop_self_crossings(arranged).is_flagged() {
        return None;
    }
    let answer = in_place(arranged, operands, operation, options, r);
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        match &answer {
            Ok(_) => eprintln!("nary crossed loop: {} operands taken pairwise", operands.len()),
            Err(why) => eprintln!("nary crossed loop: the arrangement stands: {why}"),
        }
    }
    answer.ok()
}

fn in_place(
    arranged: &BrepSolid,
    operands: &[BrepSolid],
    operation: BooleanOperation,
    options: &BooleanOptions,
    r: f64,
) -> Result<BrepSolid, String> {
    // Where the operands stand: a perturbed step would move the answer.
    let whole = without_perturbation(|| {
        operands[1..].iter().try_fold(operands[0].clone(), |whole, operand| {
            boolean_operation(&whole, operand, operation, options).map_err(|error| error.to_string())
        })
    })?;
    let crossings = crate::loop_self_crossings(&whole);
    if crossings.is_flagged() || !crossings.unreadable.is_empty() || !whole.validate().is_empty() {
        return Err("the pairwise body is not sound".into());
    }
    // Read against the operands themselves, so that no step's drift adds up.
    let faces: Vec<_> = operands.iter().flat_map(faces_of).collect();
    let stands = |point| faces.iter().any(|face| on_face(face, point, r));
    if whole.vertices.iter().any(|vertex| !stands(vertex.point)) {
        return Err("a corner stands off the operands".into());
    }
    for edge in &whole.edges {
        for step in 1..=EDGE_SAMPLES {
            let t = edge.t0 + (edge.t1 - edge.t0) * step as f64 / (EDGE_SAMPLES + 1) as f64;
            if !stands(edge.curve.evaluate(t)?) {
                return Err(format!("edge {} runs off the operands", edge.id));
            }
        }
    }
    let old = crate::solid_mass_properties(arranged)?;
    let new = crate::solid_mass_properties(&whole)?;
    if !((new.volume - old.volume).abs() <= r * new.surface_area) {
        return Err(format!("volume {} for {}", new.volume, old.volume));
    }
    Ok(whole)
}

