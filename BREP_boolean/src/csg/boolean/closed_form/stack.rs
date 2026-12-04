//! Two whole cylinders on one axis, one standing on the other: their union.
//! The touching caps lie in one plane; the smaller is wholly inside the
//! larger, so the smaller cap goes, the larger keeps its rim and gains the
//! smaller's rim as a hole, and every other face, edge and name of both
//! stays as it was.
//!
//! Declined: axes not one line, ends that overlap, leave a gap or meet within
//! the margin but not exactly, and radii within the margin of each other
//! (equal radii would join the two sides into one face).
use super::through_hole::{in_plane, recognise, Drill};
use super::{Built, Decline};
use crate::topology::{BrepSolid, CoedgeRecord, LoopRecord};
use crate::{AnalyticSurface, KernelTolerances};

pub(super) fn unite(first: &BrepSolid, second: &BrepSolid, policy: &KernelTolerances) -> Result<Built, Decline> {
    recognise(first)?;
    recognise(second)?;
    let (first, second) = super::super::prepared_operands(first, second, policy).map_err(|_| "operand preparation refuses")?;
    let (a, b) = (recognise(&first)?, recognise(&second)?);
    let scale = a.radius.max(b.radius).max(a.height).max(b.height);
    let (exact, margin) = (1e-10 * scale, (1e3 * policy.sew_search).max(1e-4 * scale));
    let along = a.axis.dot(b.axis);
    if along.abs() < 1.0 - 1e-12 || a.radial(b.base).length() > exact {
        return Err("the cylinders are not on one axis");
    }
    if (a.radius - b.radius).abs() <= margin {
        return Err("the radii are within the margin of each other");
    }
    // The second cylinder's ends along the first's axis, by its own end index.
    let b_ends = [a.axial(b.base), a.axial(b.base) + along.signum() * b.height];
    // Which end of each meets the other: the second stands on the first's
    // top, or hangs from its bottom.
    let b_low = usize::from(b_ends[1] < b_ends[0]);
    let (a_end, b_end) = if (b_ends[b_low] - a.height).abs() <= exact {
        (1, b_low)
    } else if b_ends[1 - b_low].abs() <= exact {
        (0, 1 - b_low)
    } else {
        return Err("the cylinders do not stand end on end");
    };
    const BUILD: Decline = "the stack's geometry does not build";
    // The second operand's ids follow the first's.
    let top = |solid: &BrepSolid| {
        let faces = solid.shells.iter().flat_map(|shell| &shell.faces);
        solid
            .vertices
            .iter()
            .map(|vertex| vertex.id)
            .chain(solid.edges.iter().map(|edge| edge.id))
            .chain(faces.map(|face| face.id))
            .max()
            .unwrap_or(0)
    };
    let shift = top(&first) + 1;
    let a_larger = a.radius > b.radius;
    let (kept, dropped, dropped_shift): (&Drill, &Drill, u64) = if a_larger { (&a, &b, shift) } else { (&b, &a, 0) };
    let (kept_end, dropped_end) = if a_larger { (a_end, b_end) } else { (b_end, a_end) };
    let (kept_cap, _) = kept.caps[kept_end];
    let (dropped_cap, rim) = dropped.caps[dropped_end];
    let Some(AnalyticSurface::Plane { origin, u_dir, v_dir, .. }) = kept_cap.surface.analytic() else { return Err(BUILD) };
    // The smaller rim, walked the way its own cap walked it: that cap faced
    // the other way, so on the larger cap this is a hole's direction.
    let [ring] = dropped_cap.loops.as_slice() else { return Err(BUILD) };
    let [coedge] = ring.coedges.as_slice() else { return Err(BUILD) };
    let flat = in_plane(&rim.curve, *origin, *u_dir, *v_dir)?;
    let hole = LoopRecord {
        id: 0,
        coedges: vec![CoedgeRecord {
            id: 0,
            edge_id: rim.id + dropped_shift,
            forward: coedge.forward,
            pcurve: if coedge.forward { flat } else { flat.reversed().map_err(|_| BUILD)? },
        }],
    };
    let (kept_cap_id, dropped_cap_id) = (kept_cap.id, dropped_cap.id);
    let mut result = first.clone();
    let mut moved = second.clone();
    for vertex in &mut moved.vertices {
        vertex.id += shift;
    }
    for edge in &mut moved.edges {
        edge.id += shift;
        edge.start_vertex_id += shift;
        edge.end_vertex_id += shift;
    }
    for face in &mut moved.shells[0].faces {
        face.id += shift;
        for coedge in face.loops.iter_mut().flat_map(|ring| &mut ring.coedges) {
            coedge.edge_id += shift;
        }
    }
    let from_first = result.shells[0].faces.len() - usize::from(!a_larger);
    let (kept_id, dropped_id) = if a_larger { (kept_cap_id, dropped_cap_id + shift) } else { (kept_cap_id + shift, dropped_cap_id) };
    result.vertices.extend(moved.vertices);
    result.edges.extend(moved.edges);
    result.shells[0].faces.extend(moved.shells.remove(0).faces);
    result.shells[0].faces.retain(|face| face.id != dropped_id);
    let cap = result.shells[0].faces.iter_mut().find(|face| face.id == kept_id).ok_or(BUILD)?;
    cap.loops.push(hole);
    let kept_index = result.shells[0].faces.iter().position(|face| face.id == kept_id).ok_or(BUILD)?;
    super::renumber(&mut result);
    result.mass_properties_cache = Default::default();
    super::super::refresh_derived_genus(&mut result);
    let faces = &result.shells[0].faces;
    let touched = [faces[kept_index].id].into_iter().collect();
    let operand_of = faces.iter().enumerate().map(|(index, face)| (face.id, u8::from(index >= from_first))).collect();
    Ok(Built { solid: result, touched, operand_of })
}
