//! A closed rim's blend whose rail lands ON the ring edge across its mate
//! face: that face is consumed whole.
//!
//! The reported part is a shelled cylinder whose 1 mm rim (an annulus between
//! r = 4 and r = 5) has both its edges filleted r = 0.5. The first blend's
//! rail is the circle r = 4.5; the second blend's rail is the same circle. The
//! closed lane rebuilt the annulus between them as a planar face of two one-
//! edge loops on coincident circles: area 2e-14, `validate()`-clean, closure
//! clean, the right volume, and drawn by the tessellator as two wild flaps.
//!
//! After the surgery each mate face is read: when it is exactly two rings, one
//! edge each, and the two edges retrace each other within [`consumed_band`]
//! (sampled in 3D under the fraction map `validate` itself reads a coedge by,
//! same or opposite direction), the face is dropped, the other user of one
//! ring is sewn onto the other ring with its sense set by the direction, and
//! the ring's vertex is merged. Pcurves stay: a coedge's pcurve runs in its
//! own traversal direction, and that traversal does not move in 3D.
//!
//! A bore as long as a chamfer's setback is the same face with a seam: one
//! loop of the two rings and the seam between them, twice. The seam goes with
//! it ([`seamed_faces`]), where the rings are within the input's resolution.
//!
//! Anything else (the rings' vertices apart, a ring with more than one other
//! user, the two other users not opposing) keeps the built body unchanged,
//! and so does a snap that breaks the shell's closure.
use super::*;

/// Samples per ring for the coincidence read (fractions `k / SAMPLES`).
const SAMPLES: usize = 64;

/// `BREP_CHAMFER_CONSUMED_FACE`: whether a face with a seam is read too, for a
/// chamfer by setbacks. Default OFF until promoted.
pub(super) fn seamed_faces() -> bool {
    crate::blend::setback::active().is_some() && crate::switch!("BREP_CHAMFER_CONSUMED_FACE", false)
}

struct RingCollapse {
    face_id: u64,
    /// The face's own seam between the rings, dropped with it.
    seam: Option<u64>,
    keep_edge: u64,
    drop_edge: u64,
    /// The dropped ring's other user: (face id, loop index, coedge index).
    user: (u64, usize, usize),
    /// That user's sense on the kept edge.
    user_forward: bool,
    keep_vertex: u64,
    drop_vertex: u64,
    deviation: f64,
}

/// Collapse every face in `face_ids` that the blend left as two coincident
/// rings. `input` is the solid before the blend (its band and its closure).
pub(super) fn collapse_coincident_rings(input: &BrepSolid, mut result: BrepSolid, face_ids: [u64; 2]) -> Result<BrepSolid, KernelRefusal> {
    let bands = Bands {
        rings: super::super::consumed_band(input),
        seamed: seamed_faces().then(|| crate::Resolution::of(&[input])).flatten().map_or(0.0, |resolution| resolution.r),
    };
    for face_id in face_ids {
        let Some(plan) = plan(&result, face_id, &bands)? else {
            continue;
        };
        let before = result.clone();
        apply(&mut result, &plan);
        if super::super::check_snap_closure(&before, &result, plan.deviation).is_err() {
            result = before;
            continue;
        }
        crate::blend::record_count("count.closed.ring_collapse", 1);
    }
    Ok(result)
}

/// The face's two rings and the seam between them, if it has one.
fn rings(face: &FaceRecord) -> Option<(u64, u64, Option<u64>)> {
    match &face.loops[..] {
        [a, b] if a.coedges.len() == 1 && b.coedges.len() == 1 => {
            let (a, b) = (a.coedges[0].edge_id, b.coedges[0].edge_id);
            (a != b).then_some((a, b, None))
        }
        [ring] if ring.coedges.len() == 4 && seamed_faces() => {
            let ids: Vec<u64> = ring.coedges.iter().map(|coedge| coedge.edge_id).collect();
            // Ring, seam, ring, seam, from either.
            match ids[..] {
                [a, seam, b, again] | [seam, a, again, b] if seam == again && a != b && a != seam && b != seam => Some((a, b, Some(seam))),
                _ => None,
            }
        }
        _ => None,
    }
}

/// How near two rings stand for the face between them to be none.
struct Bands {
    /// A face of two loops: the sliver tolerance, 4e-7 at least.
    rings: f64,
    /// A face with a seam: the input's resolution. The sliver tolerance's
    /// floor is wider than that on a part under 4 across, where it would
    /// take a face the part resolves.
    seamed: f64,
}

fn plan(solid: &BrepSolid, face_id: u64, bands: &Bands) -> Result<Option<RingCollapse>, KernelRefusal> {
    let Some(face) = solid.shells.iter().flat_map(|shell| &shell.faces).find(|face| face.id == face_id) else {
        return Ok(None);
    };
    let Some((first, second, seam)) = rings(face) else { return Ok(None) };
    // Keep the older edge: the one an earlier feature already named.
    let (keep_id, drop_id) = (first.min(second), first.max(second));
    let edge = |id: u64| solid.edges.iter().find(|edge| edge.id == id);
    let (Some(keep), Some(drop)) = (edge(keep_id), edge(drop_id)) else {
        return Ok(None);
    };
    for ring in [keep, drop] {
        if ring.degenerate || ring.start_vertex_id != ring.end_vertex_id || !(ring.t1 > ring.t0) {
            return Ok(None);
        }
    }
    // Each ring has exactly one other user, on another face.
    let other_user = |edge_id: u64| -> Option<(u64, usize, usize, bool)> {
        let mut found = None;
        for other in solid.shells.iter().flat_map(|shell| &shell.faces) {
            for (loop_index, loop_record) in other.loops.iter().enumerate() {
                for (coedge_index, coedge) in loop_record.coedges.iter().enumerate() {
                    if coedge.edge_id != edge_id || other.id == face_id {
                        continue;
                    }
                    if found.is_some() {
                        return None;
                    }
                    found = Some((other.id, loop_index, coedge_index, coedge.forward));
                }
            }
        }
        found
    };
    let (Some(keep_user), Some(drop_user)) = (other_user(keep_id), other_user(drop_id)) else {
        return Ok(None);
    };
    if keep_user.0 == drop_user.0 {
        return Ok(None);
    }
    // The two rings retrace each other, read by fraction the way `validate`
    // reads a coedge: the same direction, or the opposite one. Fraction 0
    // and 1 are the rings' own vertex, so this also places the vertices.
    let at = |ring: &EdgeRecord, fraction: f64| ring.curve.evaluate(ring.t0 + (ring.t1 - ring.t0) * fraction).or_refuse(KernelStage::Refine, "evaluate");
    let (mut same, mut opposite) = (0.0f64, 0.0f64);
    for sample in 0..=SAMPLES {
        let fraction = sample as f64 / SAMPLES as f64;
        let on_drop = at(drop, fraction)?;
        same = same.max(on_drop.sub(at(keep, fraction)?).length());
        opposite = opposite.max(on_drop.sub(at(keep, 1.0 - fraction)?).length());
    }
    let reversed = opposite < same;
    let deviation = same.min(opposite);
    if !(deviation <= if seam.is_some() { bands.seamed } else { bands.rings }) {
        return Ok(None);
    }
    // The sewn user must oppose the kept ring's own other user.
    let user_forward = drop_user.3 != reversed;
    if user_forward == keep_user.3 {
        return Ok(None);
    }
    Ok(Some(RingCollapse {
        face_id,
        seam,
        keep_edge: keep_id,
        drop_edge: drop_id,
        user: (drop_user.0, drop_user.1, drop_user.2),
        user_forward,
        keep_vertex: keep.start_vertex_id,
        drop_vertex: drop.start_vertex_id,
        deviation,
    }))
}

fn apply(solid: &mut BrepSolid, plan: &RingCollapse) {
    for shell in &mut solid.shells {
        shell.faces.retain(|face| face.id != plan.face_id);
        for face in &mut shell.faces {
            if face.id != plan.user.0 {
                continue;
            }
            let coedge = &mut face.loops[plan.user.1].coedges[plan.user.2];
            coedge.edge_id = plan.keep_edge;
            coedge.forward = plan.user_forward;
        }
    }
    solid.edges.retain(|edge| edge.id != plan.drop_edge && Some(edge.id) != plan.seam);
    if plan.drop_vertex != plan.keep_vertex {
        for edge in &mut solid.edges {
            if edge.start_vertex_id == plan.drop_vertex {
                edge.start_vertex_id = plan.keep_vertex;
            }
            if edge.end_vertex_id == plan.drop_vertex {
                edge.end_vertex_id = plan.keep_vertex;
            }
        }
        solid.vertices.retain(|vertex| vertex.id != plan.drop_vertex);
    }
}
