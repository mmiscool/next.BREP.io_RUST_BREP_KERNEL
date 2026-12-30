//! The RE-SUNK CAVITY road: a pocket's faces moved, or pushed onto their
//! offset carriers, where the pocket they leave opens into another face of the
//! body — its floor carried down into a bore that runs beneath it.
//!
//! The direct roads re-solve the boundary the pocket already has, so a pocket
//! carried into a bore comes back crossing the bore's wall at every face it
//! reaches, and the acceptance's repair takes one crossing pair at a time. A
//! push takes one FACE at a time, so a floor pushed below the rounds beside it,
//! which have not moved yet, has nothing left to meet. Both answers are one
//! boolean: the body with the pocket filled in, less the pocket's own volume
//! after the edit. That volume (the PLUG) holds nothing but the pocket, so the
//! edit is made on it by the ordinary roads, all the faces it moves at once and
//! with no other feature in the way.
//!
//! It is offered only after the other roads refused. Each step is checked and
//! declines by name:
//!
//! * the pocket is the selection grown over every face it borders by that
//!   face's outer loop, until what is left around it are hole loops (the
//!   mouths) consumed whole, and a push moves every face of it (its plug is
//!   offset whole). Any other selection is not this road's question, and it
//!   answers `None`;
//! * it heals shut (`cavity_does_not_heal`), and filling it adds material: a
//!   boss is not this road's question either;
//! * the IDENTITY: the filled body less the unmoved plug is the input, in
//!   volume, area and shells (`not_a_cavity`);
//! * a pushed plug's flat lids go back on the mouths' planes
//!   (`curved_mouth`);
//! * the edited plug cuts the filled body and does not divide it
//!   (`cavity_clear_of_body`, `cavity_severs_body`).
//!
//! Names: every face carries its input id through the booleans as its name, so
//! a result face takes back the name of the input face it came from, and a face
//! that comes back in pieces gives the later ones `name_1`, `name_2`.

use super::*;
use crate::offset_retrim::plane_of_surface;
use crate::{boolean_operation, BooleanOperation, BooleanOptions, OffsetCorners};
use crate::{KernelRefusal, KernelStage};

const OP: &str = "re-sunk cavity";

/// Relative volume and area agreement of the identity check.
const MEASURE_TOLERANCE: f64 = 1e-9;

/// The edit made on the cavity's faces.
#[derive(Clone, Copy, Debug)]
pub enum CavityEdit {
    /// The selected faces carried by a translation.
    Translate(Vec3),
    /// Every face of the cavity moved this far along the body's outward normal
    /// onto its offset carrier (negative widens and deepens the cavity).
    Push(f64),
}

fn declined(what: &str, message: String) -> KernelRefusal {
    KernelRefusal::unsupported(KernelStage::Classify, what, format!("{OP}: {message}"))
}

fn faces(solid: &BrepSolid) -> impl Iterator<Item = &FaceRecord> {
    solid.shells.iter().flat_map(|shell| &shell.faces)
}

fn subtract(body: &BrepSolid, tool: &BrepSolid, label: &str) -> Result<BrepSolid, KernelRefusal> {
    boolean_operation(body, tool, BooleanOperation::Subtract, &BooleanOptions::default())
        .map_err(|error| error.with_message(|message| format!("{OP}: the {label} refused — {message}")))
}

fn measure(solid: &BrepSolid, label: &str) -> Result<(f64, f64), KernelRefusal> {
    crate::solid_mass_properties(solid)
        .map(|properties| (properties.volume, properties.surface_area))
        .map_err(|error| declined("volume", format!("the {label} cannot be measured: {error}")))
}

/// The selection grown to the whole cavity: a face the cavity borders along its
/// OUTER loop is a wall of it; one it borders along a hole loop is the face it
/// opens through. `None` where the faces around it are not left by whole hole
/// loops.
fn whole_cavity(solid: &BrepSolid, selected: &[u64]) -> Option<HashSet<u64>> {
    let mut cavity: HashSet<u64> = selected.iter().copied().collect();
    if faces(solid).filter(|face| cavity.contains(&face.id)).count() != cavity.len() {
        return None;
    }
    loop {
        let edges: HashSet<u64> = faces(solid)
            .filter(|face| cavity.contains(&face.id))
            .flat_map(|face| face.loops.iter().flat_map(|lp| lp.coedges.iter().map(|coedge| coedge.edge_id)))
            .collect();
        let touched = |lp: &LoopRecord| lp.coedges.iter().any(|coedge| edges.contains(&coedge.edge_id));
        let around = || faces(solid).filter(|face| !cavity.contains(&face.id));
        let walls: Vec<u64> = around().filter(|face| face.loops.first().is_some_and(touched)).map(|face| face.id).collect();
        if !walls.is_empty() {
            cavity.extend(walls);
            continue;
        }
        let mut mouths = around().flat_map(|face| &face.loops).filter(|lp| touched(lp)).peekable();
        let whole = mouths.peek().is_some() && mouths.all(|lp| lp.coedges.iter().all(|coedge| edges.contains(&coedge.edge_id)));
        return whole.then_some(cavity);
    }
}

/// Make `edit` on `selected`, faces of a cavity, by re-sinking the cavity's own
/// volume. See the module comment for what it checks; `None` where the selection
/// is not a pocket's.
pub fn resink_cavity(solid: &BrepSolid, selected: &[u64], edit: CavityEdit) -> Option<Result<BrepSolid, KernelRefusal>> {
    let cavity = whole_cavity(solid, selected)?;
    if matches!(edit, CavityEdit::Push(_)) && !cavity.iter().all(|id| selected.contains(id)) {
        return None;
    }
    resink(solid, selected, &cavity, edit).transpose()
}

fn resink(solid: &BrepSolid, selected: &[u64], cavity: &HashSet<u64>, edit: CavityEdit) -> Result<Option<BrepSolid>, KernelRefusal> {
    // Every face named by its own id, so each piece below says where it is from.
    let mut keyed = solid.clone();
    for face in keyed.shells.iter_mut().flat_map(|shell| &mut shell.faces) {
        face.name = Some(format!("#{}", face.id));
    }
    let source = |face: &FaceRecord| -> Option<u64> {
        let key = face.name.as_deref()?.strip_prefix('#')?;
        key.split('_').next()?.parse().ok()
    };
    let ids: Vec<u64> = faces(solid).map(|face| face.id).filter(|id| cavity.contains(id)).collect();
    let filled = crate::delete_faces_and_heal(&keyed, &ids)
        .map_err(|error| declined("cavity_does_not_heal", format!("the pocket does not heal shut — {error}")))?;
    let (volume, area) = measure(solid, "input body")?;
    let (filled_volume, _) = measure(&filled, "filled body")?;
    if filled_volume - volume <= MEASURE_TOLERANCE * volume {
        // A boss stands in a hole loop of its base too.
        return Ok(None);
    }
    let plug = subtract(&filled, &keyed, "pocket's volume")?;
    let (again_volume, again_area) = {
        let again = subtract(&filled, &plug, "identity cut")?;
        if again.shells.len() != solid.shells.len() {
            return Err(declined("not_a_cavity", "the filled body less the pocket's volume is not the input".into()));
        }
        measure(&again, "identity cut")?
    };
    if (again_volume - volume).abs() > MEASURE_TOLERANCE * volume || (again_area - area).abs() > MEASURE_TOLERANCE * area {
        return Err(declined("not_a_cavity", "the filled body less the pocket's volume is not the input".into()));
    }

    let of = |body: &BrepSolid, wanted: &dyn Fn(Option<u64>) -> bool| -> Vec<u64> {
        faces(body).filter(|face| wanted(source(face))).map(|face| face.id).collect()
    };
    let refused = |error: KernelRefusal| error.with_message(|message| format!("{OP}: the pocket's volume could not be edited — {message}"));
    let tool = match edit {
        CavityEdit::Translate(translation) => {
            let moving = of(&plug, &|id| id.is_some_and(|id| selected.contains(&id)));
            move_faces(&plug, &moving, translation).map_err(refused)?
        }
        CavityEdit::Push(distance) => {
            // The plug's material is on the other side, so it grows where the
            // body is pushed in. Its lids are not pushed: each goes back on its
            // mouth's plane, ahead of a shrinking offset or behind a growing one.
            let growth = -distance;
            let on_mouth = |id: Option<u64>| id.is_some_and(|id| !cavity.contains(&id));
            let tolerance = (solid_model_scale(solid) * 1e-7).max(1e-9);
            let shift_lids = |mut body: BrepSolid, by: f64| -> Result<BrepSolid, KernelRefusal> {
                for id in of(&body, &on_mouth) {
                    let lid = faces(&body).find(|face| face.id == id).expect("listed from this body");
                    let plane = plane_of_surface(&lid.surface, tolerance, OP)
                        .map_err(|_| declined("curved_mouth", "the pocket opens through a curved face".into()))?;
                    let outward = if lid.same_sense { plane.normal } else { plane.normal.scale(-1.0) };
                    body = move_faces(&body, &[id], outward.scale(by)).map_err(refused)?;
                }
                Ok(body)
            };
            let offset = |body: &BrepSolid| crate::offset_solid(body, growth, OffsetCorners::Sharp).map(|record| record.solid).map_err(refused);
            let lids = |body: &BrepSolid| of(body, &on_mouth).len();
            let mouths = lids(&plug);
            let grown = if growth > 0.0 { offset(&plug)? } else { offset(&shift_lids(plug, -growth)?)? };
            if lids(&grown) != mouths || faces(&grown).any(|face| source(face).is_none()) {
                return Err(declined("cavity_reshaped", "the offset pocket's faces cannot be told from its mouths".into()));
            }
            if growth > 0.0 { shift_lids(grown, -growth)? } else { grown }
        }
    };
    let mut cut = subtract(&filled, &tool, "re-sunk cut")?;
    let (cut_volume, _) = measure(&cut, "re-sunk body")?;
    if filled_volume - cut_volume <= MEASURE_TOLERANCE * filled_volume {
        return Err(declined("cavity_clear_of_body", "the edited pocket removes nothing".into()));
    }
    let (bodies, before) = (super::face_move_redrill::outer_shells(&cut)?, super::face_move_redrill::outer_shells(&filled)?);
    if bodies != before {
        return Err(declined("cavity_severs_body", format!("the edited pocket divides the body into {bodies} bodies (it was {before})")));
    }

    let names: HashMap<u64, String> = faces(solid).filter_map(|face| Some((face.id, face.name.clone()?))).collect();
    let mut taken: HashSet<String> = HashSet::default();
    for face in cut.shells.iter_mut().flat_map(|shell| &mut shell.faces) {
        face.name = source(face).and_then(|id| names.get(&id)).map(|name| {
            let fresh = std::iter::once(name.clone())
                .chain((1..).map(|index| format!("{name}_{index}")))
                .find(|candidate| !taken.contains(candidate))
                .expect("an unused suffix exists");
            taken.insert(fresh.clone());
            fresh
        });
    }
    crate::face_names::stamp_derived_edge_names(&mut cut);
    Ok(Some(cut))
}
