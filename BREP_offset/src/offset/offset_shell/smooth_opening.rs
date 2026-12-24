//! OUTWARD shells of a body open at flat faces that run on smoothly into their
//! neighbours (`BREP_SHELL_SMOOTH_OPENING`, default off): a box rounded on every
//! edge, open at its flat top.
//!
//! The neighbours' offsets end straight above the opening's rim, on the same
//! line the opening's own offset would, so nothing is extended or mitred and
//! the wall at the rim stands square to the opening. The shell is
//!
//! ```text
//!     grown − (column over each opening) − source
//! ```
//!
//! with `grown` the whole source offset outward. The other lanes grow the
//! source with the opening held where it is, which leaves the grown skin and
//! the held face touching along no common edge. Asked only after they refuse;
//! kept only when it is valid and weighs `V(grown) − V(columns) − V(source)`.
//!
//! Only for a body of one shell with no crease at all: a sharp edge has a
//! corner style of its own in the other lanes, and a void its own outward.
use super::solid::{offset_solid, provenance_by_surface};
use super::{OffsetCorners, OffsetFaceRole, OffsetShellFaceImageRecord, OffsetShellResultRecord};
use crate::topology::{BrepSolid, EdgeRecord, FaceRecord};
use crate::{
    boolean_operation, extrude_profile_brep, project_point_to_surface, BooleanOperation, BooleanOptions, NurbsCurve,
    Vec3,
};

pub(super) fn switch_on() -> bool {
    crate::switch!("BREP_SHELL_SMOOTH_OPENING", false)
}

/// Places read along each edge of an opening.
const SAMPLES: usize = 8;

fn faces(solid: &BrepSolid) -> impl Iterator<Item = &FaceRecord> {
    solid.shells.iter().flat_map(|shell| &shell.faces)
}

fn normal_at(face: &FaceRecord, point: Vec3) -> Option<Vec3> {
    let foot = project_point_to_surface(&face.surface, point).ok()?;
    super::face_normal(face, foot.u, foot.v).ok()
}

fn trimmed(edge: &EdgeRecord) -> Option<NurbsCurve> {
    let [low, high] = edge.curve.domain().ok()?;
    let slack = 1e-12 * (high - low);
    let tail = if edge.t0 <= low + slack { edge.curve.clone() } else { edge.curve.split(edge.t0).ok()?.1 };
    if edge.t1 >= high - slack { Some(tail) } else { tail.split(edge.t1).ok().map(|(piece, _)| piece) }
}

/// Whether every edge of `source` is met by faces with one normal between them.
fn smooth_all_over(source: &BrepSolid) -> bool {
    source.edges.iter().filter(|edge| !edge.degenerate).all(|edge| {
        let sides: Vec<&FaceRecord> = faces(source).filter(|face| face.loops.iter().flat_map(|l| &l.coedges).any(|c| c.edge_id == edge.id)).collect();
        // A seam has the one face on both sides.
        sides.len() == 1 || (sides.len() == 2 && agree(edge, sides[0], sides[1]).is_some())
    })
}

/// The normal `a` and `b` share along `edge`, `None` where they differ. Read
/// inside the edge: a ball's chart has no normal at its pole, a corner here.
fn agree(edge: &EdgeRecord, a: &FaceRecord, b: &FaceRecord) -> Option<Vec3> {
    let mut shared = None;
    for k in 0..SAMPLES {
        let at = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * (k as f64 + 0.5) / SAMPLES as f64).ok()?;
        let normal = normal_at(a, at)?;
        if normal.sub(normal_at(b, at)?).length() > 1e-7 {
            return None;
        }
        shared = Some(normal);
    }
    shared
}

/// The straight column of `height` over `opening`, a flat face of one loop.
fn column(source: &BrepSolid, opening: &FaceRecord, height: f64) -> Option<BrepSolid> {
    if !matches!(opening.surface.analytic(), Some(crate::analytic_surface::AnalyticSurface::Plane { .. })) {
        return None;
    }
    let [rim] = opening.loops.as_slice() else { return None };
    let mut outline = Vec::with_capacity(rim.coedges.len());
    let mut up = None;
    for coedge in &rim.coedges {
        let edge = source.edges.iter().find(|edge| edge.id == coedge.edge_id)?;
        let beside = faces(source)
            .find(|face| face.id != opening.id && face.loops.iter().flat_map(|l| &l.coedges).any(|c| c.edge_id == edge.id))?;
        up = Some(agree(edge, opening, beside)?);
        let piece = trimmed(edge)?;
        outline.push(if coedge.forward { piece } else { piece.reversed().ok()? });
    }
    extrude_profile_brep(&outline, up?, height).ok()
}

/// The shell of `source` with walls `-distance` outward of it, open at
/// `openings`; `None` when it is not of this kind or does not prove itself.
pub(super) fn build(source: &BrepSolid, openings: &[u64], distance: f64) -> Option<OffsetShellResultRecord> {
    if !(distance < 0.0) || openings.is_empty() || source.shells.len() != 1 || !smooth_all_over(source) {
        return None;
    }
    let volume = |solid: &BrepSolid| crate::solid_mass_properties(solid).ok().map(|mass| mass.volume);
    let less = |a: &BrepSolid, b: &BrepSolid| boolean_operation(a, b, BooleanOperation::Subtract, &BooleanOptions::default()).ok();
    let mut columns = Vec::with_capacity(openings.len());
    for id in openings {
        columns.push((*id, column(source, faces(source).find(|face| face.id == *id)?, -distance)?));
    }
    let grown = offset_solid(source, -distance, OffsetCorners::Rounded).ok()?;
    let mut solid = grown.solid.clone();
    let mut want = volume(&grown.solid)? - volume(source)?;
    for (_, column) in &columns {
        want -= volume(column)?;
        solid = less(&solid, column)?;
    }
    solid = less(&solid, source)?;
    // Its skin out of place by no more than a tenth of what the body resolves.
    let read = crate::solid_mass_properties(&solid).ok()?;
    let bar = 0.1 * brep_topology::Resolution::of(&[source])?.r * read.surface_area;
    if !solid.validate().is_empty() || solid.shells.len() != 1 || !((read.volume - want).abs() <= bar) {
        return None;
    }
    let mut operands: Vec<(&FaceRecord, OffsetShellFaceImageRecord)> = faces(&grown.solid).zip(grown.face_images.iter().cloned()).collect();
    for (id, column) in &columns {
        operands.extend(faces(column).map(|face| (face, OffsetShellFaceImageRecord { role: OffsetFaceRole::Wall, source_face_id: *id })));
    }
    operands.extend(faces(source).map(|face| (face, OffsetShellFaceImageRecord { role: OffsetFaceRole::Source, source_face_id: face.id })));
    let face_images = provenance_by_surface(&solid, &operands, None).ok()?;
    Some(OffsetShellResultRecord { solid, face_images })
}

