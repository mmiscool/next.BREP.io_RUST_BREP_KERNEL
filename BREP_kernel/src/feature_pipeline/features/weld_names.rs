//! The face names of weld metal and of the preparations welds cut, by the sweep
//! standard: the one place they are spelled and recognised.
//!
//! A bead's section has no edges in the document, so a side is named for what
//! it lies on: `{bead}:BEAD:{side}_SW`, along run `k` of a chain
//! `{bead}:BEAD:{side}:SEG{k}_SW`, with the ends `{bead}:BEAD_START` and
//! `{bead}:BEAD_END`. The faces a weld's preparation leaves on part 1 or 2 are
//! `{weld}:PREP{part}:{side}_SW`, with `_START` / `_END` where it stops short.
use super::common::WallNames;
use super::frame_sides::Sides;
use crate::{BrepSolid, Vec3};

const BEAD: &str = ":BEAD";
const PREPARED: &str = ":PREP";

/// Body `index` of weld `weld`: `{weld}`, then `{weld}:Bead{n}` from 2.
pub(super) fn bead_name(weld: &str, index: usize) -> String {
    if index == 0 { weld.to_string() } else { format!("{weld}:Bead{}", index + 1) }
}

/// Name a bead piece just swept (its faces labelled by curve and end) for the
/// sides of its section, on run `run` of a chain.
pub(super) fn name_bead(piece: &mut BrepSolid, bead: &str, sides: &Sides, run: Option<usize>) {
    let base = format!("{bead}{BEAD}");
    let segment = run.map(|run| format!("SEG{run}"));
    sides.name(piece, &base, segment.as_deref(), &base);
}

/// Label a prism's faces by curve (`W{i}`) and end (`B`, `T`), as
/// `extrude_profile_with_holes` labels its own: the builder gives one wall for
/// each curve in the order drawn, then the two ends.
pub(super) fn label_prism(prism: &mut BrepSolid, curves: usize) -> Result<(), String> {
    let faces = &mut prism.shells.first_mut().ok_or("the sweep has no shell")?.faces;
    if faces.len() != curves + 2 {
        return Err(format!("the sweep of {curves} sides has {} faces", faces.len()));
    }
    for (index, face) in faces.iter_mut().enumerate() {
        face.name = Some(if index < curves { format!("W{index}") } else { ["B", "T"][index - curves].to_string() });
    }
    Ok(())
}

/// The labels of `curves` revolved sides and of the two ends of a part turn.
pub(super) fn revolved_labels(curves: usize) -> (Vec<Option<String>>, [Option<String>; 2]) {
    ((0..curves).map(|index| Some(format!("W{index}"))).collect(), ["B", "T"].map(|end| Some(end.to_string())))
}

/// Label a round cylinder standing on `foot`: its side `W0`, its ends `B` at
/// the foot and `T`.
pub(super) fn label_cylinder(cylinder: &mut BrepSolid, foot: Vec3, height: f64) -> Result<(), String> {
    for face in cylinder.shells.iter_mut().flat_map(|shell| &mut shell.faces) {
        let label = if face.surface.is_affine()? {
            let [u, _] = face.surface.domain_u()?;
            let [v, _] = face.surface.domain_v()?;
            let normal = face.surface.normal(u, v)?;
            let far = face.surface.evaluate(u, v)?.sub(foot).dot(normal).abs() > height.abs() * 0.5;
            if far { "T" } else { "B" }
        } else {
            "W0"
        };
        face.name = Some(label.to_string());
    }
    Ok(())
}

/// Whether `name` is a face of weld metal.
pub(super) fn is_bead_face(name: &str) -> bool {
    name.match_indices(BEAD).any(|(at, _)| name[at + BEAD.len()..].starts_with([':', '_']))
}

/// What the faces weld `weld` cuts on part `part` (0 or 1) are named under.
pub(super) fn preparation(weld: &str, part: usize) -> String {
    format!("{weld}{PREPARED}{}", part + 1)
}

/// The flank weld `weld` cuts on part `part`.
pub(super) fn prepared_flank(weld: &str, part: usize) -> String {
    WallNames::wall(&format!("{}:", preparation(weld, part)), "Flank")
}

/// Whether `name` is a face a weld's preparation left on a part.
pub(crate) fn is_prepared_face(name: &str) -> bool {
    ["1", "2"].iter().any(|part| {
        name.match_indices(PREPARED).any(|(at, _)| {
            name[at + PREPARED.len()..].strip_prefix(part).is_some_and(|rest| rest.starts_with([':', '_']))
        })
    })
}

