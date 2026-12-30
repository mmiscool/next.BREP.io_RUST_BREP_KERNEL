//! The face names of members, bent members and frame plates, by the sweep
//! standard. A section has no edges in the document, so its side stands for the
//! edge: `{id}:{side}_SW`, along a bent member's path edge `{id}:{side}:{path
//! edge}_SW`. The ends are `{id}_START` and `{id}_END`. The names are given to
//! the swept blank, before its ends are cut or coped, so a side keeps its name
//! whatever is cut from it.
use super::common::WallNames;
use crate::feature_pipeline::frame_section::Shape;
use crate::BrepSolid;

/// What stands before a side of a section's opening.
const INNER: &str = "INNER";

/// The sides of a section, in the order its curves are swept.
pub(super) struct Sides {
    outer: Vec<String>,
    holes: Vec<Vec<String>>,
}

/// A rectangle's sides from its bottom left corner round, with a rounded
/// corner after each side where it has them (as Tube names them: `C0` bottom
/// left, `C1` top left, `C2` top right, `C3` bottom right).
fn rectangle(rounded: bool) -> Vec<String> {
    let sides = ["Bottom", "C3", "Right", "C2", "Top", "C1", "Left", "C0"];
    sides.iter().filter(|side| rounded || !side.starts_with('C')).map(|side| side.to_string()).collect()
}

fn inner(sides: Vec<String>) -> Vec<String> {
    sides.into_iter().map(|side| format!("{INNER}:{side}")).collect()
}

/// A circle's side: one, or its quarters where it is swept as four arcs.
fn circle(name: &str, quarters: bool) -> Vec<String> {
    if quarters {
        (0..4).map(|quarter| format!("{name}:Q{quarter}")).collect()
    } else {
        vec![name.to_string()]
    }
}

impl Sides {
    /// Sides named by their caller, with no opening.
    pub(super) fn plain(outer: Vec<String>) -> Self {
        Self { outer, holes: Vec::new() }
    }

    /// The sides of one of the member's own profiles.
    pub(super) fn of_profile(profile: &str) -> Self {
        let named = |sides: &[&str]| Self::plain(sides.iter().map(|side| side.to_string()).collect());
        match profile {
            "PIPE" => Self::round(false),
            "TUBE" => Self::hollow_rectangle(),
            "ANGLE" => named(&["Bottom", "BottomEdge", "BottomInner", "LeftInner", "LeftEdge", "Left"]),
            "CHANNEL" => named(&["Bottom", "BottomEdge", "BottomInner", "LeftInner", "TopInner", "TopEdge", "Top", "Left"]),
            "I_BEAM" => named(&[
                "Bottom", "BottomRightEdge", "BottomRightInner", "WebRight", "TopRightInner", "TopRightEdge",
                "Top", "TopLeftEdge", "TopLeftInner", "WebLeft", "BottomLeftInner", "BottomLeftEdge",
            ]),
            _ => Self::plain(rectangle(false)),
        }
    }

    pub(super) fn hollow_rectangle() -> Self {
        Self { outer: rectangle(false), holes: vec![inner(rectangle(false))] }
    }

    /// A round pipe, its circles whole or in quarters.
    pub(super) fn round(quarters: bool) -> Self {
        Self { outer: circle("OUTER", quarters), holes: vec![circle(INNER, quarters)] }
    }

    /// The sides of a company section. A polygon's are numbered along the
    /// section's own points, an opening's after its number. `quarters`: a bent
    /// member sweeps a round section as four arcs, a straight one as a circle.
    pub(super) fn of_section(shape: &Shape, quarters: bool) -> Self {
        let ring = |prefix: &str, count: usize| (0..count).map(|side| format!("{prefix}SIDE{side}")).collect::<Vec<_>>();
        match shape {
            Shape::Round { bore, .. } => Self { outer: circle("OUTER", quarters), holes: if *bore > 0.0 { vec![circle(INNER, quarters)] } else { Vec::new() } },
            Shape::Box { radius, wall, .. } => Self {
                outer: rectangle(*radius != 0.0),
                holes: wall.iter().map(|wall| inner(rectangle((radius - wall).max(0.0) != 0.0))).collect(),
            },
            Shape::Polygon { outer, holes } => Self {
                outer: ring("", outer.len()),
                holes: holes.iter().enumerate().map(|(hole, points)| ring(&format!("HOLE{hole}:"), points.len())).collect(),
            },
        }
    }

    /// Name the faces of a body just swept by `extrude_profile_with_holes` or
    /// `revolve_profile_with_holes`, which label them by curve (`W{i}`,
    /// `H{hole}_{i}`) and end (`B`, `T`). Any other name is left as it is.
    /// `segment` is the path edge it was swept along, `ends` what stands
    /// before `_START` and `_END`.
    pub(super) fn name(&self, body: &mut BrepSolid, id: &str, segment: Option<&str>, ends: &str) {
        let tag = format!("{id}:");
        let side = |label: &str| -> Option<&String> {
            if let Some(hole) = label.strip_prefix('H') {
                let (hole, curve) = hole.split_once('_')?;
                return self.holes.get(hole.parse::<usize>().ok()?)?.get(curve.parse::<usize>().ok()?);
            }
            self.outer.get(label.strip_prefix('W')?.parse::<usize>().ok()?)
        };
        for face in body.shells.iter_mut().flat_map(|shell| &mut shell.faces) {
            let Some(label) = face.name.as_deref() else { continue };
            let name = match label {
                "B" => format!("{ends}_START"),
                "T" => format!("{ends}_END"),
                _ => match (side(label), segment) {
                    (Some(side), Some(segment)) => WallNames::segment_wall(&tag, side, segment),
                    (Some(side), None) => WallNames::wall(&tag, side),
                    (None, _) => continue,
                },
            };
            face.name = Some(name);
        }
    }
}

/// Give the faces a cutter leaves on member `id` the cutter's own names:
/// `{id}:COPE:{cutter face}`, a face the cutter does not name by its number.
pub(super) fn name_cope(cutter: &mut BrepSolid, id: &str) {
    for (index, face) in cutter.shells.iter_mut().flat_map(|shell| &mut shell.faces).enumerate() {
        let side = face.name.take().unwrap_or_else(|| format!("FACE_{index}"));
        face.name = Some(format!("{}:{side}", cope_base(id)));
    }
}

/// What the faces a cope leaves on member `id` are named under.
pub(super) fn cope_base(id: &str) -> String {
    format!("{id}:COPE")
}
