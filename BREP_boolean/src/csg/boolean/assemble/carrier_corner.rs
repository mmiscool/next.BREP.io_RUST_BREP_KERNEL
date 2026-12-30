//! A second look for a vertex the settling pass of [`super::vertices`] found no place for, its faces
//! read as the carriers they lie on (`BREP_SETTLE_ON_CARRIERS`, default on). Whatever the pass
//! places itself stays as it places it.
//!
//! The pass measures to the faces' patches. A corner stands on the borders of its patches, and a
//! point on every carrier but a micron past one border read as a micron off: planes turned by a
//! typed 116.565 degrees left a corner 2.7 `r` from where all four of them meet.
//!
//! Where two corners nearer each other than the operation resolves were made one, no point is on
//! all the faces, and the vertex belongs where they come nearest, not on either of the two. A cube
//! joined with a copy turned by 0.1 degrees about a line through one corner has five faces at one
//! vertex; it was put on three of them, 5 `r` off a fourth, and the point halfway is 2.5 `r` off the
//! worst.
use super::nearest_corner::{nearest, worst};
use super::off_carriers::FEATURE;
use crate::{BrepSolid, NurbsSurface, Vec3};

/// The operands' resolution where the switch is on: the `r` of [`place`], and the one the
/// refusal of a misplaced corner reads by. The body being assembled has none of its own yet.
pub(super) fn resolution<'a>(operands: impl Iterator<Item = &'a BrepSolid>) -> Option<f64> {
    if !crate::switch!("BREP_SETTLE_ON_CARRIERS", true) {
        return None;
    }
    let operands: Vec<&BrepSolid> = operands.collect();
    Some(brep_topology::Resolution::of(&operands)?.r)
}

/// An edge is read at this many points.
const SAMPLES: usize = 16;

/// The place for a vertex at `from`, and the distance it then has from the worst of its carriers:
/// within `bar` where they have a common point, and the least there is where they have none and the
/// vertex stands more than `r` farther off than that. `None` where it is in place, where the faces
/// are too far apart to be one corner's, and where the place is farther than `limit` or than a
/// feature's size: a vertex that far from where its faces meet is not a corner to tidy.
pub(super) fn place(surfaces: &[&NurbsSurface], from: Vec3, bar: f64, r: f64, limit: f64) -> Option<(Vec3, f64)> {
    let (stands, least, point) = nearest(surfaces, from)?;
    let moved = point.sub(from).length();
    let out_of_place = if least <= bar { stands > bar } else { least <= FEATURE * r && stands > least + r };
    (out_of_place && moved > 1e-12 && moved <= limit.min(FEATURE * r)).then_some((point, least))
}

/// How far every edge ending at the vertex stands off its own faces, at worst. `None` where one
/// cannot be read.
pub(super) fn edges_off(solid: &BrepSolid, vertex: u64) -> Option<Vec<f64>> {
    let ending = solid.edges.iter().filter(|edge| !edge.degenerate && (edge.start_vertex_id == vertex || edge.end_vertex_id == vertex));
    ending
        .map(|edge| {
            let surfaces: Vec<&NurbsSurface> = solid
                .shells
                .iter()
                .flat_map(|shell| &shell.faces)
                .filter(|face| face.loops.iter().flat_map(|ring| &ring.coedges).any(|coedge| coedge.edge_id == edge.id))
                .map(|face| &face.surface)
                .collect();
            (0..=SAMPLES).try_fold(0.0f64, |off, sample| {
                let point = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * sample as f64 / SAMPLES as f64).ok()?;
                Some(off.max(worst(&surfaces, point)?))
            })
        })
        .collect()
}

/// The distances of [`edges_off`] for a debug line.
pub(super) fn listed(off: Option<&[f64]>) -> String {
    off.map_or("unread".into(), |off| off.iter().map(|off| format!("{off:.2e}")).collect::<Vec<_>>().join(" "))
}

/// Whether the edges may stand as they now do: none farther off its faces than it did, or than the
/// vertex itself has to be (`least` and `r`).
pub(super) fn edges_stand(before: Option<&[f64]>, after: Option<&[f64]>, least: f64, r: f64) -> bool {
    let (Some(before), Some(after)) = (before, after) else { return false };
    before.len() == after.len() && before.iter().zip(after).all(|(before, after)| *after <= before.max(least + r))
}

