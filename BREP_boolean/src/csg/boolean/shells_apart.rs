//! Operands clear of each other shell by shell.
//!
//! The disjoint fast path first compares one box about each operand. A body of
//! several pieces fills its box thinly: pegs joined one at a time over a grid
//! soon have a box the next peg stands in, though it touches none of them.
//! Here each shell has a box of its own.
//!
//! Boxes apart are boundaries apart, and neither operand reaches inside the
//! other: a shell inside a solid, or inside one of its voids, lies in the box
//! of the shell round it.

use super::*;

/// Default OFF until promoted.
fn enabled() -> bool {
    crate::switch!("BREP_DISJOINT_SHELLS", true)
}

/// Whether every shell of `first` is clear of every shell of `second` by more
/// than `margin`. Asked only where the operands' whole boxes meet.
pub(super) fn shells_apart(first: &BrepSolid, second: &BrepSolid, margin: f64) -> bool {
    if !enabled() || first.shells.len().max(second.shells.len()) < 2 {
        return false;
    }
    if !plain_hull_solid(first) || !plain_hull_solid(second) {
        return false;
    }
    let (Some(first), Some(second)) = (shell_boxes(first), shell_boxes(second)) else { return false };
    first.iter().all(|a| second.iter().all(|b| !a.intersects(*b, margin)))
}

/// Each shell's box about its faces' control nets and its edges' ends; `None`
/// where a shell has no face or a net cannot be read.
fn shell_boxes(solid: &BrepSolid) -> Option<Vec<crate::Aabb>> {
    let points: HashMap<u64, Vec3> = solid.vertices.iter().map(|vertex| (vertex.id, vertex.point)).collect();
    let ends: HashMap<u64, [u64; 2]> = solid.edges.iter().map(|edge| (edge.id, [edge.start_vertex_id, edge.end_vertex_id])).collect();
    solid
        .shells
        .iter()
        .map(|shell| {
            let coedges = shell.faces.iter().flat_map(|face| &face.loops).flat_map(|ring| &ring.coedges);
            let corners = coedges.filter_map(|coedge| ends.get(&coedge.edge_id)).flatten().filter_map(|id| points.get(id).copied());
            let mut bounds = crate::Aabb::from_points(corners);
            for face in &shell.faces {
                bounds.include(crate::Aabb::from_surface_controls(&face.surface).ok()?);
            }
            (!shell.faces.is_empty()).then_some(bounds)
        })
        .collect()
}
