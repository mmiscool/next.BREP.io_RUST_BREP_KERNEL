//! Faces with no area of a second kind (found on a shelled bore at scale 1e4): a face with
//! two loops over the same edge set, each edge used in opposite senses. Its "hole" is its own
//! outer boundary reversed, so it bounds no region of its surface; every edge is used twice and
//! the Euler count holds, so the topological checks pass it, and [`super::zero_area_faces`]
//! (one loop of two edges) does not reach it.
//!
//! `BREP_VALIDATE_TWIN_LOOPS` (default on): validate reports each such face as
//! `IssueKind::ZeroAreaFace`. `BREP_TWIN_LOOP_COUNT` (census): one `TWINLOOP` line per validate
//! that finds any, whatever the switch.
use super::BrepSolid;

/// The one reader of `BREP_VALIDATE_TWIN_LOOPS`; callers outside validate (the offset shell's
/// twin-loop recovery) read it here so the switch flips in one place.
pub fn enabled() -> bool {
    switch!("BREP_VALIDATE_TWIN_LOOPS", true)
}

pub(super) fn census() -> bool {
    debug_flag!("BREP_TWIN_LOOP_COUNT")
}

/// A face of `solid` with two loops over the same edges in opposite senses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TwinLoopFace {
    pub face_id: u64,
    pub first_loop: u64,
    pub second_loop: u64,
}

/// Every face with two loops that use the same set of edges, each edge in opposite senses.
pub fn twin_loop_faces(solid: &BrepSolid) -> Vec<TwinLoopFace> {
    let mut found = Vec::new();
    for shell in &solid.shells {
        for face in &shell.faces {
            if face.loops.len() < 2 {
                continue;
            }
            // Per loop: its (edge, forward) uses sorted by edge.
            let uses: Vec<Vec<(u64, bool)>> = face.loops.iter().map(|lp| {
                let mut uses: Vec<(u64, bool)> = lp.coedges.iter().map(|c| (c.edge_id, c.forward)).collect();
                uses.sort_unstable();
                uses
            }).collect();
            'pairs: for a in 0..uses.len() {
                for b in a + 1..uses.len() {
                    let (first, second) = (&uses[a], &uses[b]);
                    if first.is_empty() || first.len() != second.len() {
                        continue;
                    }
                    if first.iter().zip(second).all(|(x, y)| x.0 == y.0 && x.1 != y.1) {
                        found.push(TwinLoopFace { face_id: face.id, first_loop: face.loops[a].id, second_loop: face.loops[b].id });
                        break 'pairs;
                    }
                }
            }
        }
    }
    found
}

