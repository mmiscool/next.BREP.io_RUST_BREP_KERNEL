//! Which shell a face the network builds belongs to (`BREP_BLEND_PATCH_SHELL`).
//!
//! A corner patch, a cap or a ridge closes a gap between faces that are already
//! in the body, along edges those faces use, so it belongs to their shell. The
//! first shell that has faces is that shell only by luck once a body has a void
//! or a second lump: the patch then closes neither, and both shells stay open
//! along its boundary, which no measure of the whole body shows.
use crate::topology::{BrepSolid, FaceRecord};
use crate::{KernelRefusal, KernelStage};
use rustc_hash::{FxHashMap, FxHashSet};

fn on() -> bool {
    crate::switch!("BREP_BLEND_PATCH_SHELL", true)
}

fn edges_of(face: &FaceRecord) -> impl Iterator<Item = u64> + '_ {
    face.loops.iter().flat_map(|ring| &ring.coedges).map(|coedge| coedge.edge_id)
}

/// Several shells hold faces, so a face can be put in the wrong one.
fn several(body: &BrepSolid) -> bool {
    body.shells.iter().filter(|shell| !shell.faces.is_empty()).count() > 1
}

/// The index of the shell the new `faces` are sewn into: the one whose faces use
/// their edges. Where no shell or more than one does, the first shell that has
/// faces; [`check`] reads the finished body for what that may have got wrong.
pub(super) fn shell_for(body: &BrepSolid, faces: &[FaceRecord], what: &str) -> Result<usize, KernelRefusal> {
    let first = body.shells.iter().position(|shell| !shell.faces.is_empty()).ok_or_else(|| {
        KernelRefusal::internal(KernelStage::Sew, "shell", format!("blend network: the solid has no shell to sew the {what} into"))
    })?;
    if !several(body) || !on() {
        return Ok(first);
    }
    let edges: FxHashSet<u64> = faces.iter().flat_map(edges_of).collect();
    let mut users = (0..body.shells.len()).filter(|&at| body.shells[at].faces.iter().flat_map(edges_of).any(|edge| edges.contains(&edge)));
    let found = match (users.next(), users.next()) {
        (Some(at), None) => Some(at),
        _ => None,
    };
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("patch shell: {what} found {found:?} first {first}");
    }
    Ok(found.unwrap_or(first))
}

/// How many edges some shell uses other than twice. A pole's edge is no
/// boundary between faces and is not counted.
fn unpaired(body: &BrepSolid) -> usize {
    let poles: FxHashSet<u64> = body.edges.iter().filter(|edge| edge.degenerate).map(|edge| edge.id).collect();
    let mut open = FxHashSet::default();
    for shell in &body.shells {
        let mut uses: FxHashMap<u64, usize> = FxHashMap::default();
        for edge in shell.faces.iter().flat_map(edges_of) {
            *uses.entry(edge).or_default() += 1;
        }
        open.extend(uses.into_iter().filter(|(edge, count)| *count != 2 && !poles.contains(edge)).map(|(edge, _)| edge));
    }
    open.len()
}

/// Refuses a body of several shells whose shells the network left open, when
/// those of the body it was given were closed.
pub(super) fn check(source: &BrepSolid, built: &BrepSolid) -> Result<(), KernelRefusal> {
    if !several(built) || !on() {
        return Ok(());
    }
    let fires = crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES");
    let before = unpaired(source);
    if before != 0 {
        if fires {
            eprintln!("patch shell check: skipped, {before} edges of the body it was given are unpaired");
        }
        return Ok(());
    }
    let open = unpaired(built);
    if fires {
        eprintln!("patch shell check: {} shells, {open} edges unpaired", built.shells.len());
    }
    if open == 0 {
        return Ok(());
    }
    Err(KernelRefusal::internal(
        KernelStage::Sew,
        "shell_closure",
        format!("blend network: {open} edges of the blended body are not used twice within one shell"),
    ))
}

