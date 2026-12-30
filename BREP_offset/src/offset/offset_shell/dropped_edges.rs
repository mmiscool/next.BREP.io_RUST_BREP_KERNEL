//! A shell that lost a face when its folded sheets were dropped is refused.
//!
//! The shell's faces are assembled with a weld. An inner face narrower than
//! the weld has its rims welded onto one another: it is left a closed sheet of
//! its own, a one-face shell, and is dropped with the folded sheets, which is
//! right for a sheet that folded and wrong for a face that was only narrow.
//! What is left closes without it, with the neighbours' edges standing off
//! their faces by the lost face's width.
//!
//! Cause: a tray whose upright and floor edges are rounded to R, shelled
//! inward by a hair under R. The inner rounds have radius R less the wall. At
//! a few resolutions to a few tens of them they were welded shut and dropped,
//! and the square-cornered cavity left came back valid, its volume off by a
//! fifth of that radius, relative.
//!
//! Dropping a face is a collapse of a feature its size, allowed at the
//! source's resolution r and not above it (`LOST` is an exception, see it). So after a one-face shell is
//! dropped the result is read: an edge more than a few r (`LOST`), and what
//! the source's own edges already stand off, from a face it bounds, lying
//! along the dropped sheet no farther from it than that, means the sheet was
//! a face well over r wide, and the shell is refused. An edge that cannot be read is no reason to refuse, and
//! neither is one that is off its face somewhere else (corner debris dropped
//! from a body whose loose edge is elsewhere is returned as before).
use super::*;
use crate::{KernelRefusal, KernelStage};

/// `BREP_SHELL_DROP_EDGES_CHECKED`: a shell whose edges stand off their faces
/// after its folded sheets were dropped is refused (on by default).
fn switched_on() -> bool {
    crate::switch!("BREP_SHELL_DROP_EDGES_CHECKED", true)
}

/// How many resolutions off its face an edge beside a dropped sheet may stand.
/// A named exception, not a tolerance: by the collapse rule a face over one r
/// wide is kept or refused. Three instances of the tray family lose inner
/// rounds 1.1, 1.1 and 2.1 r wide; today's build already loses them, and still
/// grades right (volume within 3e-7 to 9.7e-7), so the switch may not make
/// them refusals. From 3.6 r up the same loss is a wrong volume and is
/// refused. When the shell keeps such a round, this goes back to 1.
const LOST: f64 = 3.0;

/// The edges of the one-face shells of a body about to lose its folded sheets.
pub(super) struct Sheets(Vec<(u64, Vec<EdgeRecord>)>);

/// The one-face shells of `solid`, before the drop; `None` with the switch off.
pub(super) fn sheets(solid: &BrepSolid) -> Option<Sheets> {
    if !switched_on() {
        return None;
    }
    let sheets = solid.shells.iter().filter(|shell| shell.faces.len() == 1).map(|shell| {
        let used: Vec<u64> = shell.faces[0].loops.iter().flat_map(|ring| &ring.coedges).map(|coedge| coedge.edge_id).collect();
        (shell.faces[0].id, solid.edges.iter().filter(|edge| !edge.degenerate && used.contains(&edge.id)).cloned().collect())
    });
    Some(Sheets(sheets.collect()))
}

/// The refusal for `shelled`, made from `source` and just rid of its folded
/// sheets, of which `sheets` were its one-face shells; `None` to return it.
pub(super) fn refusal(source: &BrepSolid, shelled: &BrepSolid, sheets: Option<Sheets>) -> Option<KernelRefusal> {
    let Sheets(mut sheets) = sheets?;
    sheets.retain(|(face, _)| !shelled.shells.iter().flat_map(|shell| &shell.faces).any(|kept| kept.id == *face));
    if sheets.is_empty() {
        return None;
    }
    let reading = crate::boolean::assemble::edges_off_faces(shelled, &[source])?;
    let (edge, off) = reading.worst?;
    let bar = reading.own + LOST * reading.r;
    if !past(off, bar) {
        return None;
    }
    let record = shelled.edges.iter().find(|record| record.id == edge)?;
    if !beside(record, sheets.iter().flat_map(|(_, edges)| edges), 2.0 * off + reading.r) {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("shell drop: edge {edge} is {off:.3e} off a face, bar {bar:.3e}");
    }
    Some(KernelRefusal::unsupported(
        KernelStage::Validate,
        "offset_shell_face_lost_with_folded_sheets",
        format!(
            "offset_shell: a face too narrow to assemble was dropped with the folded sheets, and edge {edge} of the \
             result stands {off:.3e} off a face it bounds, past {LOST} resolutions of the source ({bar:.3e}). The wall is \
             within that much of a round's radius; make the wall thinner than the round by more, or as thick as it"
        ),
    ))
}

/// Whether `edge` lies along the `sheets`' edges: each of seven stations
/// within it is within `reach` of one of them. An unreadable station is not.
fn beside<'a>(edge: &EdgeRecord, sheets: impl Iterator<Item = &'a EdgeRecord> + Clone, reach: f64) -> bool {
    (1..8).all(|k| {
        edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * f64::from(k) / 8.0).is_ok_and(|station| {
            sheets.clone().any(|sheet| crate::project_point_to_curve(&sheet.curve, station).is_ok_and(|foot| foot.distance <= reach))
        })
    })
}

/// Whether an edge `off` its face is past `bar`: never for a number that is no length.
fn past(off: f64, bar: f64) -> bool {
    off.is_finite() && bar.is_finite() && off > bar
}

