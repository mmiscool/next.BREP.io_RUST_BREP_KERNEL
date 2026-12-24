//! Degenerate in name only (2026-12-22): an edge flagged `degenerate` stands for
//! a point (a pole, a collapsed sliver), and validate accepts one use of it. The boolean assembler
//! also flags every fresh CLOSED edge degenerate until its mate welds to it, so a whole rim that
//! never met its mate (two rods end on end, axes 1e-5 apart: each rod's joint circle used once,
//! the shell open between them) kept the flag and passed with one use.
//!
//! Validate itself keeps accepting it: the offset assembly leaves such rims open on purpose and
//! closes or refuses them after its own finalize, by a refusal class that drives its retries.
//! [`open_rims`] is read where a closed body is owed: the boolean's assembly and the healing
//! re-trim's rebuild, which assembles the same way.
//!
//! `BREP_VALIDATE_DEGENERATE_REACH` (default off): there, a degenerate edge used once whose
//! trimmed curve is longer than the operands' resolution `r` is an open edge: a pole has no length.
//! `BREP_DEGENERATE_REACH_COUNT` (census): one `DEGENREACH` line for each such edge met,
//! whatever the switch.
use super::{BrepSolid, IssueKind, ValidationIssue};
use std::collections::HashMap;

pub fn enabled() -> bool {
    switch!("BREP_VALIDATE_DEGENERATE_REACH", true)
}

fn census() -> bool {
    debug_flag!("BREP_DEGENERATE_REACH_COUNT")
}

/// An open-edge issue for each degenerate edge `solid` uses once that is no point: its trimmed
/// curve is longer than the resolution of `operands`. An edge whose length cannot be measured is
/// taken for open. Empty with the switch off, and when the operands give no resolution.
pub fn open_rims(solid: &BrepSolid, operands: &[&BrepSolid]) -> Vec<ValidationIssue> {
    let (on, count) = (enabled(), census());
    if !on && !count {
        return Vec::new();
    }
    let mut uses = HashMap::<u64, usize>::new();
    for coedge in solid.shells.iter().flat_map(|shell| &shell.faces).flat_map(|face| &face.loops).flat_map(|lp| &lp.coedges) {
        *uses.entry(coedge.edge_id).or_default() += 1;
    }
    let marked: Vec<_> = solid.edges.iter().filter(|edge| edge.degenerate && uses.get(&edge.id) == Some(&1)).collect();
    if marked.is_empty() {
        return Vec::new();
    }
    let Some(resolution) = crate::Resolution::of(operands) else { return Vec::new() };
    let mut issues = Vec::new();
    for edge in marked {
        let length = crate::curve_arc_length(&edge.curve, edge.t0, edge.t1).unwrap_or(f64::INFINITY);
        if !(length > resolution.r) {
            continue;
        }
        if count {
            eprintln!("DEGENREACH edge {} length {length:.3e} r {:.3e}", edge.id, resolution.r);
        }
        if on {
            issues.push(ValidationIssue::error_kind(
                IssueKind::OpenEdge,
                format!("edge {} is flagged degenerate but is {length:.3e} long, and is used once", edge.id),
            ));
        }
    }
    issues
}

