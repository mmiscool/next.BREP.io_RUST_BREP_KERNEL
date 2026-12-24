//! A shell is a closed surface on its own (found by growing a box with a
//! spheroidal cavity): a body whose faces are split between two shells,
//! each open along the same edges, has every edge used twice in the solid and an Euler count
//! that holds, so validate passed it while each shell had holes and the void shell fell in nine
//! pieces.
//!
//! `BREP_VALIDATE_SHELL_OWN_EDGES` (default off): on a solid body (not a sheet, a cellular body
//! or a wire), validate reports each edge that faces of two shells use (`IssueKind::OpenEdge`),
//! and each shell whose faces do not join into one piece across shared edges.
use super::{BodyKind, BrepSolid, IssueKind, ValidationIssue};

pub(super) fn enabled() -> bool {
    switch!("BREP_VALIDATE_SHELL_OWN_EDGES", true)
}

/// The issues of `solid` that its shells, read one by one, raise ([`crate::solid_connectivity`]
/// reads the edges shared across shells and each shell's pieces).
pub(super) fn issues(solid: &BrepSolid) -> Vec<ValidationIssue> {
    if matches!(solid.kind, BodyKind::Sheet | BodyKind::Cellular | BodyKind::Wire) {
        return Vec::new();
    }
    let report = crate::solid_connectivity(solid);
    let mut issues: Vec<ValidationIssue> = report
        .cross_shell_edges
        .iter()
        .map(|edge| ValidationIssue::error_kind(IssueKind::OpenEdge, format!(
            "edge {edge} is used by faces of two shells: each shell is open along it"
        )))
        .collect();
    for shell in report.shells.iter().filter(|shell| shell.components > 1) {
        issues.push(ValidationIssue::error(format!(
            "shell {} falls in {} pieces: its {} faces do not all join across shared edges",
            shell.shell_id, shell.components, shell.faces
        )));
    }
    issues
}

