//! The texts a board footprint carries besides its Reference and Value
//! fields that the import does not keep, named part by part, so that none is
//! dropped unsaid: the other fields, and user text that is hidden or stands
//! for a field.
use super::super::{Expr, hidden};
use super::reference_text::Warnings;

/// Note what of footprint `node`'s text, on part `reference`, is not kept.
pub(super) fn note(node: &Expr, reference: &str, warnings: &mut Warnings) {
    let shown = |item: &Expr| !hidden(item).unwrap_or(false) && !item.child("effects").and_then(hidden).unwrap_or(false);
    for item in node.list().iter().skip(2) {
        match (item.head(), item.arg(1)) {
            ("property", "Reference" | "Value") => {}
            // The footprint's own name is the footprint's, kept as its name.
            ("property", "Footprint") if item.arg(2) == node.arg(1) => {}
            ("property", name) => {
                let value = item.arg(2).trim();
                if !value.is_empty() && value != "~" {
                    warnings.note(format!("Footprint field \"{name}\" is not carried, and KiCad export leaves it out"), reference);
                }
            }
            ("fp_text", "user") if item.arg(2).trim().is_empty() => {}
            ("fp_text", "user") if !shown(item) => {
                warnings.note("Hidden footprint text is not carried, and KiCad export leaves it out", reference);
            }
            ("fp_text", "user") if item.arg(2).contains("${") => {
                warnings.note("Footprint text standing for a field (such as ${REFERENCE}) is not printed, and KiCad export leaves it out", reference);
            }
            _ => {}
        }
    }
}
