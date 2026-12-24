//! A failed child rebuild can still produce a usable assembly. Carry only
//! the recovery warnings alongside that snapshot, including on cache hits.
//! Ordinary change notices and constraint notes have their own lifetimes.
use super::{parts_library::PartsLibraryEntry, FeatureResult};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_ASSEMBLY_NESTED_RECOVERY_NOTES", true)
}

pub(super) fn saved(entry: &PartsLibraryEntry) -> Vec<String> {
    if enabled() {
        if let Some(rows) = &entry.nested_rows {
            if rows.producer == entry.snapshot_producer {
                return rows.snapshot_warnings.clone();
            }
        }
    }
    Vec::new()
}

pub(super) fn publish(result: &mut FeatureResult, part: &str, warnings: Vec<String>) {
    if enabled() {
        for warning in warnings {
            result
                .snapshot_warnings
                .push(format!("{} ({part}) – {warning}", result.id));
            result.notes.push(warning);
        }
    }
}
