//! What an import could not carry over: every warning of every import into
//! this document, kept for the session until the user dismisses it. Held
//! beside the notice queue, not in it: that queue is short and its cards
//! expire, and an import can have any number of warnings.

use super::EngineState;

/// The warnings of one import, in the order the importer gave them.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ImportReport {
    /// The imported file, or what was imported when it has no name.
    pub source: String,
    pub warnings: Vec<String>,
}

impl EngineState {
    /// Keep the warnings of an import of `source` and queue its one card:
    /// `summary` (else `source`) with the only warning, or with their number.
    /// Every importer calls this once, with all it has. Without warnings it
    /// does nothing.
    pub fn report_import(&mut self, source: &str, summary: Option<&str>, warnings: Vec<String>) {
        if warnings.is_empty() {
            return;
        }
        #[cfg(not(target_arch = "wasm32"))]
        for warning in &warnings {
            eprintln!("{source}: {warning}");
        }
        let head = summary.unwrap_or(source);
        let text = match warnings.as_slice() {
            [only] if only.starts_with(head) => only.clone(),
            [only] => format!("{head}: {only}"),
            many => format!("{head}: {} warnings", many.len()),
        };
        self.import_cards.push(text);
        self.import_reports.push(ImportReport { source: source.to_string(), warnings });
    }

    /// The reports not dismissed yet, oldest first.
    pub fn import_reports(&self) -> &[ImportReport] {
        &self.import_reports
    }

    /// How many warnings the reports hold together.
    pub fn import_warning_count(&self) -> usize {
        self.import_reports.iter().map(|report| report.warnings.len()).sum()
    }

    /// The user is done with the report at `index`.
    pub fn dismiss_import_report(&mut self, index: usize) {
        if index < self.import_reports.len() {
            self.import_reports.remove(index);
        }
    }

    /// The user is done with every report.
    pub fn dismiss_import_reports(&mut self) {
        self.import_reports.clear();
    }

    /// Drain the texts of the cards not shown yet, one per import.
    pub fn take_import_cards(&mut self) -> Vec<String> {
        std::mem::take(&mut self.import_cards)
    }
}

