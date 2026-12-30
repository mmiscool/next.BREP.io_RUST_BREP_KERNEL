//! The Import warnings window: what each import into the active document could
//! not carry over, in full, until the user dismisses it. The list is the
//! engine's (`EngineState::import_reports`), so it stays with its document
//! while other tabs are up. An import's card opens it, and so does the count
//! at the right end of the status bar, which is there as long as the list is.
//! Left open, the window shows the list of whichever document is up, and
//! closes over one that has none.

use crate::automation::hit_keys::HitKeyDoc;
use crate::ui_kit;
use crate::ui_kit::chrome_parts::FitScreen;
use brep_render::engine_state::EngineState;
use eframe::egui;
use std::collections::HashMap;

#[derive(Default)]
pub struct ImportWarningsWindow {
    open: bool,
    hits: HashMap<String, egui::Rect>,
}

/// `1 warning`, `14 warnings`.
fn counted(n: usize) -> String {
    format!("{n} warning{}", if n == 1 { "" } else { "s" })
}

impl ImportWarningsWindow {
    pub fn open(&mut self) {
        self.open = true;
    }

    /// The count at the status bar's right end, drawn into its right-to-left
    /// row. Nothing while the document has no report. Called before
    /// [`Self::show`] in the frame.
    pub fn show_status_bar(&mut self, ui: &mut egui::Ui, state: &EngineState) {
        self.hits.clear();
        let n = state.import_warning_count();
        if n == 0 {
            return;
        }
        let button = ui_kit::chrome_parts::bar_button(ui, "\u{26A0}", &n.to_string()).on_hover_text(format!("Import: {}. Click to show.", counted(n)));
        self.hits.insert("importwarnings:count".into(), button.rect);
        if button.clicked() {
            self.open = !self.open;
        }
    }

    pub fn show(&mut self, ctx: &egui::Context, state: &mut EngineState) {
        if state.import_reports().is_empty() {
            self.open = false;
        }
        if !self.open {
            return;
        }
        let mut open = true;
        let mut dismissed = None;
        let mut all = false;
        egui::Window::new("Import warnings")
            .open(&mut open)
            .resizable(true)
            .fit_default_size(ctx, [520.0, 360.0])
            .default_pos(super::below_chrome(ctx, 360.0, 0.0))
            .show(ctx, |ui| {
                let reports = state.import_reports();
                if reports.len() > 1 {
                    let button = ui.add(ui_kit::Button::new("Dismiss all"));
                    self.hits.insert("importwarnings:dismiss-all".into(), button.rect);
                    all = button.clicked();
                    ui.separator();
                }
                egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                    for (index, report) in reports.iter().enumerate() {
                        ui.horizontal_wrapped(|ui| {
                            ui.strong(&report.source);
                            ui.weak(counted(report.warnings.len()));
                            let button = ui.add(ui_kit::Button::new("Dismiss"));
                            self.hits.insert(format!("importwarnings:dismiss:{index}"), button.rect);
                            if button.clicked() {
                                dismissed = Some(index);
                            }
                        });
                        for (i, warning) in report.warnings.iter().enumerate() {
                            ui.add(egui::Label::new(format!("{}. {warning}", i + 1)).wrap().selectable(true));
                        }
                        ui.add_space(crate::theme::space::MD);
                    }
                });
            });
        if all {
            state.dismiss_import_reports();
        } else if let Some(index) = dismissed {
            state.dismiss_import_report(index);
        }
        self.open = open && !state.import_reports().is_empty();
    }

    /// The status bar is not drawn this frame.
    pub fn clear_hits(&mut self) {
        self.hits.clear();
    }

    /// `__brepImportWarnings`.
    pub fn state_json(&self, state: &EngineState) -> String {
        serde_json::json!({
            "open": self.open,
            "count": state.import_warning_count(),
            "reports": state.import_reports().iter().map(|report| serde_json::json!({
                "source": report.source,
                "warnings": report.warnings,
            })).collect::<Vec<_>>(),
        })
        .to_string()
    }

    pub fn hits_json(&self) -> String {
        crate::automation::hit_rects::hits_json(&self.hits)
    }
}

/// The `__brepImportWarningsHit` keys.
pub static HIT_KEYS: &[HitKeyDoc] = &[
    HitKeyDoc { panel: "importwarnings", prefix: "importwarnings:count", meaning: "the count of import warnings in the status bar; a click opens or closes their window", command: None },
    HitKeyDoc { panel: "importwarnings", prefix: "importwarnings:dismiss-all", meaning: "Dismiss all: drop every import's warnings (shown for two imports or more)", command: None },
    HitKeyDoc { panel: "importwarnings", prefix: "importwarnings:dismiss:", meaning: "Dismiss: drop the warnings of the import at this index", command: None },
];
