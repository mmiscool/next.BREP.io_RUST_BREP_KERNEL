//! Native BOM point set editor and on-demand stack report.
use crate::ui_kit::Button;
use brep_render::engine_state::{EngineState, SpotPointSet};
use eframe::egui;
use serde_json::Value;
use std::collections::HashMap;

#[derive(Clone, Default)]
struct Editor {
    draft: String,
    selected: Option<String>,
    message: Option<String>,
    report: Option<((u64, u64, u64), Value)>,
}

impl Editor {
    fn load(&mut self, set: &SpotPointSet, saved: bool) {
        self.draft = serde_json::to_string_pretty(set).expect("point set is serializable");
        self.selected = saved.then(|| set.id.clone());
        self.message = None;
        self.report = None;
    }
}

pub(super) fn show(
    ui: &mut egui::Ui,
    state: &mut EngineState,
    document_id: u64,
    hits: &mut HashMap<String, egui::Rect>,
) {
    let panel = ui.collapsing("Spot review point sets", |ui| {
        let sets = match state.spot_point_sets() {
            Ok(sets) => sets,
            Err(error) => {
                ui.label(error);
                return;
            }
        };
        let key = ui.id().with(("spot-point-editor", document_id));
        let new_set = || SpotPointSet::empty("spots".into());
        let mut editor = ui.data_mut(|data| data.remove_temp::<Editor>(key)).unwrap_or_else(|| {
            let mut editor = Editor::default();
            match sets.values().next() {
                Some(set) => editor.load(set, true),
                None => editor.load(&new_set(), false),
            }
            editor
        });
        ui.horizontal_wrapped(|ui| {
            egui::ComboBox::from_id_salt("saved-spot-points")
                .selected_text(editor.selected.as_deref().unwrap_or("New point set"))
                .show_ui(ui, |ui| {
                    if ui.selectable_label(editor.selected.is_none(), "New point set").clicked() {
                        editor.load(&new_set(), false);
                    }
                    for (id, set) in &sets {
                        if ui.selectable_label(editor.selected.as_ref() == Some(id), id).clicked() {
                            editor.load(set, true);
                        }
                    }
                });

            let ready = !state.run_pending() && state.expression_preview().is_none();
            let can_review = ready
                && editor.selected.as_ref().is_some_and(|id| sets.contains_key(id));
            let review = ui.add(Button::new("Review saved set").enabled(can_review));
            hits.insert("bom:spot-points-review".into(), review.rect);
            if review.clicked() {
                if let Some(id) = &editor.selected {
                    editor.message = None;
                    match state.review_spot_point_set(id) {
                        Ok(report) => editor.report = Some((model_stamp(state), report)),
                        Err(error) => {
                            editor.report = None;
                            editor.message = Some(error);
                        }
                    }
                }
            }
        });
        ui.label("Paste or edit JSON in document-world mm. Each point needs id, point and inward. An attachment names a body and face.");
        egui::ScrollArea::vertical().id_salt("spot-point-json-scroll").max_height(160.).show(ui, |ui| {
            let text = ui.add(egui::TextEdit::multiline(&mut editor.draft)
                .id(key.with("json")).code_editor().desired_rows(6).desired_width(f32::INFINITY));
            hits.insert("bom:spot-points-json".into(), text.rect);
        });
        let editable = state.history.locked().is_none() && state.history.busy().is_none();
        let save = ui.add(Button::new("Save point set").enabled(editable));
        hits.insert("bom:spot-points-save".into(), save.rect);
        if save.clicked() {
            let result = serde_json::from_str(&editor.draft).map_err(|error| error.to_string())
                .and_then(|set| state.save_spot_point_set(set));
            match result {
                Ok(set) => {
                    editor.load(&set, true);
                    editor.message = Some(format!("Saved {}", set.id));
                }
                Err(error) => editor.message = Some(error),
            }
        }
        if let Some(message) = &editor.message {
            ui.label(message);
        }
        if let Some((stamp, report)) = &editor.report {
            if *stamp == model_stamp(state) && !state.run_pending() && state.expression_preview().is_none() {
                let id = report["set"].as_str().unwrap_or_default();
                let stage = match report["stage"].as_str() {
                    Some("PREPARED") => "Prepared",
                    Some("AS_WELDED") => "As welded",
                    _ => "As machined",
                };
                let heading = super::bom::stack_table(ui, report, &format!("{id} · {stage} stock (mm)"));
                hits.insert("bom:spot-points-report".into(), heading);
            } else {
                editor.report = None;
            }
        }
        ui.data_mut(|data| data.insert_temp(key, editor));
    });
    hits.insert("bom:spot-point-sets".into(), panel.header_response.rect);
}

fn model_stamp(state: &EngineState) -> (u64, u64, u64) {
    (
        state.history_revision(),
        state.applied_generation(),
        brep_render::brep_kernel::parts_library_revision(),
    )
}
