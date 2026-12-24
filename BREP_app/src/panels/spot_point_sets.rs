//! Native BOM point set editor and on-demand stack report.
use crate::ui_kit::Button;
use super::file::{SaveBody, SaveRequest};
use brep_render::engine_state::{EngineState, SpotPointSet};
use eframe::egui;
use serde_json::Value;
use std::collections::HashMap;

#[derive(Clone, Default)]
struct Editor {
    draft: String,
    selected: Option<String>,
    #[cfg(not(target_arch = "wasm32"))]
    attachment_point: Option<String>,
    message: Option<String>,
    report: Option<Review>,
}

#[derive(Clone)]
struct Review {
    stamp: (u64, u64, u64),
    data: Value,
    findings_only: bool,
}

impl Editor {
    fn load(&mut self, set: &SpotPointSet, saved: bool) {
        #[cfg(not(target_arch = "wasm32"))]
        if !saved || self.selected.as_deref() != Some(set.id.as_str()) {
            self.attachment_point = None;
        }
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
) -> Option<SaveRequest> {
    let mut request = None;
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
                        Ok(data) => editor.report = Some(Review {
                            stamp: model_stamp(state),
                            data,
                            findings_only: false,
                        }),
                        Err(error) => {
                            editor.report = None;
                            editor.message = Some(error);
                        }
                    }
                }
            }
        });
        ui.label("Paste or edit JSON in document-world mm. Each point needs id, point and inward. An attachment names a body and face.");
        ui.label("Optional reviewLimits can set minEdgeMm and maxGapMm for the set or for an individual point.");
        egui::ScrollArea::vertical().id_salt("spot-point-json-scroll").max_height(160.).show(ui, |ui| {
            let text = ui.add(egui::TextEdit::multiline(&mut editor.draft)
                .id(key.with("json")).code_editor().desired_rows(6).desired_width(f32::INFINITY));
            let visible = text.rect.intersect(ui.clip_rect());
            if visible.is_positive() {
                hits.insert("bom:spot-points-json".into(), visible);
            }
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
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(set) = editor.selected.as_ref().and_then(|id| sets.get(id)) {
            show_attachment(ui, state, set, &mut editor, hits);
        }
        if let Some(message) = &editor.message {
            ui.label(message);
        }
        if let Some(review) = &mut editor.report {
            if review.stamp == model_stamp(state) && !state.run_pending() && state.expression_preview().is_none() {
                let save_findings_only = ui.horizontal_wrapped(|ui| {
                    let save = ui.add(Button::new("Save review CSV"));
                    let filter = crate::ui_kit::checkbox(ui, &mut review.findings_only, "Findings only");
                    let findings = review.findings_only.then(|| ui.add(Button::new("Save findings CSV")));
                    for (key, response) in [
                        ("bom:spot-points-export", Some(&save)),
                        ("bom:spot-points-findings-only", Some(&filter)),
                        ("bom:spot-points-export-findings", findings.as_ref()),
                    ] {
                        if let Some(response) = response {
                            let visible = response.rect.intersect(ui.clip_rect());
                            if visible.is_positive() {
                                hits.insert(key.into(), visible);
                            }
                        }
                    }
                    let save_findings = findings.is_some_and(|response| response.clicked());
                    (save.clicked() || save_findings).then_some(save_findings)
                }).inner;
                let report = &review.data;
                if let Some(findings_only) = save_findings_only {
                    let (title, file_name, (text, _)) = if findings_only {
                        ("Export spot findings", "spot-findings.csv", EngineState::spot_findings_csv(report))
                    } else {
                        ("Export spot review", "spot-review.csv", EngineState::spot_review_csv(report))
                    };
                    request = Some(SaveRequest {
                        title: title.into(),
                        file_name: file_name.into(),
                        body: SaveBody::NewText(text),
                    });
                }
                let id = report["set"].as_str().unwrap_or_default();
                let stage = match report["stage"].as_str() {
                    Some("PREPARED") => "Prepared",
                    Some("AS_WELDED") => "As welded",
                    _ => "As machined",
                };
                let spots = report["spots"].as_array().map_or(&[][..], Vec::as_slice);
                let displayed = spots.iter().filter(|spot| !review.findings_only || EngineState::spot_review_has_findings(spot));
                if review.findings_only {
                    let shown = displayed.clone().count();
                    let total = spots.len();
                    if shown == 0 {
                        let empty = ui.label(format!("No points with findings (0 of {total})"));
                        hits.insert("bom:spot-points-filter-empty".into(), empty.rect);
                    } else {
                        ui.label(format!("Showing {shown} of {total} points"));
                    }
                }
                let heading = super::bom::stack_table(ui, report, &format!("{id} · {stage} stock (mm)"), displayed, |ui, spot| {
                    let id = spot["station"].as_str().unwrap_or_default();
                    ui.horizontal(|ui| {
                        let title = ui.strong(id);
                        hits.insert(format!("bom:spot-points-row:{id}"), title.rect);
                        if spot["status"] == "ATTACHED" {
                            if let (Some(body), Some(face)) = (
                                spot["attachment"]["body"].as_str(), spot["attachment"]["face"].as_str(),
                            ) {
                                let button = ui.small_button("Select face").on_hover_text(face);
                                let visible = button.rect.intersect(ui.clip_rect());
                                if visible.is_positive() {
                                    hits.insert(format!("bom:spot-points-select-face:{id}"), visible);
                                }
                                if button.clicked() {
                                    editor.message = select_attached_face(state, body, face).err();
                                }
                            }
                        }
                    });
                });
                hits.insert("bom:spot-points-report".into(), heading);
            } else {
                editor.report = None;
            }
        }
        ui.data_mut(|data| data.insert_temp(key, editor));
    });
    hits.insert("bom:spot-point-sets".into(), panel.header_response.rect);
    request
}

fn select_attached_face(state: &mut EngineState, body: &str, face: &str) -> Result<(), String> {
    let mut faces = state.scene.solids().iter().flat_map(|solid| {
        solid.faces.iter().enumerate()
            .filter(move |(_, candidate)| candidate.name == face)
            .map(move |(index, _)| (solid, index))
    });
    let missing = || format!("Missing displayed face {face} on {body}");
    let (solid, index) = faces.next().ok_or_else(missing)?;
    if faces.next().is_some() {
        return Err(format!("Face {face} has multiple scene matches"));
    }
    if solid.name != body {
        return Err(missing());
    }
    if !solid.visible || !solid.visibility.is_face_visible(index) {
        return Err(format!("Show face {face} on {body} before selecting it"));
    }
    state.clear_selection();
    state.select_by_name("face", face);
    Ok(())
}

#[cfg(not(target_arch = "wasm32"))]
fn show_attachment(
    ui: &mut egui::Ui,
    state: &mut EngineState,
    set: &SpotPointSet,
    editor: &mut Editor,
    hits: &mut HashMap<String, egui::Rect>,
) {
    let Some(first) = set.points.first() else { return };
    if !set.points.iter().any(|point| Some(point.id.as_str()) == editor.attachment_point.as_deref()) {
        editor.attachment_point = Some(first.id.clone());
    }
    ui.horizontal_wrapped(|ui| {
        let selector = egui::ComboBox::from_id_salt("spot-attachment-point")
            .selected_text(editor.attachment_point.as_deref().unwrap_or(&first.id))
            .show_ui(ui, |ui| {
                for point in &set.points {
                    let selected = editor.attachment_point.as_ref() == Some(&point.id);
                    let row = ui.selectable_label(selected, &point.id);
                    hits.insert(format!("bom:spot-points-attachment-point:{}", point.id), row.rect);
                    if row.clicked() {
                        editor.attachment_point = Some(point.id.clone());
                    }
                }
            });
        let enabled = state.history.locked().is_none() && state.history.busy().is_none()
            && !state.run_pending() && state.expression_preview().is_none();
        let attach = ui.add(Button::new("Use selected face").enabled(enabled));
        for (key, rect) in [
            ("bom:spot-points-attachment-point", selector.response.rect),
            ("bom:spot-points-use-face", attach.rect),
        ] {
            let visible = rect.intersect(ui.clip_rect());
            if visible.is_positive() {
                hits.insert(key.into(), visible);
            }
        }
        if attach.clicked() {
            let point = editor.attachment_point.as_deref().unwrap_or(&first.id).to_owned();
            let result = (|| {
                if serde_json::from_str::<SpotPointSet>(&editor.draft).ok().as_ref() != Some(set) {
                    return Err("Save or reload the point-set draft before changing an attachment".into());
                }
                let faces = &state.emphasis.selected_faces;
                if faces.len() != 1 {
                    return Err("Select one stock face in the viewport".into());
                }
                let face = faces.iter().next().expect("one selected face").clone();
                state.reattach_spot_point(&set.id, &point, &face)
            })();
            match result {
                Ok(updated) if &updated == set => {
                    editor.message = Some(format!("{point} is already attached to that face"));
                }
                Ok(updated) => {
                    editor.load(&updated, true);
                    editor.message = Some(format!("Attached {point}"));
                }
                Err(error) => editor.message = Some(error),
            }
        }
    });
}

fn model_stamp(state: &EngineState) -> (u64, u64, u64) {
    (
        state.history_revision(),
        state.applied_generation(),
        brep_render::brep_kernel::parts_library_revision(),
    )
}
