//! The BOM and automation project the same document-scoped joint identities.
use brep_render::brep_kernel::feature_pipeline::weldment::View;
use brep_render::engine_state::{EngineState, WeldJointRow};
use eframe::egui;
use serde::Serialize;
use serde_json::{json, Value};
use std::collections::{BTreeMap, HashMap};

#[derive(Serialize)]
struct Entry {
    #[serde(flatten)]
    joint: WeldJointRow,
    procedure: Option<String>,
    drawings: Vec<DrawingLink>,
}

#[derive(Clone, Serialize)]
#[serde(rename_all = "camelCase")]
struct DrawingLink {
    sheet: String,
    sheet_name: String,
    placement: String,
    view: String,
    annotation: String,
}

enum JointAction {
    Select(String),
    Callout(String),
    Drawing(String, DrawingLink),
}

fn entries(state: &EngineState) -> Result<Vec<Entry>, String> {
    let assignments = super::procedures::assignments(state)?;
    let sheets = state.sheet_state();
    let mut placements = BTreeMap::<&str, Vec<_>>::new();
    for sheet in &sheets.sheets {
        for placement in &sheet.views {
            placements
                .entry(&placement.view)
                .or_default()
                .push((sheet, placement));
        }
    }
    Ok(state
        .weld_joint_rows()
        .into_iter()
        .map(|joint| {
            let procedure = assignments.get(&joint.id).cloned();
            let drawings = joint
                .callouts
                .iter()
                .filter(|callout| callout.enabled)
                .flat_map(|callout| {
                    placements
                        .get(callout.view.as_str())
                        .into_iter()
                        .flatten()
                        .map(move |(sheet, placement)| DrawingLink {
                            sheet: sheet.id.clone(),
                            sheet_name: sheet.name.clone(),
                            placement: placement.id.clone(),
                            view: callout.view.clone(),
                            annotation: callout.annotation.clone(),
                        })
                })
                .collect();
            Entry {
                joint,
                procedure,
                drawings,
            }
        })
        .collect())
}

pub fn read(state: &EngineState) -> Result<Value, String> {
    Ok(json!({"version": 1, "stage": state.weldment_state().view, "joints": entries(state)?}))
}

pub(super) fn show(
    ui: &mut egui::Ui,
    state: &mut EngineState,
    hits: &mut HashMap<String, egui::Rect>,
) {
    let mut action = None;
    let tree = ui.collapsing("Weld joint tree", |ui| {
        let entries = match entries(state) {
            Ok(entries) => entries,
            Err(message) => {
                ui.label(message);
                return;
            }
        };
        let stage = match state.weldment_state().view {
            View::Prepared => "Prepared",
            View::AsWelded => "As welded",
            View::AsMachined => "As machined",
        };
        ui.label(stage);
        let mut groups = BTreeMap::<Vec<&str>, Vec<&Entry>>::new();
        for entry in &entries {
            let mut participants = entry
                .joint
                .participants
                .iter()
                .map(|part| part.solid.as_str())
                .collect::<Vec<_>>();
            participants.sort_unstable();
            participants.dedup();
            groups.entry(participants).or_default().push(entry);
        }
        egui::ScrollArea::vertical()
            .id_salt("weld-joint-tree")
            .max_height(230.0)
            .show(ui, |ui| {
                for (participants, entries) in groups {
                    let title = if participants.is_empty() {
                        "Participants unavailable".into()
                    } else {
                        participants.join(" / ")
                    };
                    egui::CollapsingHeader::new(title)
                        .id_salt(&participants)
                        .default_open(true)
                        .show(ui, |ui| {
                            for entry in entries {
                                let row = &entry.joint;
                                let selected = state.weld_joint_selected(&row.id);
                                let label = format!(
                                    "{} · {} · {}",
                                    row.id,
                                    brep_render::features::feature_plain_name(&row.kind),
                                    row.status
                                );
                                let button = ui.add_enabled(
                                    !state.run_pending(),
                                    egui::Button::selectable(selected, label),
                                );
                                hits.insert(format!("bom:weld-joint:{}", row.id), button.rect);
                                if button.clicked() {
                                    action = Some(JointAction::Select(row.id.clone()));
                                }
                                if selected {
                                    if let Some(detail_action) = joint_details(ui, entry, hits) {
                                        action = Some(detail_action);
                                    }
                                }
                            }
                        });
                }
            });
    });
    hits.insert("bom:weld-joints".into(), tree.header_response.rect);
    match action {
        Some(JointAction::Select(id)) => {
            state.select_weld_joint(&id);
        }
        Some(JointAction::Callout(id)) => {
            state.pmi_select_annotation(&id);
        }
        Some(JointAction::Drawing(weld, link)) => {
            if let Err(error) =
                state.show_weld_on_sheet(&weld, &link.sheet, &link.placement, &link.annotation)
            {
                state.push_notice(error);
            }
        }
        None => {}
    }
}

fn joint_details(
    ui: &mut egui::Ui,
    entry: &Entry,
    hits: &mut HashMap<String, egui::Rect>,
) -> Option<JointAction> {
    let row = &entry.joint;
    let mut selected = None;
    ui.indent(&row.id, |ui| {
        if let Some(procedure) = &entry.procedure {
            ui.label(format!("Procedure {procedure}"));
        }
        for part in &row.participants {
            if let Some(path) = &part.occurrence_path {
                ui.small(format!("Occurrence {path}"));
            }
            if !part.present {
                ui.small(format!("{} · Absent from scene", part.solid));
            }
        }
        for reference in &row.references {
            ui.small(format!(
                "{} · {}",
                reference.name,
                reference.kind.unwrap_or("Unavailable")
            ));
        }
        for face in &row.solved_faces {
            ui.small(format!("Fitted face {face}"));
        }
        for link in &row.callouts {
            if link.enabled {
                let button =
                    ui.small_button(format!("Show callout {} in {}", link.annotation, link.view));
                hits.insert(
                    format!("bom:weld-callout:{}:{}", link.view, link.annotation),
                    button.rect,
                );
                if button.clicked() {
                    selected = Some(JointAction::Callout(link.annotation.clone()));
                }
            } else {
                ui.small(format!(
                    "Callout {} in {} · Disabled",
                    link.annotation, link.view
                ));
            }
        }
        for link in &entry.drawings {
            let name = if link.sheet_name.is_empty() {
                &link.sheet
            } else {
                &link.sheet_name
            };
            let button = ui.small_button(format!(
                "Show on {name} · {} · {}",
                link.placement, link.annotation
            ));
            hits.insert(
                format!(
                    "bom:weld-drawing:{}:{}:{}",
                    link.sheet, link.placement, link.annotation
                ),
                button.rect,
            );
            if button.clicked() {
                selected = Some(JointAction::Drawing(row.id.clone(), link.clone()));
            }
        }
    });
    selected
}
