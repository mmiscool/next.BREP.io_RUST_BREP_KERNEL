//! Revisioned part-local dimensions for a pair of frame gussets.
use crate::ui_kit::{text_input, Button};
use brep_render::engine_state::EngineState;
use eframe::egui;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::{BTreeMap, HashMap};

const KEY: &str = "gussetPairs";
type Library = BTreeMap<String, Template>;

#[derive(Clone, PartialEq, Deserialize, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct Template {
    pub name: String,
    pub revision: String,
    pub thickness: f64,
    pub leg1: f64,
    pub leg2: f64,
    /// Centre-to-centre distance along the joint in mm.
    pub spacing: f64,
}

impl Template {
    fn key(&self) -> Result<String, String> {
        for field in [&self.name, &self.revision] {
            if field.is_empty()
                || field.trim() != field
                || field.contains('@')
                || field.chars().any(char::is_control)
            {
                return Err("Enter a name and revision without @ or outer spaces".into());
            }
        }
        if [self.thickness, self.leg1, self.leg2, self.spacing]
            .iter()
            .any(|value| !value.is_finite() || *value <= 0.)
        {
            return Err("Use positive dimensions in mm".into());
        }
        if self.spacing <= self.thickness {
            return Err("Centre spacing must exceed plate thickness".into());
        }
        Ok(format!("{}@{}", self.name, self.revision))
    }
}

fn load(state: &EngineState) -> Result<Library, String> {
    let Some(block) = state.history.document_block(KEY) else {
        return Ok(Library::new());
    };
    let records: Library = serde_json::from_value(block.clone())
        .map_err(|error| format!("Invalid gusset pair library: {error}"))?;
    for (key, record) in &records {
        if record.key()? != *key {
            return Err(format!("Invalid gusset pair key {key}"));
        }
    }
    Ok(records)
}

pub fn list(state: &EngineState) -> Result<Value, String> {
    Ok(json!({"templates":load(state)?}))
}

pub fn save(state: &mut EngineState, template: Template) -> Result<Value, String> {
    if let Some(reason) = state.history.locked().or_else(|| state.history.busy()) {
        return Err(reason.into());
    }
    if state.run_pending() {
        return Err("Wait for the current rebuild".into());
    }
    let key = template.key()?;
    let mut records = load(state)?;
    if let Some(saved) = records.get(&key) {
        if saved != &template {
            return Err("Choose a new gusset pair revision".into());
        }
    } else {
        records.insert(key, template);
        state
            .history
            .set_document_block(KEY, Some(json!(records)), None);
        state.dirty = true;
    }
    Ok(json!({"templates":records}))
}

fn place_template(
    state: &mut EngineState,
    key: &str,
    template: &Template,
    faces: &[String; 2],
    midpoint: f64,
) -> Result<Value, String> {
    state.place_gusset_pair(
        key,
        faces,
        template.thickness,
        [template.leg1, template.leg2],
        template.spacing,
        midpoint,
    )
}

pub fn place(
    state: &mut EngineState,
    key: &str,
    faces: &[String; 2],
    midpoint: f64,
) -> Result<Value, String> {
    let library = load(state)?;
    let template = library.get(key).ok_or("Missing gusset pair template")?;
    place_template(state, key, template, faces, midpoint)
}

#[derive(Clone)]
struct Editor {
    key: String,
    draft: Template,
    midpoint: f64,
    message: Option<String>,
}

impl Default for Editor {
    fn default() -> Self {
        Self {
            key: String::new(),
            draft: Template {
                name: String::new(),
                revision: String::new(),
                thickness: 3.,
                leg1: 20.,
                leg2: 20.,
                spacing: 16.,
            },
            midpoint: 0.,
            message: None,
        }
    }
}

pub(super) fn show(
    ui: &mut egui::Ui,
    state: &mut EngineState,
    document_id: u64,
    hits: &mut HashMap<String, egui::Rect>,
) {
    if state.history_has_assembly() {
        return;
    }
    let panel = ui.collapsing("Gusset pairs", |ui| {
        let library = match load(state) {
            Ok(library) => library,
            Err(error) => {
                ui.label(error);
                return;
            }
        };
        let id = ui.id().with(("gusset-pairs", document_id));
        let mut editor = ui
            .data_mut(|data| data.remove_temp::<Editor>(id))
            .unwrap_or_default();
        if !library.contains_key(&editor.key) {
            editor.key = library.keys().next().cloned().unwrap_or_default();
        }
        let selected = if editor.key.is_empty() {
            "Select template"
        } else {
            &editor.key
        };
        egui::ComboBox::from_id_salt("gusset-pair-template")
            .selected_text(selected)
            .show_ui(ui, |ui| {
                for key in library.keys() {
                    ui.selectable_value(&mut editor.key, key.clone(), key);
                }
            });
        if let Some(template) = library.get(&editor.key) {
            ui.label(format!(
                "{} and {} mm legs · {} mm plate · {} mm centres",
                template.leg1, template.leg2, template.thickness, template.spacing
            ));
            let selection = state.selection_value();
            let faces: Option<[String; 2]> =
                serde_json::from_value(selection["faces"].clone()).ok();
            if let Some(faces) = &faces {
                ui.label(format!(
                    "First leg on {} · second leg on {}",
                    faces[0], faces[1]
                ));
            } else {
                ui.label("Select two planar seats in leg order.");
            }
            ui.horizontal_wrapped(|ui| {
                ui.label("Pair midpoint offset");
                ui.add(
                    egui::DragValue::new(&mut editor.midpoint)
                        .speed(0.1)
                        .suffix(" mm"),
                );
            });
            let ready = faces.is_some()
                && !state.run_pending()
                && state.history.locked().is_none()
                && state.history.busy().is_none()
                && state.expression_preview().is_none();
            let button = ui.add(Button::new("Place gusset pair").enabled(ready));
            hits.insert("bom:gusset-pair-place".into(), button.rect);
            if button.clicked() {
                if let Some(faces) = faces {
                    editor.message = Some(
                        match place_template(state, &editor.key, template, &faces, editor.midpoint)
                        {
                            Ok(placed) => format!(
                                "Placed {} and {}",
                                placed["plates"][0].as_str().unwrap_or_default(),
                                placed["plates"][1].as_str().unwrap_or_default()
                            ),
                            Err(error) => error,
                        },
                    );
                }
            }
        }
        ui.collapsing("New template revision", |ui| {
            if let Some(template) = library.get(&editor.key) {
                if ui.add(Button::new("Copy selected dimensions")).clicked() {
                    editor.draft = template.clone();
                    editor.draft.revision.clear();
                }
            }
            let draft = &mut editor.draft;
            text_input(&mut draft.name)
                .id(id.with("name"))
                .placeholder("Name")
                .show(ui);
            text_input(&mut draft.revision)
                .id(id.with("revision"))
                .placeholder("Revision")
                .show(ui);
            for (label, value) in [
                ("Plate thickness", &mut draft.thickness),
                ("First leg", &mut draft.leg1),
                ("Second leg", &mut draft.leg2),
                ("Centre spacing", &mut draft.spacing),
            ] {
                ui.horizontal_wrapped(|ui| {
                    ui.label(label);
                    ui.add(egui::DragValue::new(value).speed(0.1).suffix(" mm"));
                });
            }
            let editable = !state.run_pending()
                && state.history.locked().is_none()
                && state.history.busy().is_none();
            if ui
                .add(Button::new("Save template").enabled(editable))
                .clicked()
            {
                editor.message = Some(
                    match draft
                        .key()
                        .and_then(|key| save(state, draft.clone()).map(|_| key))
                    {
                        Ok(key) => {
                            let message = format!("Saved {key}");
                            editor.key = key;
                            message
                        }
                        Err(error) => error,
                    },
                );
            }
        });
        if let Some(message) = &editor.message {
            ui.label(message);
        }
        ui.data_mut(|data| data.insert_temp(id, editor));
    });
    hits.insert("bom:gusset-pairs".into(), panel.header_response.rect);
}
