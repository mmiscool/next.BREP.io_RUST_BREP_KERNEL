use super::*;
use crate::panels::cam::weld_job::{InputStamp, input_stamp};
use crate::panels::file::{SaveBody, SaveRequest};
use crate::ui_kit;
use eframe::egui;
use serde_json::Value;
use std::collections::HashMap;

pub(in crate::panels::cam) struct Panel {
    job: Option<String>,
    draft: Option<Settings>,
    review: Option<Result<Review, String>>,
    stamp: Option<InputStamp>,
    selected: Option<String>,
}

fn default_settings(state: &EngineState, doc: &CamDocument) -> Settings {
    Settings {
        setup: doc
            .setups
            .first()
            .map(|setup| setup.id.as_str().to_owned())
            .unwrap_or_default(),
        weld: spot_welds(state).next().unwrap_or_default().to_owned(),
        ..Settings::default()
    }
}

pub(in crate::panels::cam) fn spot_welds(state: &EngineState) -> impl Iterator<Item = &str> {
    state.history.features().iter().filter_map(|row| {
        (row["type"] == "WELD.SPOT")
            .then(|| row["inputParams"]["id"].as_str())
            .flatten()
    })
}

impl Panel {
    pub(in crate::panels::cam) fn new(state: &EngineState, doc: &CamDocument) -> Self {
        let job = doc.spot_weld_jobs.keys().next().cloned();
        let draft = job.is_none().then(|| default_settings(state, doc));
        Self {
            job,
            draft,
            review: None,
            stamp: None,
            selected: None,
        }
    }

    pub(in crate::panels::cam) fn is_stale(&self, state: &EngineState) -> bool {
        self.stamp != Some(input_stamp(state))
    }

    fn refresh(&mut self, state: &EngineState) {
        self.review = Some(read(state, self.job.as_deref(), self.draft.clone()));
        self.stamp = Some(input_stamp(state));
    }

    pub(in crate::panels::cam) fn show(
        &mut self,
        ui: &mut egui::Ui,
        state: &mut EngineState,
        doc: &CamDocument,
        hits: &mut HashMap<String, egui::Rect>,
        saves: &mut Vec<SaveRequest>,
    ) -> (bool, Option<Value>) {
        if ui.button("Close spot station job").clicked()
            || ui.input(|input| input.key_pressed(egui::Key::Escape))
        {
            return (true, None);
        }
        ui.heading("Spot station job");
        ui.label(NOTICE);
        let mut chosen = self.job.clone();
        egui::ComboBox::from_id_salt("spot-station-job")
            .selected_text(
                self.job
                    .as_ref()
                    .and_then(|id| doc.spot_weld_jobs.get(id))
                    .and_then(|entry| entry["settings"]["name"].as_str())
                    .unwrap_or("New job"),
            )
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut chosen, None, "New job");
                for job in jobs(doc) {
                    ui.selectable_value(&mut chosen, Some(job.id), job.name);
                }
            });
        if chosen != self.job {
            self.job = chosen;
            self.draft = self.job.is_none().then(|| default_settings(state, doc));
            self.review = None;
            self.selected = None;
        }

        if self.draft.is_none() && self.review.is_none() && !state.run_pending() {
            self.refresh(state);
        }
        if let Some(Ok(review)) = &self.review {
            if self.draft.is_none() && ui.button("Edit and review job").clicked() {
                self.draft = Some(review.settings.clone());
            }
        }
        if let Some(settings) = &mut self.draft {
            let before = settings.clone();
            ui.horizontal(|ui| {
                ui.label("Name");
                ui.text_edit_singleline(&mut settings.name);
            });
            ui.horizontal(|ui| {
                ui.label("Setup");
                egui::ComboBox::from_id_salt("spot-station-setup")
                    .selected_text(
                        doc.setup(&settings.setup)
                            .map_or("Select setup", |setup| &setup.name),
                    )
                    .show_ui(ui, |ui| {
                        for setup in &doc.setups {
                            ui.selectable_value(
                                &mut settings.setup,
                                setup.id.as_str().to_owned(),
                                &setup.name,
                            );
                        }
                    });
            });
            ui.horizontal(|ui| {
                ui.label("Spot weld");
                egui::ComboBox::from_id_salt("spot-station-weld")
                    .selected_text(if settings.weld.is_empty() {
                        "Select spot weld"
                    } else {
                        &settings.weld
                    })
                    .show_ui(ui, |ui| {
                        for weld in spot_welds(state) {
                            ui.selectable_value(&mut settings.weld, weld.to_owned(), weld);
                        }
                    });
            });
            if *settings != before {
                self.review = None;
            }
        }

        let refresh = ui.add(ui_kit::Button::new("Review current inputs"));
        hits.insert("cam:spot-job:review".into(), refresh.rect);
        if refresh.clicked() {
            self.refresh(state);
        }

        let stale = self.is_stale(state);
        let mut overlay = None;
        let mut saving = None;
        match &self.review {
            Some(Ok(review)) => {
                let status = if stale {
                    "Inputs changed. Review current inputs."
                } else {
                    match review.status {
                        JobStatus::Draft => "Ready to save",
                        JobStatus::Current => "Current saved job",
                        JobStatus::Blocked => "Blocked",
                        JobStatus::Stale => "Stale saved job",
                    }
                };
                ui.strong(status);
                if let Some(key) = &review.observed.procedure {
                    ui.label(format!("Procedure {key}"));
                }
                for issue in &review.issues {
                    ui_kit::status::warn(ui, issue);
                }

                if let Some(settings) = &self.draft {
                    let preview = review
                        .preview_fingerprint
                        .as_ref()
                        .filter(|_| !stale && review.status == JobStatus::Draft);
                    let save = ui_kit::button::add_enabled(
                        ui,
                        preview.is_some(),
                        ui_kit::Button::new("Save reviewed job"),
                    );
                    hits.insert("cam:spot-job:save".into(), save.rect);
                    if let Some(preview) = preview.filter(|_| save.clicked()) {
                        saving = Some((settings.clone(), preview.clone()));
                    }
                } else {
                    let export = ui_kit::button::add_enabled(
                        ui,
                        !stale && review.status == JobStatus::Current,
                        ui_kit::Button::new("Save station CSV"),
                    );
                    hits.insert("cam:spot-job:export".into(), export.rect);
                    if let Some(reason) = export.clicked().then(|| state.body_readable().err()).flatten() {
                        state.push_notice(reason);
                    } else if export.clicked() {
                        if let Ok((text, _)) = review.csv() {
                            saves.push(SaveRequest {
                                title: "Export spot station job".into(),
                                file_name: "spot-station-job.csv".into(),
                                body: SaveBody::NewText(text),
                            });
                        }
                    }
                }

                for row in &review.stations {
                    let selected = self.selected.as_ref() == Some(&row.station);
                    let title = if row.observed.is_some() {
                        row.station.clone()
                    } else {
                        format!("{} · Blocked", row.station)
                    };
                    let inspect = ui.selectable_label(selected, title);
                    let visible = inspect.rect.intersect(ui.clip_rect());
                    if visible.is_positive() {
                        hits.insert(format!("cam:spot-job:station:{}", row.station), visible);
                    }
                    if inspect.clicked() {
                        self.selected = Some(row.station.clone());
                    }
                    for finding in &row.findings {
                        ui_kit::status::warn(ui, finding);
                    }
                    if self.selected.as_ref() == Some(&row.station) {
                        if let Some(contacts) = &row.observed {
                            ui.label(contact_text("Upper", &contacts.upper));
                            ui.label(contact_text("Lower", &contacts.lower));
                            if !stale {
                                if let Some(frame) = &review.observed.frame {
                                    overlay = contact_pair_overlay(contacts, frame);
                                }
                            }
                        }
                        if let Some(expected) = row
                            .expected
                            .as_ref()
                            .filter(|expected| row.observed.as_ref() != Some(expected))
                        {
                            ui.label(contact_text("Saved upper", &expected.upper));
                            ui.label(contact_text("Saved lower", &expected.lower));
                        }
                    }
                }
            }
            Some(Err(error)) => {
                ui_kit::status::error(ui, error);
            }
            None => {}
        }
        if let Some((settings, preview)) = saving {
            let result = save(state, self.job.as_deref(), settings, &preview);
            if let Ok(review) = &result {
                self.job.clone_from(&review.job);
                self.draft = None;
            }
            self.review = Some(result);
            self.stamp = Some(input_stamp(state));
        }
        (false, overlay)
    }
}

fn contact_text(label: &str, contact: &Contact) -> String {
    let [x, y, z] = contact.position_mm;
    format!(
        "{label} {} · {} · [{x:.3}, {y:.3}, {z:.3}] mm · thickness {:.3} mm · edge {:.3} mm",
        contact.body, contact.face, contact.thickness_mm, contact.edge_mm
    )
}

fn contact_pair_overlay(contacts: &Contacts, frame: &RigidTransform) -> Option<Value> {
    let to_model = frame.inverse();
    let inward = Point3::from(contacts.inward);
    let guide = if inward.x.abs() < 0.9 {
        Point3::X
    } else {
        Point3::Y
    };
    let across = inward.cross(guide).normalized()?.scale(1.5);
    let along = inward.cross(across);
    let mut positions = Vec::<f64>::new();
    let mut colors = Vec::<f32>::new();
    for (contact, color) in [
        (&contacts.upper, [1., 0.5, 0.1]),
        (&contacts.lower, [0.1, 0.9, 0.6]),
    ] {
        let center = Point3::from(contact.position_mm);
        for direction in [across, along, inward] {
            for point in [center.sub(direction), center.add(direction)] {
                positions.extend(<[f64; 3]>::from(to_model.apply_point(point)));
                colors.extend(color);
            }
        }
    }
    Some(json!({"name":"cam-weld","renderOrder":6,"lines":{"positions":positions,"colors":colors}}))
}
