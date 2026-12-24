//! Inspection and release controls shared by both saved-job panes.

use super::{
    CheckStatus, Checkpoint, Disposition, Inspection, JobRef, Report, Signature, Status,
    WaiverInput, append, configure, read, release,
};
use crate::ui_kit;
use brep_render::engine_state::{EngineState, WeldClashPhase};
use eframe::egui;
use std::collections::{BTreeMap, HashMap};

type Stamp = (super::super::InputStamp, Option<(u64, WeldClashPhase)>);
type Hits = HashMap<String, egui::Rect>;

#[derive(Default)]
struct SignatureDraft {
    reviewer: String,
    date: String,
    evidence: String,
}

impl SignatureDraft {
    fn value(&self) -> Signature {
        let evidence = self.evidence.trim();
        Signature {
            reviewer: self.reviewer.trim().into(),
            date: self.date.trim().into(),
            evidence: (!evidence.is_empty()).then(|| evidence.into()),
        }
    }

    fn show(&mut self, ui: &mut egui::Ui, prefix: &str, hits: &mut Hits) {
        for (key, label, text) in [
            ("reviewer", "Reviewer", &mut self.reviewer),
            ("date", "Date (YYYY-MM-DD)", &mut self.date),
            ("evidence", "Evidence reference", &mut self.evidence),
        ] {
            field(ui, prefix, hits, key, label, text);
        }
    }
}

#[derive(Default)]
pub(in crate::panels::cam::weld_job) struct Pane {
    job: Option<JobRef>,
    stamp: Option<Stamp>,
    cached: Option<Result<Report, String>>,
    basis: Option<(String, String)>,
    requirements: BTreeMap<String, String>,
    weld: Option<String>,
    checkpoint: Option<Checkpoint>,
    disposition: Option<Disposition>,
    method: String,
    inspection: SignatureDraft,
    release: SignatureDraft,
    reasons: BTreeMap<String, String>,
}

enum Action {
    Configure(BTreeMap<String, String>),
    Inspect(Inspection),
    CheckClashes(Vec<String>),
    CancelClashes(u64),
    Release(Signature, Vec<WaiverInput>),
}

fn field(
    ui: &mut egui::Ui,
    prefix: &str,
    hits: &mut Hits,
    key: &str,
    label: &str,
    text: &mut String,
) {
    ui.label(label);
    let response = ui.text_edit_singleline(text);
    hits.insert(format!("{prefix}:{key}"), response.rect);
}

impl Pane {
    pub(in crate::panels::cam::weld_job) fn show(
        &mut self,
        ui: &mut egui::Ui,
        state: &mut EngineState,
        job: JobRef,
        prefix: &str,
        hits: &mut Hits,
    ) {
        if self.job.as_ref() != Some(&job) {
            *self = Self {
                job: Some(job.clone()),
                ..Self::default()
            };
        }
        let prefix = format!("{prefix}:quality");
        let header = ui.collapsing("Inspection and release", |ui| {
            let clash_stamp = state
                .weld_clash_report()
                .map(|report| (report.job, report.phase));
            let stamp = (super::super::input_stamp(state), clash_stamp);
            if self.stamp != Some(stamp) || self.cached.is_none() {
                self.cached = Some(read(state, &job));
                self.stamp = Some(stamp);
            }
            let Some(result) = self.cached.take() else {
                return;
            };
            let action = match &result {
                Ok(report) => self.controls(ui, state, report, &prefix, hits),
                Err(error) => {
                    ui.label(error);
                    None
                }
            };
            self.cached = Some(result);
            if let Some(action) = action {
                let token = match self.cached.as_ref() {
                    Some(Ok(report)) => report.token.clone(),
                    _ => return,
                };
                let saved = match action {
                    Action::Configure(ndt) => configure(state, &job, &token, ndt).map(|_| ()),
                    Action::Inspect(inspection) => {
                        append(state, &job, &token, inspection).map(|_| ())
                    }
                    Action::CheckClashes(welds) => state.start_weld_clash(Some(&welds)).map(|_| ()),
                    Action::CancelClashes(id) => state.cancel_weld_clash(id),
                    Action::Release(signature, waivers) => {
                        release(state, &job, &token, signature, waivers).map(|_| ())
                    }
                };
                match saved {
                    Ok(()) => self.cached = None,
                    Err(reason) => state.push_notice(reason),
                }
            }
        });
        hits.insert(prefix, header.header_response.rect);
    }

    fn controls(
        &mut self,
        ui: &mut egui::Ui,
        state: &EngineState,
        report: &Report,
        prefix: &str,
        hits: &mut Hits,
    ) -> Option<Action> {
        let basis = (report.job_revision.clone(), report.model_revision.clone());
        if self.basis.as_ref() != Some(&basis) {
            self.basis = Some(basis);
            self.requirements = report
                .checklist
                .as_ref()
                .map_or_else(BTreeMap::new, |list| list.ndt.clone());
            self.inspection = SignatureDraft::default();
            self.release = SignatureDraft::default();
            self.reasons.clear();
            self.weld = None;
            self.checkpoint = None;
            self.disposition = None;
            self.method.clear();
        }
        let can_edit = report.job_current
            && state.history.locked().is_none()
            && state.history.busy().is_none();
        let mut action = None;
        ui.strong(report.status.label());
        if let Some(release) = report.releases.last() {
            ui.label(format!(
                "Release {} · {} · {}",
                release.id, release.signature.date, release.signature.reviewer
            ));
            for waiver in &release.waivers {
                ui.label(format!(
                    "Waiver · {} · {}",
                    waiver.finding.message, waiver.reason
                ));
            }
            if let Some(reference) = &release.signature.evidence {
                ui.label(reference);
            }
        }
        for hold in report.release_changes.iter().chain(&report.holds) {
            ui.colored_label(ui_kit::status::warning(ui.ctx()), hold);
        }
        ui.collapsing("Required checkpoints", |ui| {
            ui.label("Fit-up and visual inspection for each weld");
            for row in &report.rows {
                ui.push_id(&row.weld, |ui| {
                    let mut required = self.requirements.contains_key(&row.weld);
                    let check = ui_kit::checkbox(ui, &mut required, &format!("NDT · {}", row.label()));
                    hits.insert(format!("{prefix}:ndt:{}", row.weld), check.rect);
                    if required {
                        let method = self.requirements.entry(row.weld.clone()).or_default();
                        field(
                            ui,
                            prefix,
                            hits,
                            &format!("ndt-method:{}", row.weld),
                            "Required method",
                            method,
                        );
                    } else {
                        self.requirements.remove(&row.weld);
                    }
                });
            }
            self.requirements
                .retain(|weld, _| report.rows.iter().any(|row| row.weld == *weld));
            let changed = !report.checklist_current
                || report
                    .checklist
                    .as_ref()
                    .is_some_and(|list| list.ndt != self.requirements);
            let save = ui.add_enabled(
                can_edit && changed,
                ui_kit::Button::new("Save required checkpoints"),
            );
            hits.insert(format!("{prefix}:configure"), save.rect);
            if save.clicked() {
                action = Some(Action::Configure(self.requirements.clone()));
            }
        });

        if report.checklist.is_some() {
            for row in &report.rows {
                let checks = row
                    .checks
                    .iter()
                    .map(|check| format!("{} {}", check.checkpoint.label(), check.status.label()))
                    .collect::<Vec<_>>();
                ui.label(format!(
                    "{} · {} · {} · {}",
                    row.label(),
                    row.setup,
                    row.procedure,
                    checks.join(", ")
                ));
            }
            if report.checklist_current {
                ui.collapsing("Record checkpoint", |ui| {
                    self.inspection_form(ui, report, prefix, hits, can_edit, &mut action);
                });
            }
            if !report.inspections.is_empty() {
                ui.collapsing("Inspection history", |ui| {
                    egui::ScrollArea::vertical()
                        .id_salt("inspection-log")
                        .max_height(145.0)
                        .show(ui, |ui| {
                            for record in report.inspections.iter().rev() {
                                let entry = &record.inspection;
                                let current =
                                    report.rows.iter().flat_map(|row| &row.checks).any(|check| {
                                        check.inspection == Some(record.id)
                                            && check.status != CheckStatus::Stale
                                    });
                                let status = if current { "Current" } else { "History" };
                                ui.label(format!(
                                    "{} · {} · {} · {} · {} · {}",
                                    status,
                                    entry.weld,
                                    entry.checkpoint.label(),
                                    entry.disposition.label(),
                                    entry.signature.date,
                                    entry.signature.reviewer
                                ));
                                ui.small(format!(
                                    "{} · {} · {}",
                                    record.setup, record.procedure, entry.method
                                ));
                                if let Some(reference) = &entry.signature.evidence {
                                    ui.small(reference);
                                }
                            }
                        });
                });
            }

            ui.separator();
            if let Some(clash) = report.clash_review.as_ref().or_else(|| {
                report
                    .releases
                    .last()
                    .filter(|_| report.status == Status::Released)
                    .map(|release| &release.clash_review)
            }) {
                ui.label(format!(
                    "Clash review · {} candidate · {} exact-checked · {} skipped",
                    clash.candidate_pairs, clash.exact_checked_pairs, clash.skipped_pairs
                ));
            }
            if let Some(clash) = state
                .weld_clash_report()
                .filter(|clash| clash.phase.running())
            {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label(format!(
                        "Weld clash review · {}/{} checked",
                        clash.exact_checked_pairs, clash.candidate_pairs
                    ));
                    let cancel = ui.add(ui_kit::Button::new("Cancel"));
                    hits.insert(format!("{prefix}:clash-cancel"), cancel.rect);
                    if cancel.clicked() {
                        action = Some(Action::CancelClashes(clash.job));
                    }
                });
            } else {
                let start = ui.add_enabled(
                    can_edit && !report.rows.is_empty(),
                    ui_kit::Button::new("Check job weld clashes"),
                );
                hits.insert(format!("{prefix}:clash"), start.rect);
                if start.clicked() {
                    action = Some(Action::CheckClashes(
                        report.rows.iter().map(|row| row.weld.clone()).collect(),
                    ));
                }
            }

            let pending_release = report.status != Status::Released;
            let mut waivers = Vec::new();
            for finding in &report.findings {
                let names = finding.welds.join(", ");
                if finding.blocking {
                    ui.colored_label(
                        ui_kit::status::warning(ui.ctx()),
                        format!("{names} · {}", finding.message),
                    );
                    if pending_release {
                        let reason = self.reasons.entry(finding.id.clone()).or_default();
                        field(
                            ui,
                            prefix,
                            hits,
                            &format!("waiver:{}", finding.id),
                            "Waiver reason for this finding",
                            reason,
                        );
                        waivers.push(WaiverInput {
                            finding: finding.id.clone(),
                            reason: reason.trim().into(),
                        });
                    }
                } else {
                    ui.small(format!("{names} · {}", finding.message));
                }
            }
            if pending_release {
                self.release.show(ui, &format!("{prefix}:release"), hits);
                let ready = can_edit
                    && report.holds.is_empty()
                    && waivers.iter().all(|waiver| !waiver.reason.is_empty());
                let sign = ui.add_enabled(ready, ui_kit::Button::new("Record job release"));
                hits.insert(format!("{prefix}:release"), sign.rect);
                if sign.clicked() {
                    action = Some(Action::Release(self.release.value(), waivers));
                }
            }
        }
        action
    }

    fn inspection_form(
        &mut self,
        ui: &mut egui::Ui,
        report: &Report,
        prefix: &str,
        hits: &mut Hits,
        can_edit: bool,
        action: &mut Option<Action>,
    ) {
        let prefix = format!("{prefix}:inspection");
        let mut weld = self
            .weld
            .clone()
            .or_else(|| report.rows.first().map(|row| row.weld.clone()));
        let label = report.rows.iter().find(|row| weld.as_ref() == Some(&row.weld))
            .map_or_else(|| weld.as_deref().unwrap_or("Weld").to_owned(), |row| row.label());
        let picker = egui::ComboBox::from_id_salt("inspection-weld")
            .selected_text(label)
            .show_ui(ui, |ui| {
                for row in &report.rows {
                    let option = ui.selectable_value(&mut weld, Some(row.weld.clone()), row.label());
                    hits.insert(format!("{prefix}:weld:{}", row.weld), option.rect);
                }
            });
        hits.insert(format!("{prefix}:weld"), picker.response.rect);
        if self.weld != weld {
            self.weld = weld;
            self.checkpoint = None;
            self.method.clear();
        }
        let Some(row) = report
            .rows
            .iter()
            .find(|row| self.weld.as_ref() == Some(&row.weld))
        else {
            return;
        };
        let mut checkpoint = self.checkpoint.or_else(|| {
            row.checks
                .iter()
                .find(|check| check.status != CheckStatus::Accepted)
                .or_else(|| row.checks.last())
                .map(|check| check.checkpoint)
        });
        let pick = egui::ComboBox::from_id_salt("inspection-checkpoint")
            .selected_text(checkpoint.map_or("Choose", Checkpoint::label))
            .show_ui(ui, |ui| {
                for check in &row.checks {
                    let option = ui.selectable_value(
                        &mut checkpoint,
                        Some(check.checkpoint),
                        check.checkpoint.label(),
                    );
                    hits.insert(
                        format!("{prefix}:checkpoint:{}", check.checkpoint.label()),
                        option.rect,
                    );
                }
            });
        hits.insert(format!("{prefix}:checkpoint"), pick.response.rect);
        if checkpoint != self.checkpoint {
            self.checkpoint = checkpoint;
            self.method = row
                .checks
                .iter()
                .find(|check| Some(check.checkpoint) == checkpoint)
                .and_then(|check| check.method.clone())
                .unwrap_or_default();
        }
        let Some(checkpoint) = checkpoint else { return };
        let variants = [
            Disposition::Accepted,
            Disposition::Hold,
            Disposition::Rework,
            Disposition::Rejected,
        ];
        let picker = egui::ComboBox::from_id_salt("inspection-disposition")
            .selected_text(self.disposition.map_or("Disposition", Disposition::label))
            .show_ui(ui, |ui| {
                for disposition in variants {
                    let option = ui.selectable_value(
                        &mut self.disposition,
                        Some(disposition),
                        disposition.label(),
                    );
                    hits.insert(
                        format!("{prefix}:disposition:{}", disposition.label()),
                        option.rect,
                    );
                }
            });
        hits.insert(format!("{prefix}:disposition"), picker.response.rect);
        field(ui, &prefix, hits, "method", "Method", &mut self.method);
        self.inspection.show(ui, &prefix, hits);
        let save = ui.add_enabled(
            can_edit && self.disposition.is_some(),
            ui_kit::Button::new("Record inspection"),
        );
        hits.insert(format!("{prefix}:save"), save.rect);
        if let Some(disposition) = self.disposition.filter(|_| save.clicked()) {
            *action = Some(Action::Inspect(Inspection {
                weld: row.weld.clone(),
                checkpoint,
                disposition,
                method: self.method.trim().into(),
                signature: self.inspection.value(),
            }));
        }
    }
}
