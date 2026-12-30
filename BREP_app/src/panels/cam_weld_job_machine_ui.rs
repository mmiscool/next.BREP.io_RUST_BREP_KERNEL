use super::{
    apply_travel_proposal, saved, travel_proposal, CheckState, Placement, Report, Runtime, Saved,
    SeamPair, SeamPairs, Settings, SetupBinding, TravelPlanRequest, TravelProposal,
};
use crate::document::cam::CamDocument;
use crate::panels::cam::weld_job::{input_stamp, quality::JobRef, InputStamp};
use crate::ui_kit;
use brep_cam::weld::machine::{
    CrownBranch, CrownReach, Finding, FindingKind, MachineLinkClearance, MachineLinkObstacle,
    ParkedUnwind, PhaseReport, Role, Status, WeldMachine, NOTICE,
};
use brep_cam::{MachineKind, Point3, RigidTransform};
use brep_render::engine_state::EngineState;
use eframe::egui;
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet, HashMap};

#[path = "cam_weld_job_machine_timeline_ui.rs"]
mod timeline;

#[derive(Default)]
pub(in crate::panels::cam) struct Pane {
    job: Option<JobRef>,
    settings: Settings,
    observation: Option<CheckState>,
    saved: Option<Result<Saved, String>>,
    stamp: Option<InputStamp>,
    selected: Option<(usize, usize)>,
    timeline: timeline::Pane,
    flexible_seams: BTreeMap<String, BTreeSet<String>>,
    travel: Option<(TravelPlanRequest, Result<TravelProposal, String>)>,
    pub(in crate::panels::cam) overlay: Option<Value>,
}

impl Pane {
    pub(in crate::panels::cam) fn show(
        &mut self,
        ui: &mut egui::Ui,
        state: &mut EngineState,
        doc: &CamDocument,
        runtime: &mut Runtime,
        job: JobRef,
        setups: BTreeSet<&str>,
        pairs: &SeamPairs<'_>,
        prefix: &str,
        hits: &mut HashMap<String, egui::Rect>,
    ) {
        self.overlay = None;
        let machines: Vec<_> = setups
            .iter()
            .map(|&setup| {
                (
                    setup,
                    doc.setup(setup)
                        .and_then(|setup| setup.machine.as_ref())
                        .and_then(|id| doc.machine(id.as_str())),
                )
            })
            .collect();
        if !doc.weld_machine_reports.contains_key(&job.id)
            && !machines.iter().any(|(_, m)| {
                m.as_ref()
                    .is_some_and(|m| matches!(m.kind, MachineKind::Welding { .. }))
            })
        {
            return;
        }
        if self.job.as_ref() != Some(&job) {
            *self = Self {
                job: Some(job.clone()),
                ..Self::default()
            };
            if let Ok(Some(report)) = super::saved_record(doc, &job) {
                self.settings = report.settings;
            }
        }
        let prefix = format!("{prefix}:machine");
        let section = ui.collapsing("Machine qualification", |ui| {
            ui.label(NOTICE);
            if self.stamp != Some(input_stamp(state)) {
                self.stamp = Some(input_stamp(state));
                self.saved = Some(saved(state, &job));
                self.observation = None;
                self.selected = None;
                self.timeline.clear();
                self.travel = None;
            }
            if let Some(id) = runtime.id_for(&job) {
                if self
                    .observation
                    .as_ref()
                    .is_none_or(|check| check.id != id || check.status == "running")
                {
                    self.observation = runtime.state(state, id).ok();
                }
            } else {
                self.observation = None;
            }
            let busy = self
                .observation
                .as_ref()
                .is_some_and(|check| check.status == "running");
            for (setup, machine) in &machines {
                ui.push_id(setup, |ui| {
                    let Some((name, model)) = machine.as_ref().and_then(|m| match &m.kind {
                        MachineKind::Welding { model } => Some((&m.name, model)),
                        _ => None,
                    }) else {
                        ui.label(format!(
                            "{setup} · Assign a welding machine in the CAM setup"
                        ));
                        return;
                    };
                    let setup_panel = ui.collapsing(format!("{setup} · {name}"), |ui| {
                        ui.add_enabled_ui(!busy, |ui| {
                            let placement =
                                self.settings.setups.entry((*setup).into()).or_default();
                            let limits = model.limits();
                            if placement.start_axes.len() != limits.len()
                                || placement.end_axes.len() != limits.len()
                            {
                                ui.label("Enter the start and end coordinates for this setup.");
                                if ui
                                    .add(ui_kit::Button::new("Set axis coordinates"))
                                    .clicked()
                                {
                                    placement.start_axes = limits
                                        .iter()
                                        .map(|axis| 0.0_f64.clamp(axis.min, axis.max))
                                        .collect();
                                    placement.end_axes = placement.start_axes.clone();
                                }
                            }
                            for (i, axis) in limits
                                .iter()
                                .enumerate()
                                .take(placement.start_axes.len().min(placement.end_axes.len()))
                            {
                                ui.horizontal(|ui| {
                                    ui.label(format!(
                                        "{} ({})",
                                        axis.name,
                                        if model.is_rotary(i) { "deg" } else { "mm" }
                                    ));
                                    ui.label("Start");
                                    ui.add(egui::DragValue::new(&mut placement.start_axes[i]));
                                    ui.label("End");
                                    ui.add(egui::DragValue::new(&mut placement.end_axes[i]));
                                });
                            }
                            optional(ui, "Entry (s)", &mut placement.entry_seconds, 1.0);
                            optional(ui, "Exit (s)", &mut placement.exit_seconds, 1.0);
                            if let Some(axis) = &model.positioner {
                                optional(ui, "Positioner index (deg)", &mut placement.index_deg, 0.0);
                                edit_parked_turns(ui, placement, model, axis.direction,
                                    pairs.get(setup).map_or(&[], Vec::as_slice), &format!("{prefix}:unwind:{setup}"), hits);
                            }
                            registration(ui, placement);
                            if model.positioner.is_some() {
                                self.show_travel_plan(ui, state, &job, setup, pairs.get(setup).map_or(&[], Vec::as_slice),
                                    &format!("{prefix}:travel:{setup}"), hits);
                            }
                        });
                    });
                    hits.insert(format!("{prefix}:setup:{setup}"), setup_panel.header_response.rect);
                });
            }
            let start = ui.add_enabled(!busy, ui_kit::Button::new("Check machine"));
            hits.insert(format!("{prefix}:start"), start.rect);
            if start.clicked() {
                match runtime.start(state, job.clone(), self.settings.clone()) {
                    Ok(_) => {
                        self.observation = None;
                        self.selected = None;
                        self.timeline.clear();
                        ui.ctx().request_repaint();
                    }
                    Err(error) => state.push_notice(error),
                }
            }
            if let Some(observed) = &self.observation {
                let label = if observed.status == "running" {
                    ui.ctx()
                        .request_repaint_after(std::time::Duration::from_millis(60));
                    let cancel = ui.add(ui_kit::Button::new("Cancel machine check"));
                    hits.insert(format!("{prefix}:cancel"), cancel.rect);
                    if cancel.clicked() {
                        let _ = runtime.cancel(observed.id);
                    }
                    format!(
                        "{} · {} / {}",
                        observed.phase.as_deref().unwrap_or("Checking"),
                        observed.current.unwrap_or(0),
                        observed.total.unwrap_or(0)
                    )
                } else {
                    observed
                        .reason
                        .clone()
                        .unwrap_or_else(|| observed.status.clone())
                };
                let response = ui.label(label);
                hits.insert(format!("{prefix}:status"), response.rect);
                if let Some(report) = &observed.report {
                    let unchanged = self.settings == report.settings;
                    if !unchanged {
                        ui.label("Run Check machine to save the edited placement.");
                    }
                    let save =
                        ui.add_enabled(unchanged, ui_kit::Button::new("Save machine report"));
                    hits.insert(format!("{prefix}:save"), save.rect);
                    if save.clicked() {
                        if let Err(error) = runtime.save(state, observed.id, &report.token) {
                            state.push_notice(error);
                        }
                    }
                    self.overlay = review(
                        ui, state, doc, report, &mut self.selected, &mut self.timeline, unchanged, &prefix, hits,
                    );
                }
            }
            if self
                .observation
                .as_ref()
                .is_none_or(|state| state.report.is_none())
            {
                if let Some(Ok(saved)) = &self.saved {
                    if let Some(report) = &saved.report {
                        if saved.current {
                            ui.label("Saved machine report");
                            self.overlay = review(
                                ui, state, doc, report, &mut self.selected, &mut self.timeline,
                                self.settings == report.settings, &prefix, hits,
                            );
                        } else {
                            ui.label(format!(
                                "Stale machine report · {}",
                                saved.reason.as_deref().unwrap_or("input changed")
                            ));
                        }
                    }
                }
            }
        });
        hits.insert(prefix, section.header_response.rect);
    }

    fn show_travel_plan(
        &mut self, ui: &mut egui::Ui, state: &EngineState, job: &JobRef, setup: &str,
        pairs: &[SeamPair<'_>], prefix: &str, hits: &mut HashMap<String, egui::Rect>,
    ) {
        if pairs.is_empty() {
            return;
        }
        let section = ui.collapsing("Rotary travel plan", |ui| {
            ui.label("Plan positioner travel and rates here. Run Check machine to review motion and clearance.");
            let flexible = self.flexible_seams.entry(setup.into()).or_default();
            flexible.retain(|seam| pairs.iter().any(|pair| pair.to == seam));
            for pair in pairs {
                let mut allowed = flexible.contains(pair.to);
                let checkbox = ui_kit::checkbox(ui, &mut allowed, &format!("Allow a turn change from {} to {}", pair.from, pair.to));
                hits.insert(format!("{prefix}:flexible:{}", pair.to), checkbox.rect);
                if checkbox.changed() {
                    if allowed {
                        flexible.insert(pair.to.into());
                    } else {
                        flexible.remove(pair.to);
                    }
                }
            }
            let make = ui.add(ui_kit::Button::new("Plan rotary travel"));
            hits.insert(format!("{prefix}:plan"), make.rect);
            if make.clicked() {
                let request = TravelPlanRequest {
                    job: job.clone(), setup: setup.into(), settings: self.settings.clone(), flexible: flexible.clone(),
                };
                let proposal = travel_proposal(state, &request);
                self.travel = Some((request, proposal));
            }
            let Some((request, result)) = self.travel.as_ref().filter(|(request, _)| request.setup == setup) else { return; };
            if request.settings != self.settings || request.flexible != *flexible {
                ui.label("Placement or allowed turns changed. Plan from the current settings.");
                return;
            }
            let proposal = match result {
                Ok(proposal) => proposal,
                Err(reason) => { ui.label(reason); return; }
            };
            for excluded in &proposal.plan.excluded {
                ui.label(format!("{} · {}", excluded.weld, excluded.reason));
            }
            egui::ScrollArea::vertical().max_height(160.).show(ui, |ui| {
                for pass in &proposal.plan.passes {
                    if let Some(turn) = &pass.parked_turn {
                        ui.label(format!("Park after {} · {:+.2}° to {:+.2}° · {:.2} s",
                            turn.from_weld, turn.start_deg, turn.end_deg, turn.seconds));
                    }
                    ui.label(format!("{} · {:+.2}° to {:+.2}°", pass.pass, pass.start_deg, pass.end_deg));
                }
            });
            if let Some(stop) = &proposal.plan.stop {
                ui.label(format!("{} · {}", stop.pass, stop.reason));
            }
            if let Some(token) = &proposal.token {
                let apply = ui.add(ui_kit::Button::new("Apply travel plan"));
                hits.insert(format!("{prefix}:apply"), apply.rect);
                if apply.clicked() {
                    match apply_travel_proposal(state, request.clone(), token) {
                        Ok(settings) => {
                            self.settings = settings;
                            self.travel = None;
                        }
                        Err(reason) => self.travel = Some((request.clone(), Err(reason))),
                    }
                }
            }
        });
        hits.insert(prefix.to_owned(), section.header_response.rect);
    }
}

fn edit_parked_turns(
    ui: &mut egui::Ui,
    placement: &mut Placement,
    machine: &WeldMachine,
    axis: Point3,
    pairs: &[SeamPair<'_>],
    prefix: &str,
    hits: &mut HashMap<String, egui::Rect>,
) {
    if pairs.is_empty() && placement.unwinds.is_empty() {
        return;
    }
    let panel = ui.collapsing("Parked rotary turns", |ui| {
        placement.unwinds.retain(|item| {
            if pairs.iter().any(|pair| pair.from == item.from_weld && pair.to == item.to_weld) {
                return true;
            }
            ui.label(format!("{} → {} is no longer an adjacent rotary seam pair", item.from_weld, item.to_weld));
            !ui.add(ui_kit::Button::new("Remove parked turn")).clicked()
        });
        for pair in pairs {
            let (from, to) = (pair.from, pair.to);
            let clock_change = pair.change_in_machine(&placement.base_from_setup, axis);
            let key = format!("{prefix}:{from}:{to}");
            ui.push_id(&key, |ui| {
                let index = placement.unwinds.iter().position(|item| item.from_weld == from && item.to_weld == to);
                let mut enabled = index.is_some();
                let label = if clock_change == 0. { format!("{from} → {to}") } else {
                    format!("{from} → {to} · reindex {clock_change:+.3}°")
                };
                let toggle = ui_kit::checkbox(ui, &mut enabled, &label);
                hits.insert(key.clone(), toggle.rect);
                let item = match (enabled, index) {
                    (true, Some(i)) => &mut placement.unwinds[i],
                    (true, None) => {
                        placement.unwinds.push(ParkedUnwind {
                            from_weld: from.into(), to_weld: to.into(),
                            turns: if clock_change == 0. { 1 } else { 0 },
                            park_axes: Vec::new(), seconds: 0.,
                        });
                        placement.unwinds.last_mut().expect("added an unwind")
                    }
                    (false, Some(i)) => { placement.unwinds.remove(i); return; }
                    (false, None) => return,
                };
                ui.horizontal(|ui| {
                    ui.label("Extra turn");
                    let extra = match item.turns { -1 => "−360°", 0 => "None", 1 => "+360°", _ => "Invalid" };
                    egui::ComboBox::from_id_salt("turn").selected_text(extra)
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut item.turns, -1, "−360°");
                            if clock_change != 0. {
                                ui.selectable_value(&mut item.turns, 0, "None");
                            }
                            ui.selectable_value(&mut item.turns, 1, "+360°");
                        });
                    ui.label("Duration (s)");
                    ui.add(egui::DragValue::new(&mut item.seconds).range(0.0..=f64::MAX).speed(0.1));
                });
                let travel = clock_change + f64::from(item.turns) * 360.;
                if travel == 0. {
                    ui.label("Choose a whole turn for matching crown clocks");
                } else {
                    ui.label(format!("Positioner travel {travel:+.3}°"));
                }
                let axes = machine.limits();
                if item.park_axes.len() != axes.len()
                    && ui.add(ui_kit::Button::new("Set park axes")).clicked()
                {
                    item.park_axes = axes.iter().map(|axis| 0.0_f64.clamp(axis.min, axis.max)).collect();
                }
                for (i, (value, axis)) in item.park_axes.iter_mut().zip(axes).enumerate() {
                    ui.horizontal(|ui| {
                        ui.label(format!("Park {} ({})", axis.name, if machine.is_rotary(i) { "deg" } else { "mm" }));
                        ui.add(egui::DragValue::new(value));
                    });
                }
            });
        }
    });
    hits.insert(prefix.to_owned(), panel.header_response.rect);
}

fn rotary_move_label(role: Role, from: Option<&str>) -> String {
    match role {
        Role::Entry => "Setup entry".into(),
        Role::Exit => "Setup exit".into(),
        Role::Transfer => from.map_or_else(|| "Layer link".into(), |weld| format!("Transfer from {weld}")),
        Role::Park => from.map_or_else(|| "Move to park".into(), |weld| format!("Move to park from {weld}")),
        Role::Reindex => from.map_or_else(|| "Crown reindex".into(), |weld| format!("Crown reindex after {weld}")),
        Role::Unwind => from.map_or_else(|| "Rotary unwind".into(), |weld| format!("Rotary unwind after {weld}")),
        Role::Unpark => "Leave park".into(),
        Role::Approach => "Approach".into(),
        Role::Deposit => "Deposition".into(),
        Role::Retract => "Retract".into(),
    }
}

fn optional(ui: &mut egui::Ui, label: &str, value: &mut Option<f64>, initial: f64) {
    ui.horizontal(|ui| {
        let mut specified = value.is_some();
        if ui.checkbox(&mut specified, label).changed() {
            *value = specified.then_some(initial);
        }
        if let Some(number) = value {
            ui.add(egui::DragValue::new(number).speed(0.1));
        }
    });
}

fn xyz(ui: &mut egui::Ui, label: &str, p: &mut Point3) -> bool {
    ui.horizontal(|ui| {
        ui.label(label);
        ui.add(egui::DragValue::new(&mut p.x).speed(0.1)).changed()
            | ui.add(egui::DragValue::new(&mut p.y).speed(0.1)).changed()
            | ui.add(egui::DragValue::new(&mut p.z).speed(0.1)).changed()
    })
    .inner
}

fn registration(ui: &mut egui::Ui, placement: &mut Placement) {
    ui.collapsing("Registration · setup in machine base", |ui| {
        xyz(
            ui,
            "Origin (mm)",
            &mut placement.base_from_setup.translation,
        );
        let mut x = placement.base_from_setup.apply_vector(Point3::X);
        let mut z = placement.base_from_setup.apply_vector(Point3::Z);
        if xyz(ui, "X direction", &mut x) | xyz(ui, "Z direction", &mut z) {
            if let Ok(frame) =
                RigidTransform::from_frame(placement.base_from_setup.translation, x, z)
            {
                placement.base_from_setup = frame.inverse();
            }
        }
    });
}

fn review(
    ui: &mut egui::Ui,
    state: &mut EngineState,
    doc: &CamDocument,
    report: &Report,
    selected: &mut Option<(usize, usize)>,
    timeline: &mut timeline::Pane,
    can_locate: bool,
    prefix: &str,
    hits: &mut HashMap<String, egui::Rect>,
) -> Option<Value> {
    let mut overlay = None;
    if !can_locate {
        timeline.clear();
    }
    for (i, phase) in report.phases.iter().enumerate() {
        let status = match phase.status {
            Status::Checked => "Checked",
            Status::Blocked => "Blocked",
            Status::Unverified => "Unverified",
        };
        let has_positioner = phase.positioner.is_some();
        let summary = if has_positioner {
            format!("{} · {status} · Positioner review", phase.setup)
        } else {
            format!("{} · {status} · {} intervals clear", phase.setup, phase.intervals_clear)
        };
        let response = ui.strong(summary);
        hits.insert(format!("{prefix}:phase:{i}"), response.rect);
        if let Some(positioner) = &phase.positioner {
            let [from, to] = positioner.range_deg;
            let [min, max] = positioner.limits_deg;
            let response = ui.label(format!(
                "{} · requested {from:+.2}° to {to:+.2}° · limits {min:+.2}° to {max:+.2}°",
                positioner.axis,
            ));
            hits.insert(format!("{prefix}:positioner:{i}"), response.rect);
            let passes = ui.collapsing("Positioner passes", |ui| {
                if let Some(rate) = positioner.max_rate_deg_sec {
                    ui.label(format!("Speed limit {rate:.2}°/s"));
                }
                if let Some(coverage) = &positioner.machine_link_coverage {
                    ui.label(format!(
                        "{} declared machine envelopes · {} non-adjacent arm pairs",
                        coverage.links.len(), coverage.self_pairs,
                    ));
                    for missing in &coverage.missing {
                        ui.label(missing);
                    }
                }
                for pass in &positioner.passes {
                    ui.label(format!(
                        "{} · {:+.2}° → {:+.2}° · {:+.2}°/s · {:.4} mm radial and {:.4}° angular error",
                        pass.key, pass.start_deg, pass.end_deg, pass.rate_deg_sec,
                        pass.radial_error_mm, pass.axis_angle_deg,
                    ));
                    match &pass.crown_reach {
                        Some(CrownReach::Reachable {
                            axes, position_error_mm, orientation_error_deg, branch,
                            condition_number, condition_limit,
                        }) => {
                            ui.label(format!(
                                "Crown reachable · {position_error_mm:.4} mm and {orientation_error_deg:.4}° TCP error"
                            ));
                            let joints = phase
                                .axis_limits
                                .iter()
                                .zip(axes)
                                .map(|(axis, value)| {
                                    let unit = if phase.rotary_axes.contains(&axis.name) {
                                        "°"
                                    } else {
                                        " mm"
                                    };
                                    format!("{} {value:.2}{unit}", axis.name)
                                })
                                .collect::<Vec<_>>()
                                .join(" · ");
                            ui.label(joints);
                            if let (Some(number), Some(limit)) = (condition_number, condition_limit) {
                                ui.label(format!("Arm condition number {number:.3e} · limit {limit:.3e}"));
                            }
                            match branch {
                                CrownBranch::BranchFlip => {
                                    ui.label("Arm branch flips from the preceding crown");
                                }
                                CrownBranch::AlternatePosture => {
                                    ui.label("Alternate seeded posture selected");
                                }
                                CrownBranch::RestartedAfterRefusal => {
                                    ui.label("Search restarted from setup axes after a refused crown");
                                }
                                CrownBranch::SetupSeed | CrownBranch::Continued => {}
                            }
                        }
                        Some(CrownReach::Unreachable) => { ui.label("Crown unreachable"); }
                        Some(CrownReach::Unverified) => { ui.label("Crown reach unverified"); }
                        None => {}
                    }
                    if let Some(crown) = &pass.crown_clearance {
                        let status = match crown.status {
                            Status::Checked => "Clear against checked stock",
                            Status::Blocked => "Crown overlap",
                            Status::Unverified => "Crown clearance unverified",
                        };
                        ui.label(format!("{status} · {} of {} intervals clear", crown.intervals_clear, crown.intervals_tested));
                    }
                    if let Some(fixtures) = &pass.fixture_clearance {
                        let status = match fixtures.status {
                            Status::Checked => "Declared fixtures clear",
                            Status::Blocked => "Fixture clearance breached",
                            Status::Unverified => "Fixture clearance unverified",
                        };
                        ui.label(format!(
                            "{status} · {} pairs · {} of {} exact checks · {:.2} mm tessellation margin",
                            fixtures.pairs, fixtures.exact_checks, fixtures.exact_check_budget,
                            fixtures.tessellation_deviation_mm,
                        ));
                    }
                    if let Some(links) = &pass.machine_link_clearance {
                        ui.label(link_summary(links));
                    }
                    for leg in &pass.process_off {
                        let role = rotary_move_label(leg.role, leg.from_weld.as_deref());
                        let status = match leg.status {
                            Status::Checked => "Checked",
                            Status::Blocked => "Blocked",
                            Status::Unverified => "Unverified",
                        };
                        let duration = leg.seconds.map_or_else(
                            || "timing unavailable".to_owned(),
                            |seconds| format!("{seconds:.2} s"),
                        );
                        let index = leg.end_deg.map_or_else(|| format!("held {:+.2}°", leg.index_deg),
                            |end| format!("{:+.2}° to {end:+.2}°", leg.index_deg));
                        ui.label(format!("{role} · {status} · {index} · {duration} · {} of {} intervals clear",
                            leg.intervals_clear, leg.intervals_tested));
                        if let Some(links) = &leg.machine_link_clearance {
                            ui.label(link_summary(links));
                        }
                    }
                }
            });
            hits.insert(format!("{prefix}:positioner-passes:{i}"), passes.header_response.rect);
        }
        if let Some(preview) = timeline.show(ui, doc, report, i, can_locate, prefix, hits) {
            if let Some(bounds) = preview.locate {
                *selected = None;
                state.camera.zoom_to_fit(&bounds, 1.25);
                state.dirty = true;
            }
            if selected.is_none() {
                overlay = Some(preview.overlay);
            }
        }
        if has_positioner {
            ui.label(&phase.declaration);
        } else {
            ui.label(format!(
                "{} declared link solids · {} stock and fixture bodies · {} mm clearance",
                phase.available_links.len(),
                phase.available_obstacles.len(),
                phase.clearance_mm
            ));
            if let Some(clearance) = &phase.fixed_clearance {
                ui.collapsing("Solid clearance coverage", |ui| {
                    ui.label(format!(
                        "{} interval pairs considered · {} of {} exact checks · {} arm self pairs",
                        clearance.pairs_tested,
                        clearance.exact_checks,
                        clearance.exact_check_budget,
                        clearance.coverage.self_pairs,
                    ));
                    ui.label(format!("Machine envelopes · {}", clearance.coverage.links.join(", ")));
                    if !phase.available_obstacles.is_empty() {
                        ui.label(format!("Stock and fixtures · {}", phase.available_obstacles.join(", ")));
                    }
                });
            }
        }
        if !phase.deposited_beads.is_empty() {
            ui.collapsing("Earlier weld deposits", |ui| {
                ui.label("The wire and arc intentionally meet the joint. Clearance uses the declared solids, with no separate wire or arc geometry.");
                ui.label(format!("Required clearance · {} mm", phase.clearance_mm));
                for bead in &phase.deposited_beads {
                    let label = bead.name.as_deref().unwrap_or(&bead.pass);
                    if let Some(size) = bead.model_envelope_mm {
                        ui.label(format!("{label} · {}", bead_envelope(size)));
                    } else if let Some(reason) = &bead.reason {
                        ui.label(format!("{label} · {reason}"));
                    }
                }
            });
        }
        ui.collapsing("Declared motion limits", |ui| {
            ui.label(format!(
                "{} mm position tolerance · {}° orientation tolerance",
                phase.limits.pose.position_mm, phase.limits.pose.orientation_deg
            ));
            for axis in &phase.axis_limits {
                let unit = if phase.rotary_axes.contains(&axis.name) {
                    "deg"
                } else {
                    "mm"
                };
                ui.label(format!(
                    "{} · {} to {} {unit} · {} {unit}/s",
                    axis.name, axis.min, axis.max, axis.speed
                ));
            }
        });
        for (j, finding) in phase.findings.iter().enumerate() {
            let response = ui.selectable_label(*selected == Some((i, j)), finding_label(finding));
            hits.insert(format!("{prefix}:finding:{i}:{j}"), response.rect);
            if response.clicked() {
                timeline.clear();
                overlay = None;
                *selected = if *selected == Some((i, j)) {
                    None
                } else {
                    Some((i, j))
                };
            }
            if *selected == Some((i, j)) {
                overlay = witness(report, &phase.setup, finding);
                if let Some(size) = bead_envelope_for_finding(phase, finding) {
                    ui.label(bead_envelope(size));
                }
            }
        }
    }
    overlay
}

fn bead_envelope(size: Point3) -> String {
    format!("Estimated model envelope {:.3} × {:.3} × {:.3} mm", size.x, size.y, size.z)
}

fn bead_envelope_for_finding(phase: &PhaseReport, finding: &Finding) -> Option<Point3> {
    let name = match &finding.detail {
        FindingKind::ClearanceBreach { obstacle, obstacle_kind: MachineLinkObstacle::DepositedBead, .. }
        | FindingKind::ClearanceUnverified { obstacle, obstacle_kind: MachineLinkObstacle::DepositedBead, .. }
        | FindingKind::MachineLinkClearanceBreach { obstacle, obstacle_kind: MachineLinkObstacle::DepositedBead, .. }
        | FindingKind::MachineLinkClearanceUnverified { obstacle, obstacle_kind: MachineLinkObstacle::DepositedBead, .. }
        | FindingKind::FixtureClearanceBreach { obstacle, .. }
        | FindingKind::FixtureClearanceUnverified { obstacle, .. } => obstacle,
        _ => return None,
    };
    phase.deposited_beads.iter().filter(|bead| bead.name.as_ref() == Some(name))
        .find_map(|bead| bead.model_envelope_mm)
}

fn link_summary(clearance: &MachineLinkClearance) -> String {
    let status = match clearance.status {
        Status::Checked => "Machine links clear",
        Status::Blocked => "Machine-link clearance breached",
        Status::Unverified => "Machine-link clearance unverified",
    };
    format!("{status} · {} exact checks", clearance.exact_checks)
}

fn obstacle_role(kind: MachineLinkObstacle) -> &'static str {
    match kind {
        MachineLinkObstacle::FixedFixture => "fixed fixture",
        MachineLinkObstacle::CarriedFixture => "carried fixture",
        MachineLinkObstacle::Stock => "stock",
        MachineLinkObstacle::DepositedBead => "deposited bead",
        MachineLinkObstacle::MachineLink => "non-adjacent arm link",
    }
}

fn measured_clearance(gap_mm: f64, overlap_mm3: f64) -> String {
    if overlap_mm3 > 0. {
        format!("{overlap_mm3:.4} mm³ overlap")
    } else {
        format!("{gap_mm:.4} mm gap")
    }
}

fn finding_label(finding: &Finding) -> String {
    let source = finding
        .source
        .as_ref()
        .map_or_else(String::new, |m| format!("{} · {:?} · ", m.weld, m.role));
    format!("{source}{}", finding_reason(finding))
}

fn finding_reason(finding: &Finding) -> String {
    match &finding.detail {
        FindingKind::Kinematics { error } => error.to_string(),
        FindingKind::AxisSpeed {
            axis,
            required,
            maximum,
        } => format!("{axis} requires {required:.2} per second · limit {maximum:.2}"),
        FindingKind::ClearanceBreach { link, obstacle, obstacle_kind, gap_mm, overlap_mm3, .. } => {
            format!("{link} and {obstacle} ({}) · {}",
                obstacle_role(*obstacle_kind), measured_clearance(*gap_mm, *overlap_mm3))
        }
        FindingKind::ClearanceUnverified { link, obstacle, obstacle_kind, reason } => {
            format!("{link} and {obstacle} ({}) · {reason}", obstacle_role(*obstacle_kind))
        }
        FindingKind::MissingGeometry { name } => format!("Missing geometry · {name}"),
        FindingKind::DepositedBeadUnverified { pass, name, reason } => {
            format!("Deposited bead {} · {reason}", name.as_deref().unwrap_or(pass))
        }
        FindingKind::MissingTiming => "Motion timing required for axis speed checks".into(),
        FindingKind::EarlierMotionUnresolved => {
            "Earlier motion prevented checking this weld".into()
        }
        FindingKind::UnresolvedMotion => {
            "Continuous motion could not meet the declared tolerance".into()
        }
        FindingKind::BudgetExceeded => "Checking reached its interval limit".into(),
        FindingKind::PositionerTravel { axis, pass, start_deg, end_deg, min_deg, max_deg } => format!(
            "{pass} · {axis} travel {start_deg:+.2}° to {end_deg:+.2}° exceeds {min_deg:+.2}° to {max_deg:+.2}°"
        ),
        FindingKind::PositionerRate { axis, pass, required_deg_sec, maximum_deg_sec } => format!(
            "{pass} · {axis} requires {required_deg_sec:.2}°/s · limit {maximum_deg_sec:.2}°/s"
        ),
        FindingKind::PositionerSpeedMissing { axis } => format!("Declare {axis} speed in degrees per second"),
        FindingKind::CoordinatedRotationUnverified => "Setup entry and exit require the held-index geometry review".into(),
        FindingKind::CrownUnreachable { pass, error } => format!("{pass} · crown unreachable · {error}"),
        FindingKind::CrownReachUnverified { pass, error } => format!("{pass} · crown reach unverified · {error}"),
        FindingKind::CrownBranchFlip { pass } => format!("{pass} · arm branch flips from the preceding crown"),
        FindingKind::PositionerMotionUnverified { pass, angle_deg, reason } => format!(
            "{pass} · held {angle_deg:+.2}° · {:.1}% · {reason}", finding.fraction * 100.
        ),
        FindingKind::PositionerMotionKinematics { pass, angle_deg, error } => format!(
            "{pass} · held {angle_deg:+.2}° · {:.1}% · {error}", finding.fraction * 100.
        ),
        FindingKind::PositionerMotionRate { pass, angle_deg, axis, required, maximum } => format!(
            "{pass} · held {angle_deg:+.2}° · {:.1}% · {axis} requires {required:.2}/s · limit {maximum:.2}/s",
            finding.fraction * 100.
        ),
        FindingKind::RotatingStockCollision { pass, torch, stock, angle_deg, .. } => format!(
            "{pass} · {torch} overlaps {stock} at {angle_deg:+.2}°"
        ),
        FindingKind::RotatingStockClearanceUnverified { pass, torch, stock } => format!(
            "{pass} · clearance between {torch} and {stock} is unverified"
        ),
        FindingKind::FixtureClearanceBreach { pass, moving_or_tool, first_carried, obstacle, obstacle_carried, angle_deg, overlap_mm3, gap_mm, .. } => {
            let first = if *first_carried { "carried" } else { "torch" };
            let second = if *obstacle_carried { "carried" } else { "fixed" };
            let measured = measured_clearance(*gap_mm, *overlap_mm3);
            format!("{pass} · {moving_or_tool} ({first}) and {obstacle} ({second}) at {angle_deg:+.2}° · {measured}")
        }
        FindingKind::FixtureClearanceUnverified { pass, moving_or_tool, obstacle, angle_deg, reason } => format!(
            "{pass} · {moving_or_tool} and {obstacle} at {angle_deg:+.2}° · {reason}"
        ),
        FindingKind::MachineLinkClearanceBreach {
            pass, link, obstacle, obstacle_kind, angle_deg, gap_mm, overlap_mm3, ..
        } => format!(
            "{pass} · {link} and {obstacle} ({}) at {angle_deg:+.2}° · {}",
            obstacle_role(*obstacle_kind), measured_clearance(*gap_mm, *overlap_mm3),
        ),
        FindingKind::MachineLinkClearanceUnverified {
            pass, link, obstacle, obstacle_kind, angle_deg, reason,
        } => format!(
            "{pass} · {link} and {obstacle} ({}) at {angle_deg:+.2}° · {reason}",
            obstacle_role(*obstacle_kind),
        ),
        FindingKind::InvalidInput { reason } => reason.clone(),
    }
}

fn display_registration(binding: &SetupBinding, finding: Option<&Finding>) -> RigidTransform {
    if finding.is_some_and(|finding| matches!(
        finding.detail,
        FindingKind::ClearanceBreach { obstacle_kind: MachineLinkObstacle::FixedFixture, .. }
            | FindingKind::ClearanceUnverified { obstacle_kind: MachineLinkObstacle::FixedFixture, .. }
    )) {
        binding.model_in_base
    } else {
        binding.indexed_model_in_base.unwrap_or(binding.model_in_base)
    }
}

fn witness(report: &Report, setup: &str, finding: &Finding) -> Option<Value> {
    let binding = report.binding.setups.iter().find(|b| b.setup == setup)?;
    let positioner_witness = match &finding.detail {
        FindingKind::RotatingStockCollision { point_at_zero_in_base, .. } => Some(*point_at_zero_in_base),
        FindingKind::FixtureClearanceBreach { point_at_obstacle_zero_in_base, .. } => *point_at_obstacle_zero_in_base,
        FindingKind::MachineLinkClearanceBreach { point_at_display_index_in_base, .. } => *point_at_display_index_in_base,
        _ => None,
    };
    let (tip, contact) = if let Some(point) = positioner_witness {
        (None, Some(binding.model_in_base.inverse().apply_point(point)))
    } else if matches!(finding.detail, FindingKind::CrownUnreachable { .. }
        | FindingKind::CrownReachUnverified { .. } | FindingKind::CrownBranchFlip { .. }
        | FindingKind::PositionerMotionUnverified { .. }
        | FindingKind::PositionerMotionKinematics { .. }
        | FindingKind::PositionerMotionRate { .. })
    {
        (finding.tip_in_base.map(|tip| binding.model_in_base.inverse().apply_point(tip)), None)
    } else {
        binding.indexed_model_in_base?;
        let in_model = display_registration(binding, Some(finding)).inverse();
        let tip = finding.tip_in_base.map(|point| in_model.apply_point(point));
        let contact = match &finding.detail {
            FindingKind::ClearanceBreach { point_in_base, .. } => {
                point_in_base.map(|point| in_model.apply_point(point))
            }
            _ => None,
        };
        (tip, contact)
    };
    let mut positions = Vec::new();
    let mut colors = Vec::new();
    let mut line = |a: Point3, b: Point3, color: [f64; 3]| {
        for p in [a, b] {
            positions.extend([p.x, p.y, p.z]);
            colors.extend(color);
        }
    };
    for (point, color) in [(tip, [0.2, 0.6, 1.0]), (contact, [1.0, 0.45, 0.1])] {
        if let Some(p) = point {
            for axis in [Point3::X, Point3::Y, Point3::Z] {
                line(p.sub(axis), p.add(axis), color);
            }
        }
    }
    if let (Some(a), Some(b)) = (tip, contact) {
        line(a, b, [1.0, 0.45, 0.1]);
    }
    (!positions.is_empty()).then(|| json!({"name":"cam-weld","renderOrder":6,"lines":{"positions":positions,"colors":colors}}))
}
