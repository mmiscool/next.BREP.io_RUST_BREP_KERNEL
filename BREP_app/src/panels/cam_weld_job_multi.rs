//! A saved fabrication sequence across CAM setup frames.
use super::{
    Binding, GroovePass, InputStamp, JobSettings, JobStatus, JointInput, Motion, RigidTransform, Row, RowStatus,
    cam_document, clear_stale_motion, edit_cam_document, fingerprint, job_inputs, job_notice,
    input_stamp, review_row, reviewed_transfer, rotary, transfer_fingerprint, transfer_screen, weld, weld_label,
};
use super::position::upward;
use crate::document::cam::{CamDocument, GrooveOpening};
use crate::ui_kit;
use brep_render::engine_state::EngineState;
use eframe::egui;
use serde::{Deserialize, Serialize};
use serde_json::json;
use std::collections::{BTreeMap, BTreeSet};

const VERSION: u32 = 1;
const DOUBLE_GROOVE_VERSION: u32 = 2;
const FRAME_NOTICE: &str = "Approach and weld travel are screened against setup +Z. Upward angles over 10 degrees are advisory.";

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(default, deny_unknown_fields, rename_all = "camelCase")]
pub struct MultiJobSettings {
    pub name: String,
    /// Map each review row key to its CAM setup ID. A double groove uses its two resident bead names.
    pub assignments: BTreeMap<String, String>,
    pub weld_settings: JobSettings,
}

impl Default for MultiJobSettings {
    fn default() -> Self {
        Self {
            name: "Assembly weld sequence".into(),
            assignments: BTreeMap::new(),
            weld_settings: JobSettings::default(),
        }
    }
}

#[derive(Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct SetupBinding {
    setup: String,
    joint: Binding,
}

#[derive(Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct SavedMultiJob {
    version: u32,
    settings: MultiJobSettings,
    frames: BTreeMap<String, RigidTransform>,
    bindings: Vec<SetupBinding>,
    transfer_fingerprint: String,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
pub struct JobChoice {
    pub id: String,
    pub name: String,
}

pub fn multi_jobs(doc: &CamDocument) -> Vec<JobChoice> {
    doc.multi_setup_weld_jobs.iter().map(|(id, record)| JobChoice {
        id: id.clone(),
        name: record["settings"]["name"].as_str().unwrap_or(id).to_owned(),
    }).collect()
}

fn load(doc: &CamDocument, id: Option<&str>) -> Result<Option<SavedMultiJob>, String> {
    let Some(id) = id else { return Ok(None); };
    let entry = doc.multi_setup_weld_jobs.get(id).ok_or_else(|| format!("No multi-setup weld job {id}"))?;
    if ![u64::from(VERSION), u64::from(DOUBLE_GROOVE_VERSION)].contains(&entry["version"].as_u64().unwrap_or_default()) {
        return Err(format!("{id} has an unsupported multi-setup weld job version"));
    }
    serde_json::from_value(entry.clone()).map(Some)
        .map_err(|err| format!("{id} has an invalid multi-setup weld job: {err}"))
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
enum ApproachStatus {
    Reviewed,
    Advisory,
    Unverified,
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
struct AccessReview {
    weld: String,
    status: ApproachStatus,
    approach_deg: Option<f64>,
    travel_deg: Option<f64>,
    findings: Vec<String>,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
struct Refixture {
    after_weld: String,
    before_weld: String,
    from_setup: String,
    to_setup: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    process_on: Option<bool>,
    welds: Vec<AccessReview>,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
struct AssignedRow {
    setup: Option<String>,
    expected_setup: Option<String>,
    joint: Row,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct MultiReviewPacket {
    version: u32,
    pub job: Option<String>,
    notice: &'static str,
    refixture_rule: &'static str,
    length_unit: &'static str,
    status: JobStatus,
    settings: MultiJobSettings,
    rows: Vec<AssignedRow>,
    checkpoints: Vec<Refixture>,
    issues: Vec<String>,
    unchecked_parts: BTreeMap<String, Vec<String>>,
    preview_fingerprint: Option<String>,
}

struct Resolved {
    packet: MultiReviewPacket,
    save: Option<SavedMultiJob>,
    motions: Vec<Option<Motion>>,
}

fn screen_approach(weld: &str, motion: Option<&Motion>, reason: Option<&str>) -> AccessReview {
    let Some(motion) = motion else {
        return AccessReview {
            weld: weld.into(), status: ApproachStatus::Unverified, approach_deg: None, travel_deg: None,
            findings: vec![reason.unwrap_or("No solved approach").into()],
        };
    };
    let approach = motion.directions.approach_deg;
    let travel = motion.directions.travel_deg;
    let mut findings = Vec::new();
    if let Some(deg) = approach.filter(|deg| upward(*deg)) {
        findings.push(format!("Upward torch approach ({deg:.1}° above setup XY)"));
    } else if let Some(deg) = motion.directions.torch_deg.filter(|deg| upward(*deg)) {
        findings.push(format!("Upward torch posture during the weld ({deg:.1}° above setup XY)"));
    }
    if let Some(deg) = travel.filter(|deg| upward(*deg)) {
        findings.push(format!("Uphill weld travel ({deg:.1}° above setup XY)"));
    }
    AccessReview {
        weld: weld.into(), approach_deg: approach, travel_deg: travel,
        status: if findings.is_empty() { ApproachStatus::Reviewed } else { ApproachStatus::Advisory },
        findings,
    }
}

fn checkpoints(rows: &[AssignedRow], access: &[AccessReview], rotated_pipes: &BTreeSet<String>) -> Vec<Refixture> {
    rows.windows(2).enumerate().filter_map(|(index, pair)| {
        let [previous, next] = pair else { return None; };
        let (from, to) = (previous.setup.as_ref()?, next.setup.as_ref()?);
        if from == to { return None; }
        let first = index + 1;
        let welds = rows[first..].iter().zip(&access[first..])
            .take_while(|(row, _)| row.setup.as_ref() == Some(to))
            .map(|(_, access)| access.clone()).collect();
        let process_off = super::process_off_refixture(
            previous.joint.groove_pass.as_ref(), next.joint.groove_pass.as_ref(),
            [previous, next].into_iter().any(|row| row.joint.workpiece.is_some() || row.joint.pipe_layers.is_some()
                || rotated_pipes.contains(&row.joint.weld)),
        );
        Some(Refixture {
            after_weld: previous.joint.weld.clone(), before_weld: next.joint.weld.clone(),
            from_setup: from.clone(), to_setup: to.clone(),
            process_on: process_off.then_some(false),
            welds,
        })
    }).collect()
}

fn opening_rows(state: &EngineState, joints: Vec<JointInput>, issues: &mut Vec<String>) -> Vec<JointInput> {
    let mut occupied: BTreeSet<_> = joints.iter().map(|joint| joint.weld.clone()).collect();
    let mut rows = Vec::new();
    for mut joint in joints {
        let Some(pair) = state.double_groove_fill(&joint.weld) else {
            rows.push(joint);
            continue;
        };
        if pair.opening.id != joint.weld || !occupied.insert(pair.opposite.id.clone()) {
            issues.push(format!("{}: cannot assign opening rows with a repeated bead name", joint.weld));
            rows.push(joint);
            continue;
        }
        let mut opposite = joint.clone();
        joint.groove_pass = Some(GroovePass { feature: joint.weld.clone(), side: GrooveOpening::OpeningFace });
        opposite.groove_pass = Some(GroovePass { feature: joint.weld.clone(), side: GrooveOpening::OppositeFace });
        opposite.weld.clone_from(&pair.opposite.id);
        rows.extend([joint, opposite]);
    }
    rows
}

fn openings_share_setup(state: &EngineState, settings: &MultiJobSettings, joint: &JointInput) -> bool {
    joint.groove_pass.as_ref().and_then(|pass| state.double_groove_fill(&pass.feature))
        .and_then(|pair| settings.assignments.get(&pair.opening.id).zip(settings.assignments.get(&pair.opposite.id)))
        .is_some_and(|(opening, opposite)| opening == opposite)
}

fn resolve(
    state: &EngineState, doc: &CamDocument, id: Option<&str>, draft: Option<MultiJobSettings>,
) -> Result<Resolved, String> {
    if state.run_pending() || state.expression_preview().is_some() {
        return Err("Finish rebuilding and close any expression preview before reviewing the assembly job".into());
    }
    state.body_readable()?;
    let saved = load(doc, id)?;
    let pinned = if draft.is_none() { saved.as_ref() } else { None };
    let mut settings = draft.or_else(|| saved.as_ref().map(|job| job.settings.clone())).unwrap_or_default();
    settings.name = settings.name.trim().to_owned();
    super::estimate::validate_transfer_rate(settings.weld_settings.transfer_rate_mm_min)?;
    let clearance = settings.weld_settings.tip_clearance_mm;
    if !clearance.is_finite() || clearance < 0.0 {
        return Err("Tip clearance must be finite and nonnegative".into());
    }
    let (inputs, joints) = job_inputs(state, &settings.weld_settings)?;
    let mut issues = inputs.issues.clone();
    let mut joints = opening_rows(state, joints, &mut issues);
    let seam_order = rotary::apply_seam_order(&mut joints, &settings.weld_settings,
        |weld| settings.assignments.get(weld).map(String::as_str));
    let valid_order = seam_order.is_ok();
    issues.extend(seam_order.err());
    let version = if joints.iter().any(|joint| joint.groove_pass.is_some())
        || pinned.is_some_and(|job| job.version == DOUBLE_GROOVE_VERSION)
    {
        DOUBLE_GROOVE_VERSION
    } else {
        VERSION
    };
    if settings.name.is_empty() {
        issues.push("Name the multi-setup weld job".into());
    }
    if joints.is_empty() {
        issues.push("No welds in the fabrication order".into());
    }
    for weld in settings.assignments.keys().chain(settings.weld_settings.weld_inputs()).collect::<BTreeSet<_>>()
    {
        if !joints.iter().any(|joint| &joint.weld == weld) {
            issues.push(format!("{weld} has job settings and is missing from the fabrication order"));
        }
    }
    let incomplete = !issues.is_empty();
    let expected: BTreeMap<_, _> = saved.iter().flat_map(|job| &job.bindings)
        .map(|binding| (binding.joint.weld.as_str(), binding)).collect();
    let order_changed = pinned.is_some_and(|job| {
        !valid_order || !joints.iter().map(|joint| &joint.weld).eq(job.bindings.iter().map(|binding| &binding.joint.weld))
    });
    if order_changed {
        issues.push(if version == DOUBLE_GROOVE_VERSION {
            "Fabrication order or available groove openings changed. Review the current rows before saving again."
        } else {
            "Weld order changed. Review the current order before saving again."
        }.into());
    }
    let mut frames = BTreeMap::new();
    let mut rows = Vec::new();
    let mut motions = Vec::new();
    let mut bindings = Vec::new();
    let mut access = Vec::new();
    for joint in joints {
        let prior = expected.get(joint.weld.as_str()).copied();
        let setup = settings.assignments.get(&joint.weld).cloned();
        let frame = setup.as_deref().map(|setup| {
            frames.entry(setup.to_owned()).or_insert_with(|| {
                weld::resolved_frame(state, doc, setup).map_err(|reason| format!("{setup}: {reason}"))
            })
        });
        let setup_frame = match (setup.as_deref(), frame.as_deref()) {
            _ if openings_share_setup(state, &settings, &joint) => Err(format!(
                "{} requires a distinct setup from the other groove opening",
                joint.groove_pass.as_ref().expect("a verified groove pass").label(),
            )),
            (Some(id), Some(frame)) => frame.as_ref().map(|frame| (id, frame)).map_err(Clone::clone),
            _ => Err(joint.groove_pass.as_ref().map_or_else(
                || "Assign the weld to a CAM setup".into(),
                |pass| format!("Assign the {} to a CAM setup", pass.label()),
            )),
        };
        let (mut row, plotted) = review_row(
            state, &inputs, joint, setup_frame.clone(), &settings.weld_settings,
            prior.map(|b| &b.joint), prior.filter(|_| pinned.is_some()).map(|b| &b.joint),
        );
        let mut motion = match plotted {
            Ok((binding, motion)) => {
                let (id, _) = setup_frame.as_ref().expect("a solved weld has a setup frame");
                let binding = SetupBinding { setup: (*id).to_owned(), joint: binding };
                if pinned.is_some() && prior != Some(&binding) {
                    row.reason = Some(if prior.and_then(|b| b.joint.qualification.as_ref()) != binding.joint.qualification.as_ref() {
                        "Qualification evidence or checked joint facts changed"
                    } else {
                        "Solved geometry, procedure record or motion settings changed"
                    }.into());
                }
                bindings.push(binding);
                Some(motion)
            }
            Err(reason) => {
                row.reason = Some(reason);
                row.status = RowStatus::Refused;
                None
            }
        };
        access.push(screen_approach(&row.weld, motion.as_ref(), row.reason.as_deref()));
        let expected_setup = prior.map(|b| b.setup.clone());
        if let Some(job) = pinned {
            if expected_setup != setup {
                let expected = expected_setup.as_deref().unwrap_or("unassigned");
                let observed = setup.as_deref().unwrap_or("unassigned");
                row.reason = Some(format!("Setup assignment changed. Expected {expected}, observed {observed}"));
            } else if let Ok((id, frame)) = setup_frame {
                if job.frames.get(id) != Some(frame) {
                    row.reason = Some(format!("Resolved frame for {id} changed. Review the setup again."));
                }
            }
            if row.expected_procedure != row.procedure {
                let expected = row.expected_procedure.as_deref().unwrap_or("unassigned");
                let observed = row.procedure.as_deref().unwrap_or("unassigned");
                let why = format!("Procedure assignment changed. Expected {expected}, observed {observed}");
                row.reason = Some(row.reason.map_or(why.clone(), |reason| format!("{reason}. {why}")));
            }
            if order_changed || row.reason.is_some() {
                row.reason.get_or_insert_with(|| "Review the changed fabrication order".into());
                clear_stale_motion(&mut row);
                motion = None;
            }
        }
        rows.push(AssignedRow { setup, expected_setup, joint: row });
        motions.push(motion.filter(|_| valid_order));
    }
    let mut groups = BTreeMap::<String, Vec<usize>>::new();
    for (index, row) in rows.iter().enumerate() {
        if let Some(setup) = &row.setup {
            groups.entry(setup.clone()).or_default().push(index);
        }
    }
    let mut shared_setups = BTreeMap::new();
    for (setup, indices) in groups {
        let Some(setup_record) = doc.setup(&setup) else { continue };
        let members = indices.iter().map(|&i| (i, &rows[i].joint)).collect::<Vec<_>>();
        match rotary::shared_setup(state, setup_record, &members, &settings.weld_settings) {
            Ok(Some(shared)) => { shared_setups.insert(setup, shared); }
            Ok(None) => {}
            Err(reason) => {
                for i in indices {
                    let row = &mut rows[i].joint;
                    if settings.weld_settings.rotated_pipes.contains(&row.weld) {
                        rotary::refuse(row, &mut motions[i], &reason, pinned.is_some());
                        access[i] = screen_approach(&row.weld, motions[i].as_ref(), row.reason.as_deref());
                    }
                }
            }
        }
    }
    let checkpoints = checkpoints(&rows, &access, &settings.weld_settings.rotated_pipes);
    let mut meshes = BTreeMap::new();
    let mut unchecked_parts = BTreeMap::<String, BTreeSet<String>>::new();
    let mut empty = BTreeSet::new();
    for (index, pair) in motions.windows(2).enumerate() {
        let [Some(from), Some(to)] = pair else { continue; };
        let [previous, next] = &mut rows[index..index + 2] else { continue; };
        let Some(id) = next.setup.as_ref().filter(|id| previous.setup.as_ref() == Some(id)) else { continue; };
        let Some(setup) = doc.setup(id) else { continue; };
        let Some(Ok(frame)) = frames.get(id) else { continue; };
        let indexed = shared_setups.get(id).zip(rotary::rotation(&previous.joint));
        if indexed.is_some() {
            next.joint.parked_reindex = rotary::ReindexRequirement::between(&previous.joint, &next.joint);
            if next.joint.parked_reindex.is_some() {
                continue;
            }
        }
        let to_model = frame.inverse();
        let screen = transfer_screen(meshes.entry(id.clone()).or_default(), state, setup, &inputs.bead_names, indexed, &to_model);
        if screen.mesh.as_ref().is_none_or(|mesh| mesh.triangles.is_empty()) && screen.unchecked.is_empty() {
            empty.insert(id.clone());
        }
        if !screen.unchecked.is_empty() {
            unchecked_parts.entry(id.clone()).or_default().extend(screen.unchecked.iter().cloned());
        }
        next.joint.incoming = Some(reviewed_transfer(
            (&previous.joint, from), (&next.joint, to), &to_model, screen.mesh.as_ref(), clearance,
        ));
    }
    issues.extend(empty.into_iter().map(|id| format!("{id}: no model solids available for transfer screening")));
    let unchecked_parts: BTreeMap<_, Vec<_>> = unchecked_parts.into_iter()
        .map(|(id, parts)| (id, parts.into_iter().collect())).collect();
    let transfer_fingerprint = transfer_fingerprint(&unchecked_parts, rows.iter().map(|row| &row.joint));
    let mut stale = pinned.is_some() && (incomplete || order_changed
        || rows.iter().any(|row| row.joint.status == RowStatus::Stale));
    if let Some(job) = pinned.filter(|_| !stale) {
        if job.transfer_fingerprint != transfer_fingerprint {
            stale = true;
            issues.push("Between-joint transfer warnings changed. Review the current results before saving again.".into());
        }
    }
    let ready = !stale && !incomplete && rows.iter().all(|row| row.joint.status == RowStatus::Ready);
    let save = ready.then(|| SavedMultiJob {
        version, settings: settings.clone(), transfer_fingerprint, bindings,
        frames: frames.into_iter().filter_map(|(id, frame)| frame.ok().map(|frame| (id, frame))).collect(),
    });
    let preview_fingerprint = save.as_ref().map(|job| fingerprint(json!([id, saved, job])));
    let packet = MultiReviewPacket {
        version, job: id.map(str::to_owned), notice: job_notice(!settings.weld_settings.rotated_pipes.is_empty()),
        refixture_rule: FRAME_NOTICE, length_unit: "mm",
        status: if stale { JobStatus::Stale } else if !ready { JobStatus::Blocked }
            else if pinned.is_some() { JobStatus::Current } else { JobStatus::Draft },
        settings, rows, checkpoints, issues, unchecked_parts, preview_fingerprint,
    };
    Ok(Resolved { packet, save, motions })
}

pub(super) fn machine_rows(
    state: &EngineState, doc: &CamDocument, id: &str,
) -> Result<(Option<f64>, Vec<super::machine::JobMotion>), String> {
    let reviewed = resolve(state, doc, Some(id), None)?;
    let packet = reviewed.packet;
    if packet.status != JobStatus::Current {
        return Err(format!("{id}: save a current complete weld job before checking its machine"));
    }
    let rate = packet.settings.weld_settings.transfer_rate_mm_min;
    let rows = packet.rows.into_iter().zip(reviewed.motions).map(|(assigned, motion)| {
        Ok(super::machine::JobMotion {
            setup: assigned.setup.ok_or("Missing weld setup")?,
            row: assigned.joint,
            motion: motion.ok_or("Missing solved weld motion")?,
        })
    }).collect::<Result<_, String>>()?;
    Ok((rate, rows))
}

pub(super) fn saved_review(
    state: &EngineState, doc: &CamDocument, id: &str,
) -> Result<super::estimate::SavedReview, String> {
    let saved = load(doc, Some(id))?.ok_or_else(|| format!("No saved multi-setup weld job {id}"))?;
    let rate = saved.settings.weld_settings.transfer_rate_mm_min;
    let bindings = saved.bindings.into_iter().map(|binding| (binding.setup, binding.joint)).collect();
    let observed = resolve(state, doc, Some(id), None).map(|review| {
        let packet = review.packet;
        let mut notes = packet.issues;
        notes.extend(packet.unchecked_parts.into_iter().map(|(setup, parts)| {
            format!("{setup} · Transfer screening unavailable for {}", parts.join(", "))
        }));
        (packet.status, notes, packet.rows.into_iter().map(|row| row.joint).collect())
    });
    Ok(super::estimate::SavedReview::new(bindings, rate, observed))
}

pub fn review_multi_job(
    state: &EngineState, job: Option<&str>, settings: Option<MultiJobSettings>,
) -> Result<MultiReviewPacket, String> {
    Ok(resolve(state, &cam_document(state)?, job, settings)?.packet)
}

pub fn save_multi_job(
    state: &mut EngineState, job: Option<&str>, settings: MultiJobSettings, preview: &str,
) -> Result<MultiReviewPacket, String> {
    if let Some(why) = state.history.locked().or_else(|| state.history.busy()) {
        return Err(why.into());
    }
    let doc = cam_document(state)?;
    let reviewed = resolve(state, &doc, job, Some(settings))?;
    let Some(record) = reviewed.save else {
        let reasons = reviewed.packet.rows.iter()
            .filter_map(|row| row.joint.reason.as_ref().map(|why| format!("{}: {why}", row.joint.weld)))
            .chain(reviewed.packet.issues).collect::<Vec<_>>();
        return Err(format!("Multi-setup weld job is incomplete. {}", reasons.join(". ")));
    };
    let value = serde_json::to_value(record).map_err(|error| error.to_string())?;
    if reviewed.packet.preview_fingerprint.as_deref() != Some(preview) {
        return Err("Multi-setup weld job changed. Review the current preview before saving.".into());
    }
    let same = match job {
        Some(id) => doc.multi_setup_weld_jobs.get(id).filter(|old| *old == &value).map(|_| id),
        None => doc.multi_setup_weld_jobs.iter().find(|(_, old)| *old == &value).map(|(id, _)| id.as_str()),
    };
    let id = if let Some(id) = same {
        id.to_owned()
    } else {
        edit_cam_document(state, None, |doc| {
            let id = job.map(str::to_owned).unwrap_or_else(|| doc.next_id("WJOB"));
            doc.multi_setup_weld_jobs.insert(id.clone(), value);
            Ok(id)
        })?
    };
    review_multi_job(state, Some(&id), None)
}

pub(in crate::panels::cam) struct Panel {
    job: Option<String>,
    draft: Option<MultiJobSettings>,
    review: Option<Result<MultiReviewPacket, String>>,
    stamp: Option<InputStamp>,
    estimate: super::estimate::Pane,
    quality: super::quality::ui::Pane,
}

impl Panel {
    pub(in crate::panels::cam) fn new(doc: &CamDocument) -> Self {
        let job = doc.multi_setup_weld_jobs.keys().next().cloned();
        let draft = job.is_none().then(MultiJobSettings::default);
        Self { job, draft, review: None, stamp: None, estimate: super::estimate::Pane::default(), quality: super::quality::ui::Pane::default() }
    }

    pub(in crate::panels::cam) fn show(
        &mut self, ui: &mut egui::Ui, state: &mut EngineState, doc: &CamDocument,
        hits: &mut std::collections::HashMap<String, egui::Rect>,
        saves: &mut Vec<crate::panels::file::SaveRequest>,
        machine_check: &mut super::machine::Runtime, machine_pane: &mut super::machine::ui::Pane,
    ) -> bool {
        let close = ui.add(ui_kit::Button::new("Close multi-setup weld job"));
        hits.insert("cam:multi-weld:close".into(), close.rect);
        if close.clicked() || ui.input(|input| input.key_pressed(egui::Key::Escape)) {
            return true;
        }
        ui.heading("Multi-setup weld job");
        let mut selected = self.job.clone();
        let jobs = multi_jobs(doc);
        let title = selected.as_deref().map_or("New job", |id| {
            jobs.iter().find(|job| job.id == id).map_or(id, |job| job.name.as_str())
        });
        let picker = egui::ComboBox::from_id_salt("multi-weld-job").selected_text(title).show_ui(ui, |ui| {
            let new = ui.selectable_value(&mut selected, None, "New job");
            hits.insert("cam:multi-weld:job:new".into(), new.rect);
            for job in &jobs {
                let option = ui.selectable_value(&mut selected, Some(job.id.clone()), &job.name);
                hits.insert(format!("cam:multi-weld:job:{}", job.id), option.rect);
            }
        });
        hits.insert("cam:multi-weld:job".into(), picker.response.rect);
        if selected != self.job {
            self.job = selected;
            self.draft = self.job.is_none().then(MultiJobSettings::default);
            self.review = None;
        }

        let stamp = input_stamp(state);
        if self.stamp != Some(stamp) || self.review.is_none() {
            self.review = Some(resolve(state, doc, self.job.as_deref(), self.draft.clone()).map(|result| result.packet));
            self.stamp = Some(stamp);
        }
        let packet = match self.review.as_ref().expect("review was filled above") {
            Ok(packet) => packet,
            Err(reason) => {
                ui.label(reason);
                return false;
            }
        };
        let status = match packet.status {
            JobStatus::Draft => "Draft review",
            JobStatus::Current => "Current review",
            JobStatus::Blocked => "Incomplete review",
            JobStatus::Stale => "Stale review",
        };
        ui.label(packet.notice);
        ui.label(status);
        ui.label(FRAME_NOTICE);
        let mut settings = self.draft.clone();
        if let Some(draft) = settings.as_mut() {
            super::tacks::edit(ui, state, &mut draft.weld_settings.tack_for, "cam:multi-weld", hits);
            rotary::edit_seam_order(ui, doc, &mut draft.weld_settings,
                packet.rows.iter().filter_map(|row| row.setup.as_deref().map(|setup| (setup, row.joint.weld.as_str()))),
                "cam:multi-weld", hits);
            let name = ui.horizontal(|ui| {
                ui.label("Job name");
                ui.text_edit_singleline(&mut draft.name)
            }).inner;
            hits.insert("cam:multi-weld:name".into(), name.rect);
            ui.collapsing("Torch settings", |ui| {
                super::edit_torch(ui, &mut draft.weld_settings.torch);
                super::estimate::edit_transfer_rate(ui, &mut draft.weld_settings.transfer_rate_mm_min);
                ui.horizontal(|ui| {
                    ui.label("Tip clearance (mm)");
                    ui.add(egui::DragValue::new(&mut draft.weld_settings.tip_clearance_mm).range(0.0..=f64::MAX).speed(0.1));
                });
            });
        } else {
            let review = ui.add(ui_kit::Button::new("Review current inputs"));
            hits.insert("cam:multi-weld:review".into(), review.rect);
            if review.clicked() {
                self.draft = Some(packet.settings.clone());
                self.review = None;
                return false;
            }
        }

        let save_space = if settings.is_some() { 34.0 } else { 0.0 };
        egui::ScrollArea::vertical().id_salt("multi-weld-rows").max_height((ui.available_height() - save_space).max(80.0)).show(ui, |ui| {
            for issue in &packet.issues {
                ui.label(issue);
            }
            if let Some(draft) = settings.as_mut() {
                let removed = draft.assignments.keys().chain(draft.weld_settings.weld_inputs())
                    .filter(|weld| !packet.rows.iter().any(|row| &row.joint.weld == *weld))
                    .cloned().collect::<std::collections::BTreeSet<_>>();
                for weld in removed {
                    let button = ui.add(ui_kit::Button::new(&format!("Remove settings for {weld}")));
                    hits.insert(format!("cam:multi-weld:remove:{weld}"), button.rect);
                    if button.clicked() {
                        draft.assignments.remove(&weld);
                        draft.weld_settings.overrides.remove(&weld);
                        draft.weld_settings.rotated_pipes.remove(&weld);
                    }
                }
            }
            for (setup, parts) in &packet.unchecked_parts {
                ui.label(format!("{setup} · transfer screening unavailable for {}", parts.join(", ")));
            }
            if let Some(job) = self.job.as_deref().filter(|_| self.draft.is_none()) {
                self.estimate.show(ui, state, job, "cam:multi-weld", hits, saves);
                let job = super::quality::JobRef::multi(job);
                self.quality.show(ui, state, job.clone(), "cam:multi-weld", hits);
                let setups = packet.rows.iter().filter_map(|row| row.setup.as_deref()).collect();
                let pairs = super::machine::unwind_pairs(packet.rows.iter().map(|row| (row.setup.as_deref(), &row.joint)));
                machine_pane.show(ui, state, doc, machine_check, job, setups, &pairs, "cam:multi-weld", hits);
            }
            let mut checkpoints = packet.checkpoints.iter().peekable();
            for (index, row) in packet.rows.iter().enumerate() {
                if checkpoints.peek().is_some_and(|checkpoint| checkpoint.before_weld == row.joint.weld) {
                    let checkpoint = checkpoints.next().expect("peeked at a checkpoint");
                    ui.separator();
                    let from = doc.setup(&checkpoint.from_setup).map_or(checkpoint.from_setup.as_str(), |setup| &setup.name);
                    let to = doc.setup(&checkpoint.to_setup).map_or(checkpoint.to_setup.as_str(), |setup| &setup.name);
                    let process = if checkpoint.process_on == Some(false) { " · Process off" } else { "" };
                    let heading = ui.strong(format!("Refixture · {from} → {to}{process}"));
                    hits.insert(format!("cam:multi-weld:refixture:{}", row.joint.weld), heading.rect);
                    for entry in &checkpoint.welds {
                        if entry.status == ApproachStatus::Reviewed {
                            ui.label(format!("{} · approach reviewed in {to}", entry.weld));
                        } else {
                            for reason in &entry.findings {
                                ui.colored_label(ui_kit::status::warning(ui.ctx()), format!("{} · {reason}", entry.weld));
                            }
                        }
                    }
                    ui.separator();
                }
                let weld = &row.joint.weld;
                let procedure = row.joint.procedure.as_deref().unwrap_or("No procedure");
                let status = match row.joint.status {
                    RowStatus::Ready => "Ready",
                    RowStatus::Stale => "Stale",
                    RowStatus::Refused => "Refused",
                };
                let title = weld_label(weld, row.joint.groove_pass.as_ref());
                ui.label(format!("{}. {title} · {procedure} · {status}", index + 1));
                if let Some(draft) = settings.as_mut() {
                    let mut setup = draft.assignments.get(weld).cloned();
                    let label = setup.as_deref().unwrap_or("Unassigned");
                    let picker = egui::ComboBox::from_id_salt(("multi-weld-setup", weld)).selected_text(label).show_ui(ui, |ui| {
                        let clear = ui.selectable_value(&mut setup, None, "Unassigned");
                        hits.insert(format!("cam:multi-weld:setup:{weld}:none"), clear.rect);
                        for target in &doc.setups {
                            let id = target.id.as_str();
                            let option = ui.selectable_value(&mut setup, Some(id.into()), format!("{} · {id}", target.name));
                            hits.insert(format!("cam:multi-weld:setup:{weld}:{id}"), option.rect);
                        }
                    });
                    let clipped = picker.response.rect.intersect(ui.clip_rect());
                    if clipped.is_positive() {
                        hits.insert(format!("cam:multi-weld:setup:{weld}"), clipped);
                    }
                    if let Some(setup) = setup {
                        draft.assignments.insert(weld.clone(), setup);
                    } else {
                        draft.assignments.remove(weld);
                    }
                    super::edit_pipe_settings(ui, state, &mut draft.weld_settings, weld, "cam:multi-weld", hits);
                } else if let Some(setup) = &row.setup {
                    ui.label(format!("Setup {setup}"));
                }
                if let Some(why) = &row.joint.reason {
                    ui.label(why);
                }
                super::tacks::show_pairing(ui, &row.joint);
                ui.label(format!("Position · {}", row.joint.qualification.position.label()));
                if let Some(basis) = row.joint.qualification.pipe_basis_label() {
                    for part in &row.joint.qualification.base_stock {
                        ui.label(part.label());
                    }
                    ui.label(basis);
                }
                if let Some(workpiece) = &row.joint.workpiece {
                    weld::show_workpiece(ui, workpiece);
                }
                if let Some(pipe) = &row.joint.pipe_layers {
                    ui.collapsing(format!("{} pipe layers", pipe.passes.len()), |ui| {
                        ui.label(weld::workpiece_motion_label(pipe.motion));
                        for (index, pass) in pipe.passes.iter().enumerate() {
                            ui.label(format!("Layer {} · radius {:.2} mm · length {:.2} mm",
                                index + 1, pass.radius_mm, pass.length_mm));
                            if let Some(rotation) = pass.rotation {
                                ui.label(weld::pipe_rotation_label(rotation));
                            }
                        }
                    });
                }
                for finding in &row.joint.qualification.findings {
                    ui.colored_label(ui_kit::status::warning(ui.ctx()), &finding.message);
                }
                if let Some(reindex) = &row.joint.parked_reindex {
                    ui.label(reindex.label());
                }
                if let Some(transfer) = &row.joint.incoming {
                    ui.label(format!("From {} · process off · {:.2} mm", transfer.from_weld, transfer.distance_mm));
                    for contact in &transfer.contacts {
                        ui.colored_label(ui_kit::status::warning(ui.ctx()), format!(
                            "{} · first tip contact at [{:.3}, {:.3}, {:.3}] mm",
                            contact.part, contact.tip.x, contact.tip.y, contact.tip.z,
                        ));
                    }
                }
                ui.separator();
            }
        });
        if settings != self.draft {
            self.draft = settings;
            self.review = None;
        } else if let Some(settings) = settings {
            let save = ui_kit::button::add_enabled(ui, packet.preview_fingerprint.is_some()
                && state.history.locked().is_none(), ui_kit::Button::new("Save reviewed multi-setup job"));
            hits.insert("cam:multi-weld:save".into(), save.rect);
            if let Some(preview) = packet.preview_fingerprint.as_deref().filter(|_| save.clicked()) {
                match save_multi_job(state, self.job.as_deref(), settings, preview) {
                    Ok(saved) => {
                        self.job = saved.job.clone();
                        self.draft = None;
                        self.review = Some(Ok(saved));
                        self.stamp = Some(input_stamp(state));
                    }
                    Err(error) => state.push_notice(format!("CAM: {error}")),
                }
            }
        }
        false
    }
}
