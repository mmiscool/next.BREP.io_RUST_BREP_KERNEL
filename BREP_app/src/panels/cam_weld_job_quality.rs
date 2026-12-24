//! Inspection evidence and explicit release for the current revision of a saved job.

use super::{GroovePass, cam_document, estimate, fingerprint, multi, weld_label};
use crate::document::cam::CamDocument;
use crate::panels::weld_inspections::{inputs, valid_date};
use brep_render::engine_state::{EngineState, WeldClashKind};
use serde::{Deserialize, Serialize};
use serde_json::json;
use std::collections::{BTreeMap, BTreeSet};

#[path = "cam_weld_job_quality_ui.rs"]
pub(super) mod ui;

const KEY: &str = "weldJobQuality";
const VERSION: u32 = 1;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub enum JobKind {
    SingleSetup,
    MultiSetup,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct JobRef {
    pub kind: JobKind,
    pub id: String,
}

impl JobRef {
    pub(super) fn single(id: &str) -> Self {
        Self {
            kind: JobKind::SingleSetup,
            id: id.into(),
        }
    }

    pub(super) fn multi(id: &str) -> Self {
        Self {
            kind: JobKind::MultiSetup,
            id: id.into(),
        }
    }

    pub(super) fn traveler(doc: &CamDocument, id: &str) -> Self {
        if doc.multi_setup_weld_jobs.contains_key(id) {
            Self::multi(id)
        } else {
            Self::single(id)
        }
    }

    fn revision(&self, doc: &CamDocument) -> Result<String, String> {
        let records = match self.kind {
            JobKind::SingleSetup => &doc.weld_jobs,
            JobKind::MultiSetup => &doc.multi_setup_weld_jobs,
        };
        let record = records
            .get(&self.id)
            .ok_or_else(|| format!("No saved weld job {}", self.id))?;
        Ok(fingerprint(json!([self, record])))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub enum Checkpoint {
    FitUp,
    Visual,
    Ndt,
}

impl Checkpoint {
    pub(super) fn label(self) -> &'static str {
        match self {
            Self::FitUp => "Fit-up",
            Self::Visual => "Visual",
            Self::Ndt => "NDT",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum Disposition {
    Accepted,
    Rejected,
    Rework,
    Hold,
}

impl Disposition {
    pub(super) fn label(self) -> &'static str {
        match self {
            Self::Accepted => "Accepted",
            Self::Rejected => "Rejected",
            Self::Rework => "Rework",
            Self::Hold => "Hold",
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct Signature {
    pub reviewer: String,
    /// Calendar date YYYY-MM-DD.
    pub date: String,
    /// Evidence reference supplied by the reviewer.
    pub evidence: Option<String>,
}

impl Signature {
    fn validate(&self) -> Result<(), String> {
        if !valid_date(&self.date) {
            return Err("Enter a valid inspection date in YYYY-MM-DD form.".into());
        }
        validate_text("Reviewer", &self.reviewer)?;
        if let Some(reference) = &self.evidence {
            validate_text("Evidence reference", reference)?;
        }
        Ok(())
    }
}

fn validate_text(field: &str, value: &str) -> Result<(), String> {
    if value.trim().is_empty() || value.chars().any(char::is_control) {
        return Err(format!("Enter {field} as nonempty text."));
    }
    Ok(())
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct Inspection {
    pub weld: String,
    pub checkpoint: Checkpoint,
    pub disposition: Disposition,
    pub method: String,
    pub signature: Signature,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct WaiverInput {
    pub finding: String,
    pub reason: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct Checklist {
    pub revision: usize,
    pub job_revision: String,
    /// A weld ID and its additional required nondestructive test method.
    pub ndt: BTreeMap<String, String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct RecordedInspection {
    pub id: usize,
    pub checklist_revision: usize,
    pub model_revision: String,
    pub setup: String,
    pub procedure: String,
    pub inspection: Inspection,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub enum FindingKind {
    Qualification,
    Clash,
    Estimate,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct Finding {
    pub id: String,
    pub kind: FindingKind,
    pub welds: Vec<String>,
    pub blocking: bool,
    pub message: String,
}

impl Finding {
    fn new(
        kind: FindingKind,
        welds: Vec<String>,
        blocking: bool,
        code: &str,
        message: String,
    ) -> Self {
        Self {
            id: fingerprint(json!([kind, welds, code, message])),
            kind,
            welds,
            blocking,
            message,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct Waiver {
    pub finding: Finding,
    pub reason: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct ClashEvidence {
    pub scene_job: u64,
    pub stage: String,
    pub candidate_pairs: usize,
    pub exact_checked_pairs: usize,
    pub skipped_pairs: usize,
    pub findings: Vec<Finding>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct ReleaseRecord {
    pub id: usize,
    pub job_revision: String,
    pub model_revision: String,
    pub checklist_revision: usize,
    pub inspections: Vec<usize>,
    pub clash_review: ClashEvidence,
    pub signature: Signature,
    pub waivers: Vec<Waiver>,
}

#[derive(Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Log {
    checklists: Vec<Checklist>,
    inspections: Vec<RecordedInspection>,
    releases: Vec<ReleaseRecord>,
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Book {
    version: u32,
    jobs: BTreeMap<JobKind, BTreeMap<String, Log>>,
}

impl Book {
    fn load(state: &EngineState) -> Result<Self, String> {
        let Some(value) = state.history.document_block(KEY) else {
            return Ok(Self {
                version: VERSION,
                jobs: BTreeMap::new(),
            });
        };
        if value["version"].as_u64() != Some(u64::from(VERSION)) {
            return Err("Unsupported weld job inspection record version.".into());
        }
        serde_json::from_value(value.clone())
            .map_err(|error| format!("Invalid weld job inspection record: {error}"))
    }

    fn log(&self, job: &JobRef) -> Option<&Log> {
        self.jobs.get(&job.kind)?.get(&job.id)
    }

    fn log_mut(&mut self, job: &JobRef) -> &mut Log {
        self.jobs
            .entry(job.kind)
            .or_default()
            .entry(job.id.clone())
            .or_default()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub enum CheckStatus {
    Missing,
    Accepted,
    Rejected,
    Rework,
    Hold,
    Stale,
}

impl CheckStatus {
    pub(super) fn label(self) -> &'static str {
        match self {
            Self::Missing => "Missing",
            Self::Accepted => "Accepted",
            Self::Rejected => "Rejected",
            Self::Rework => "Rework",
            Self::Hold => "Hold",
            Self::Stale => "Stale",
        }
    }
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct Check {
    pub checkpoint: Checkpoint,
    pub method: Option<String>,
    pub status: CheckStatus,
    pub inspection: Option<usize>,
    pub prerequisites_met: bool,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct QualityRow {
    pub weld: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    groove_pass: Option<GroovePass>,
    pub setup: String,
    pub procedure: String,
    pub checks: Vec<Check>,
}

impl QualityRow {
    fn label(&self) -> String {
        weld_label(&self.weld, self.groove_pass.as_ref())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub enum Status {
    Unconfigured,
    Held,
    Ready,
    Released,
    Stale,
}

impl Status {
    pub(super) fn label(self) -> &'static str {
        match self {
            Self::Unconfigured => "Not configured",
            Self::Held => "Held",
            Self::Ready => "Ready to release",
            Self::Released => "Released",
            Self::Stale => "Release stale",
        }
    }
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct Report {
    pub job: JobRef,
    pub job_revision: String,
    pub model_revision: String,
    /// Optimistic token for all writes. Includes the current clash findings and evidence history.
    pub token: String,
    pub job_current: bool,
    pub checklist_current: bool,
    pub checklist: Option<Checklist>,
    pub status: Status,
    pub rows: Vec<QualityRow>,
    pub findings: Vec<Finding>,
    pub holds: Vec<String>,
    pub release_changes: Vec<String>,
    pub clash_review: Option<ClashEvidence>,
    pub inspections: Vec<RecordedInspection>,
    pub releases: Vec<ReleaseRecord>,
}

fn live_review(
    state: &EngineState,
    doc: &CamDocument,
    job: &JobRef,
) -> Result<estimate::SavedReview, String> {
    match job.kind {
        JobKind::SingleSetup => estimate::saved_single_review(state, doc, &job.id),
        JobKind::MultiSetup => multi::saved_review(state, doc, &job.id),
    }
}

fn qualification_findings(saved: &estimate::SavedReview) -> Vec<Finding> {
    saved
        .bindings
        .iter()
        .filter_map(|(_, binding)| saved.live.get(&binding.weld))
        .flat_map(|row| {
            row.qualification.findings.iter().map(move |entry| {
                let blocking = matches!(
                    entry.code,
                    "jointFamilyOutsideScope"
                        | "materialPairOutsideScope"
                        | "thicknessOutsideScope"
                        | "positionOutsideScope"
                );
                Finding::new(
                    FindingKind::Qualification,
                    vec![row.weld.clone()],
                    blocking,
                    entry.code,
                    entry.message.clone(),
                )
            })
        })
        .collect()
}

fn clash_findings(
    state: &EngineState,
    welds: &BTreeSet<&str>,
) -> (Option<ClashEvidence>, Vec<Finding>) {
    let Some(report) = state.current_weld_clash_report() else {
        return (None, Vec::new());
    };
    let covered = report
        .joints
        .iter()
        .map(|joint| joint.weld.as_str())
        .collect::<BTreeSet<_>>();
    let findings: Vec<_> = report
        .findings
        .iter()
        .filter_map(|finding| {
            if finding.kind == WeldClashKind::Touching {
                return None;
            }
            let focal: BTreeSet<_> = finding
                .welds
                .iter()
                .filter(|id| welds.contains(id.as_str()))
                .cloned()
                .collect();
            if focal.is_empty() {
                return None;
            }
            let blocking = finding.kind == WeldClashKind::Overlap;
            let message = if let Some(volume) = finding.volume_mm3 {
                format!("{} Overlap {volume} mm³.", finding.message)
            } else {
                finding.message.clone()
            };
            Some(Finding::new(
                FindingKind::Clash,
                focal.into_iter().collect(),
                blocking,
                "solidReview",
                message,
            ))
        })
        .collect();
    let evidence = welds.is_subset(&covered).then(|| ClashEvidence {
        scene_job: report.job,
        stage: serde_json::to_value(report.stage)
            .ok()
            .and_then(|value| value.as_str().map(str::to_owned))
            .unwrap_or_default(),
        candidate_pairs: report.candidate_pairs,
        exact_checked_pairs: report.exact_checked_pairs,
        skipped_pairs: report.skipped_pairs,
        findings: findings.clone(),
    });
    (evidence, findings)
}

fn checks_for(
    weld: &str,
    checklist: &Checklist,
    model: &str,
    inspections: &[RecordedInspection],
) -> Vec<Check> {
    let mut checks = vec![(Checkpoint::FitUp, None), (Checkpoint::Visual, None)];
    if let Some(method) = checklist.ndt.get(weld) {
        checks.push((Checkpoint::Ndt, Some(method.clone())));
    }
    let mut prerequisite = Some(0);
    checks
        .into_iter()
        .map(|(checkpoint, method)| {
            let current = inspections.iter().rev().find(|record| {
                record.checklist_revision == checklist.revision
                    && record.model_revision == model
                    && record.inspection.weld == weld
                    && record.inspection.checkpoint == checkpoint
            });
            let prerequisites_met = prerequisite.is_some();
            let status = match current {
                None if inspections.iter().any(|old| {
                    old.inspection.weld == weld && old.inspection.checkpoint == checkpoint
                }) =>
                {
                    CheckStatus::Stale
                }
                None => CheckStatus::Missing,
                Some(record) => match record.inspection.disposition {
                    Disposition::Accepted
                        if prerequisite.is_some_and(|previous| record.id > previous) =>
                    {
                        CheckStatus::Accepted
                    }
                    Disposition::Accepted => CheckStatus::Stale,
                    Disposition::Hold => CheckStatus::Hold,
                    Disposition::Rejected => CheckStatus::Rejected,
                    Disposition::Rework => CheckStatus::Rework,
                },
            };
            let inspection = current.map(|record| record.id);
            prerequisite = inspection.filter(|_| status == CheckStatus::Accepted);
            Check {
                checkpoint,
                method,
                status,
                inspection,
                prerequisites_met,
            }
        })
        .collect()
}

impl Report {
    fn accepted_ids(&self) -> Vec<usize> {
        self.rows
            .iter()
            .flat_map(|row| &row.checks)
            .filter_map(|check| {
                check
                    .inspection
                    .filter(|_| check.status == CheckStatus::Accepted)
            })
            .collect()
    }
}

fn project(
    state: &EngineState,
    doc: &CamDocument,
    job: &JobRef,
    saved: &estimate::SavedReview,
    log: &Log,
    estimate: Option<&estimate::Estimate>,
) -> Result<Report, String> {
    let job_revision = job.revision(doc)?;
    let model_revision = fingerprint(inputs(
        &state.history.prefix_request(),
        state.history.parts_library(),
    ));
    let checklist = log.checklists.last().cloned();
    let checklist_current = checklist
        .as_ref()
        .is_some_and(|list| list.job_revision == job_revision);
    let rows = saved
        .bindings
        .iter()
        .map(|(setup, binding)| {
            let mut checks = checklist.as_ref().map_or_else(Vec::new, |list| {
                checks_for(&binding.weld, list, &model_revision, &log.inspections)
            });
            if !saved.current || !checklist_current {
                for check in &mut checks {
                    check.prerequisites_met = false;
                    if check.inspection.is_some() {
                        check.status = CheckStatus::Stale;
                    }
                }
            }
            QualityRow {
                weld: binding.weld.clone(),
                groove_pass: binding.groove_pass.clone(),
                setup: setup.clone(),
                procedure: binding.procedure.clone(),
                checks,
            }
        })
        .collect::<Vec<_>>();
    let (clash_review, clashes) = clash_findings(
        state, &saved.bindings.iter().map(|(_, binding)| binding.feature_id()).collect(),
    );
    let mut findings = qualification_findings(saved);
    if let Some(release) = log.releases.last().filter(|release| {
        clash_review.is_none()
            && release.job_revision == job_revision
            && release.model_revision == model_revision
    }) {
        findings.extend(release.clash_review.findings.iter().cloned());
    }
    findings.extend(clashes);
    if let Some(estimate) = estimate {
        findings.extend(estimate.efficiency_advisories().map(|(weld, message)| {
            Finding::new(
                FindingKind::Estimate,
                vec![weld.into()],
                false,
                "efficiencyBand",
                message,
            )
        }));
    }
    let mut unique = BTreeSet::new();
    findings.retain(|entry| unique.insert(entry.id.clone()));
    let mut holds = Vec::new();
    if !saved.current {
        holds.push("The saved weld job is stale or blocked. Review and save it again.".into());
        holds.extend(saved.notes.iter().cloned());
    }
    if !checklist_current {
        holds.push(
            if checklist.is_some() {
                "Confirm the checklist for the current job revision."
            } else {
                "Configure the required checkpoints."
            }
            .into(),
        );
    }
    for row in &rows {
        for check in &row.checks {
            if check.status != CheckStatus::Accepted {
                holds.push(format!(
                    "{} · {} · {}",
                    row.weld,
                    check.checkpoint.label(),
                    check.status.label()
                ));
            }
        }
    }

    // The saved inspection is still readable on reopen, before the operator
    // runs another transient clash check. Any fresh result can reveal a new
    // unwaived blocker. Geometry edits also supersede the pinned model.
    let token = fingerprint(json!([
        job_revision,
        model_revision,
        saved.current,
        log,
        clash_review,
        findings
            .iter()
            .filter(|finding| finding.blocking)
            .collect::<Vec<_>>()
    ]));
    let mut report = Report {
        job: job.clone(),
        job_revision,
        model_revision,
        token,
        job_current: saved.current,
        checklist_current,
        checklist,
        status: Status::Unconfigured,
        rows,
        findings,
        holds,
        release_changes: Vec::new(),
        clash_review,
        inspections: log.inspections.clone(),
        releases: log.releases.clone(),
    };
    let current_release = report.releases.last().is_some_and(|release| {
        let waived: BTreeSet<_> = release
            .waivers
            .iter()
            .map(|waiver| waiver.finding.id.as_str())
            .collect();
        report.holds.is_empty()
            && release.job_revision == report.job_revision
            && release.model_revision == report.model_revision
            && report
                .checklist
                .as_ref()
                .is_some_and(|list| list.revision == release.checklist_revision)
            && release.inspections == report.accepted_ids()
            && report
                .findings
                .iter()
                .filter(|finding| finding.blocking)
                .all(|finding| waived.contains(finding.id.as_str()))
    });
    if current_release {
        report.status = Status::Released;
        return Ok(report);
    }
    if let Some(prior) = report.releases.last() {
        let short = |value: &str| value.chars().take(12).collect::<String>();
        if prior.job_revision != report.job_revision {
            report.release_changes.push(format!(
                "Saved job revision changed. Expected {}, observed {}.",
                short(&prior.job_revision),
                short(&report.job_revision)
            ));
        }
        if prior.model_revision != report.model_revision {
            report.release_changes.push(format!(
                "Model revision changed. Expected {}, observed {}.",
                short(&prior.model_revision),
                short(&report.model_revision)
            ));
        }
        if report
            .checklist
            .as_ref()
            .is_none_or(|list| list.revision != prior.checklist_revision)
        {
            report.release_changes.push(format!(
                "The release used checklist revision {}.",
                prior.checklist_revision
            ));
        }
        if prior.inspections != report.accepted_ids() {
            report
                .release_changes
                .push("The accepted checkpoint evidence changed.".into());
        }
    }
    if report.clash_review.is_none() {
        report
            .holds
            .push("Complete a current clash review covering every weld in this job.".into());
    }
    report.status = if !report.releases.is_empty() {
        Status::Stale
    } else if report.checklist.is_none() {
        Status::Unconfigured
    } else if report.holds.is_empty() && !report.findings.iter().any(|finding| finding.blocking) {
        Status::Ready
    } else {
        Status::Held
    };
    Ok(report)
}

pub fn read(state: &EngineState, job: &JobRef) -> Result<Report, String> {
    let doc = cam_document(state)?;
    let saved = live_review(state, &doc, job)?;
    let book = Book::load(state)?;
    let empty = Log::default();
    let log = book.log(job).unwrap_or(&empty);
    let estimate = estimate::calculate(state, &job.id, &saved).ok();
    project(state, &doc, job, &saved, log, estimate.as_ref())
}

pub(super) fn traveler_report(
    state: &EngineState,
    doc: &CamDocument,
    job: &JobRef,
    review: &estimate::SavedReview,
    estimate: Option<&estimate::Estimate>,
) -> Result<Report, String> {
    let book = Book::load(state)?;
    let empty = Log::default();
    project(
        state,
        doc,
        job,
        review,
        book.log(job).unwrap_or(&empty),
        estimate,
    )
}

fn modify(
    state: &mut EngineState,
    job: &JobRef,
    token: &str,
    apply: impl FnOnce(&Report, &mut Log) -> Result<bool, String>,
) -> Result<Report, String> {
    if let Some(reason) = state.history.locked().or_else(|| state.history.busy()) {
        return Err(reason.into());
    }
    let report = read(state, job)?;
    if report.token != token {
        return Err(
            "The inspection review changed. Read the current review before recording a decision."
                .into(),
        );
    }
    if !report.job_current {
        return Err(report
            .holds
            .first()
            .cloned()
            .unwrap_or_else(|| "Review and save the current weld job first.".into()));
    }
    let mut book = Book::load(state)?;
    if !apply(&report, book.log_mut(job))? {
        return Ok(report);
    }
    let value = serde_json::to_value(book).map_err(|error| error.to_string())?;
    state.history.set_document_block(KEY, Some(value), None);
    state.dirty = true;
    read(state, job)
}

pub fn configure(
    state: &mut EngineState,
    job: &JobRef,
    token: &str,
    ndt: BTreeMap<String, String>,
) -> Result<Report, String> {
    modify(state, job, token, |report, log| {
        for (weld, method) in &ndt {
            if !report.rows.iter().any(|row| row.weld == *weld) {
                return Err(format!("No weld {weld} in this saved job."));
            }
            validate_text("the required NDT method", method)?;
        }
        if log
            .checklists
            .last()
            .is_some_and(|list| list.job_revision == report.job_revision && list.ndt == ndt)
        {
            return Ok(false);
        }
        log.checklists.push(Checklist {
            revision: log.checklists.len() + 1,
            job_revision: report.job_revision.clone(),
            ndt,
        });
        Ok(true)
    })
}

pub fn append(
    state: &mut EngineState,
    job: &JobRef,
    token: &str,
    inspection: Inspection,
) -> Result<Report, String> {
    inspection.signature.validate()?;
    validate_text("the inspection method", &inspection.method)?;
    modify(state, job, token, |report, log| {
        let checklist = report
            .checklist
            .as_ref()
            .filter(|_| report.checklist_current)
            .ok_or("Configure the checklist for the current saved job.")?;
        let row = report
            .rows
            .iter()
            .find(|row| row.weld == inspection.weld)
            .ok_or_else(|| format!("No weld {} in this saved job.", inspection.weld))?;
        let check = row
            .checks
            .iter()
            .find(|check| check.checkpoint == inspection.checkpoint)
            .ok_or_else(|| {
                format!(
                    "{} does not require {}.",
                    row.weld,
                    inspection.checkpoint.label()
                )
            })?;
        if inspection.disposition == Disposition::Accepted {
            if !check.prerequisites_met {
                return Err(format!(
                    "{}: accept the earlier checkpoints before {}.",
                    row.weld,
                    check.checkpoint.label()
                ));
            }
            if let Some(expected) = check
                .method
                .as_deref()
                .filter(|method| *method != inspection.method)
            {
                return Err(format!("{} requires NDT method {expected}.", row.weld));
            }
        }
        log.inspections.push(RecordedInspection {
            id: log.inspections.len() + 1,
            checklist_revision: checklist.revision,
            model_revision: report.model_revision.clone(),
            setup: row.setup.clone(),
            procedure: row.procedure.clone(),
            inspection,
        });
        Ok(true)
    })
}

pub fn release(
    state: &mut EngineState,
    job: &JobRef,
    token: &str,
    signature: Signature,
    waivers: Vec<WaiverInput>,
) -> Result<Report, String> {
    signature.validate()?;
    modify(state, job, token, |report, log| {
        if report.status == Status::Released {
            return Err("This revision is already released.".into());
        }
        if !report.holds.is_empty() {
            return Err(report.holds.join(" "));
        }
        let checklist = report
            .checklist
            .as_ref()
            .ok_or("Configure the required checkpoints.")?;
        let clash = report
            .clash_review
            .clone()
            .ok_or("Complete the clash review before release.")?;
        let blocked: BTreeMap<_, _> = report
            .findings
            .iter()
            .filter(|finding| finding.blocking)
            .map(|finding| (finding.id.as_str(), finding))
            .collect();
        let mut reasons = BTreeMap::new();
        for waiver in waivers {
            validate_text("a waiver reason", &waiver.reason)?;
            if !blocked.contains_key(waiver.finding.as_str()) {
                return Err(format!(
                    "No current release blocker {} to waive.",
                    waiver.finding
                ));
            }
            if reasons.insert(waiver.finding, waiver.reason).is_some() {
                return Err("Supply only one waiver per finding.".into());
            }
        }
        let mut recorded = Vec::new();
        let mut outstanding = Vec::new();
        for finding in report.findings.iter().filter(|finding| finding.blocking) {
            if let Some(reason) = reasons.remove(&finding.id) {
                recorded.push(Waiver {
                    finding: finding.clone(),
                    reason,
                });
            } else {
                outstanding.push(format!(
                    "{} · {}",
                    finding.welds.join(", "),
                    finding.message
                ));
            }
        }
        if !outstanding.is_empty() {
            return Err(format!(
                "Resolve or explicitly waive each release blocker. {}",
                outstanding.join(" ")
            ));
        }
        log.releases.push(ReleaseRecord {
            id: log.releases.len() + 1,
            job_revision: report.job_revision.clone(),
            model_revision: report.model_revision.clone(),
            checklist_revision: checklist.revision,
            inspections: report.accepted_ids(),
            clash_review: clash,
            signature,
            waivers: recorded,
        });
        Ok(true)
    })
}
