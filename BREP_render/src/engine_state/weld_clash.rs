//! A generation-bound fabrication review. The history worker owns the exact
//! solids. The UI sends their handles and dispatches one small Boolean batch
//! per reply, so cancel or a rebuild can stop scheduling immediately.

use super::{
    EngineState,
    interference::{
        VOLUME_EPSILON, conservative_bounds, contact_witness, overlaps, weld_intersection_volume,
    },
};
use brep_kernel::feature_pipeline::weldment::View;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

const PAIRS_PER_BATCH: usize = 4;
const WITNESS_GROUP: &str = "weld-clash-witness";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub enum WeldClashPhase {
    Planning,
    Checking,
    Complete,
    Cancelled,
    Stale,
    Failed,
}

impl WeldClashPhase {
    pub fn running(self) -> bool {
        matches!(self, Self::Planning | Self::Checking)
    }
}

#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WeldClashOperand {
    pub body: String,
    pub weld: Option<String>,
    pub occurrence: Option<String>,
    pub hidden: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub enum WeldClashKind {
    Overlap,
    Touching,
    Unverified,
    MissingBead,
    MissingParticipant,
    MissingGeometry,
    AmbiguousOwnership,
}

#[derive(Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WeldClashFinding {
    pub kind: WeldClashKind,
    pub welds: Vec<String>,
    pub operands: Vec<WeldClashOperand>,
    pub message: String,
    pub volume_mm3: Option<f64>,
    pub witness_mm: Option<[f32; 3]>,
}

impl WeldClashFinding {
    fn input(
        kind: WeldClashKind,
        welds: Vec<String>,
        operands: Vec<WeldClashOperand>,
        message: String,
    ) -> Self {
        Self {
            kind,
            welds,
            operands,
            message,
            volume_mm3: None,
            witness_mm: None,
        }
    }
}

#[derive(Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WeldClashJoint {
    pub weld: String,
    pub status: String,
    pub beads: Vec<String>,
    pub intended_contacts: Vec<super::weld_joints::WeldJointParticipant>,
}

#[derive(Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WeldClashReport {
    pub job: u64,
    pub phase: WeldClashPhase,
    pub stage: View,
    pub joints: Vec<WeldClashJoint>,
    pub candidate_pairs: usize,
    pub exact_checked_pairs: usize,
    pub skipped_pairs: usize,
    pub volume_tolerance_mm3: f64,
    pub findings: Vec<WeldClashFinding>,
    pub message: Option<String>,
}

#[derive(Default)]
pub(super) struct WeldClashReview {
    next_id: u64,
    job: Option<ReviewJob>,
    witness_visible: bool,
    located_bodies: Option<Vec<String>>,
}

#[derive(PartialEq, Eq)]
struct Revision {
    generation: u64,
    history: u64,
}

struct ReviewJob {
    revision: Revision,
    report: WeldClashReport,
    bodies: Vec<(WeldClashOperand, u32)>,
    pairs: VecDeque<[usize; 2]>,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct WeldClashWork {
    job: u64,
    task: Task,
}

#[derive(Debug, Serialize, Deserialize)]
enum Task {
    Plan {
        bodies: Vec<PlanBody>,
        mates: Vec<BTreeSet<usize>>,
    },
    Check(Vec<CheckPair>),
}

#[derive(Debug, Serialize, Deserialize)]
struct PlanBody {
    handle: u32,
    weld: Option<usize>,
    focused: bool,
    ambiguous: bool,
}

#[derive(Debug, Serialize, Deserialize)]
struct CheckPair {
    operands: [usize; 2],
    handles: [u32; 2],
}

#[derive(Debug, Serialize, Deserialize)]
pub struct WeldClashReply {
    job: u64,
    result: WorkResult,
}

#[derive(Debug, Serialize, Deserialize)]
enum WorkResult {
    Planned {
        pairs: Vec<[usize; 2]>,
        skipped: usize,
        unavailable: Vec<usize>,
    },
    Checked {
        count: usize,
        findings: Vec<PairFinding>,
    },
}

#[derive(Debug, Serialize, Deserialize)]
struct PairFinding {
    operands: [usize; 2],
    result: PairResult,
}

#[derive(Debug, Serialize, Deserialize)]
enum PairResult {
    Overlap {
        volume: f64,
        witness: Option<[f32; 3]>,
    },
    Touching,
    Unverified(String),
}

pub(crate) fn run_weld_clash(work: WeldClashWork) -> WeldClashReply {
    let result = match work.task {
        Task::Plan { bodies, mates } => plan(&bodies, &mates),
        Task::Check(batch) => WorkResult::Checked {
            count: batch.len(),
            findings: batch
                .into_iter()
                .filter_map(|pair| {
                    check(pair.handles).map(|result| PairFinding {
                        operands: pair.operands,
                        result,
                    })
                })
                .collect(),
        },
    };
    WeldClashReply {
        job: work.job,
        result,
    }
}

fn plan(bodies: &[PlanBody], mates: &[BTreeSet<usize>]) -> WorkResult {
    let mut available = Vec::with_capacity(bodies.len());
    let mut unavailable = Vec::new();
    for (index, body) in bodies.iter().enumerate() {
        if body.ambiguous {
            continue;
        }
        match brep_kernel::registered_solid_clone(body.handle) {
            Ok(solid) => available.push((index, conservative_bounds(&solid))),
            Err(_) => unavailable.push(index),
        }
    }
    // Sweep the X intervals. A non-deposit only visits active deposits,
    // so widely separated weld clusters do not revisit every part to their
    // left. An unavailable bound leaves the body active across the sweep.
    let lower_x =
        |bounds: Option<crate::camera::Aabb>| bounds.map_or(f64::NEG_INFINITY, |b| b.min[0]);
    let upper_x = |bounds: Option<crate::camera::Aabb>| bounds.map_or(f64::INFINITY, |b| b.max[0]);
    available.sort_by(|a, b| lower_x(a.1).total_cmp(&lower_x(b.1)));
    let mut endings: Vec<_> = (0..available.len()).collect();
    endings.sort_unstable_by(|&i, &j| upper_x(available[i].1).total_cmp(&upper_x(available[j].1)));
    let mut endings = endings.into_iter().peekable();
    let mut active = BTreeSet::<usize>::new();
    let mut active_deposits = BTreeSet::<usize>::new();
    let mut pairs = Vec::new();
    for (position, &(i, a)) in available.iter().enumerate() {
        while let Some(old) = endings.next_if(|&j| upper_x(available[j].1) < lower_x(a)) {
            active.remove(&old);
            active_deposits.remove(&old);
        }
        let body = &bodies[i];
        let neighbours = if body.focused {
            &active
        } else {
            &active_deposits
        };
        for &other in neighbours {
            let (j, b) = available[other];
            if a.zip(b).is_some_and(|(a, b)| !overlaps(&a, &b)) {
                continue;
            }
            let [left, right] = if body.focused && (!bodies[j].focused || i < j) {
                [i, j]
            } else {
                [j, i]
            };
            let Some(weld) = bodies[left].weld else {
                continue;
            };
            match bodies[right].weld {
                Some(other) if other == weld => continue,
                None if mates[weld].contains(&right) => continue,
                _ => pairs.push([left, right]),
            }
        }
        active.insert(position);
        if body.focused {
            active_deposits.insert(position);
        }
    }
    // All unordered pairs involving a focused deposit, even when their
    // operands never reach the Boolean stage.
    let mut total = 0;
    let mut previous_focused = 0;
    for (index, body) in bodies.iter().enumerate() {
        total += if body.focused {
            index
        } else {
            previous_focused
        };
        previous_focused += usize::from(body.focused);
    }
    pairs.sort_unstable();
    let skipped = total - pairs.len();
    WorkResult::Planned {
        pairs,
        skipped,
        unavailable,
    }
}

fn check([a, b]: [u32; 2]) -> Option<PairResult> {
    match weld_intersection_volume(a, b) {
        Ok((volume, vertices)) if volume.is_finite() && volume > VOLUME_EPSILON => {
            let witness = vertices
                .into_iter()
                .find(|p| p.iter().all(|v| v.is_finite()));
            Some(PairResult::Overlap { volume, witness })
        }
        Ok((volume, _)) if volume.is_finite() && volume >= 0.0 => {
            let contact = (|| {
                let a = brep_kernel::registered_solid_clone(a)?;
                let b = brep_kernel::registered_solid_clone(b)?;
                contact_witness(&a, &b)
            })();
            match contact {
                Ok(true) => Some(PairResult::Touching),
                Ok(false) => None,
                Err(error) => Some(PairResult::Unverified(error)),
            }
        }
        Ok(_) => Some(PairResult::Unverified(
            "The intersection returned an invalid volume.".into(),
        )),
        Err(error) => Some(PairResult::Unverified(error)),
    }
}

impl EngineState {
    fn weld_clash_revision(&self) -> Revision {
        Revision {
            generation: self.applied_generation(),
            history: self.history_revision(),
        }
    }

    pub fn start_weld_clash(&mut self, welds: Option<&[String]>) -> Result<u64, String> {
        self.refresh_weld_clash();
        if self.weld_clash_report().is_some_and(|r| r.phase.running()) {
            return Err("A weld clash review is already running.".into());
        }
        if self.runner_down {
            return Err("The background geometry worker is unavailable.".into());
        }
        if self.run_pending()
            || self.expression_preview.is_some()
            || self.illustration_snapshot.is_some()
        {
            return Err(
                "Finish the active model build or preview before checking weld clashes.".into(),
            );
        }
        self.body_readable()?;

        let rows = self.weld_clash_joints();
        let occurrence_owners = self.weld_occurrence_owners();
        let known: BTreeSet<_> = rows.iter().map(|row| row.id.as_str()).collect();
        let wanted: BTreeSet<_> = match welds {
            Some([]) => return Err("Supply at least one weld ID or omit the weld filter.".into()),
            Some(welds) => welds.iter().map(String::as_str).collect(),
            None => known.clone(),
        };
        if let Some(id) = wanted.difference(&known).next() {
            return Err(format!("No weld named {id}."));
        }
        if wanted.is_empty() {
            return Err("There are no weld joints to review.".into());
        }

        let tools = self.tool_bodies();
        let mut claims = BTreeMap::<&str, Vec<usize>>::new();
        let mut duplicate_fillers = BTreeSet::new();
        for (index, row) in rows.iter().enumerate() {
            for bead in &row.bodies {
                claims.entry(bead).or_default().push(index);
            }
            if row.status == "DUPLICATE_FILLER" {
                if let Some(filler) = self
                    .weld_records
                    .get(&row.id)
                    .and_then(|record| record.custom_filler.as_deref())
                {
                    claims.entry(filler).or_default().push(index);
                    duplicate_fillers.insert(filler);
                }
            }
        }

        // Start from physical provenance, which also names solids whose
        // display payload failed. The worker reports those handles as missing.
        let physical: BTreeSet<&str> = self
            .provenance
            .keys()
            .map(String::as_str)
            .filter(|name| {
                !tools.contains(*name) && self.scene.solid(name).is_none_or(|s| !s.is_sketch)
            })
            .collect();
        let mut bodies = Vec::with_capacity(physical.len());
        let mut plan_bodies = Vec::with_capacity(physical.len());
        let mut indices = BTreeMap::new();
        let mut findings = Vec::new();
        for name in physical {
            let owners = claims.get(name).map_or(&[][..], Vec::as_slice);
            let weld = owners.first().copied().filter(|_| owners.len() == 1);
            let focused = owners.iter().any(|&i| wanted.contains(rows[i].id.as_str()));
            let display = self.scene.solid(name);
            let operand = WeldClashOperand {
                body: name.to_owned(),
                weld: weld.map(|i| rows[i].id.clone()),
                occurrence: occurrence_owners
                    .get(name)
                    .and_then(|owner| super::weld_joints::weld_occurrence_path(owner, name)),
                hidden: display.is_some_and(|s| !s.visible),
            };
            let ambiguous = owners.len() > 1 || duplicate_fillers.contains(name);
            if ambiguous {
                let welds = owners
                    .iter()
                    .map(|&i| rows[i].id.clone())
                    .collect::<Vec<_>>();
                let message = format!(
                    "{} is claimed by {}. Its weld ownership is ambiguous.",
                    name,
                    welds.join(", ")
                );
                findings.push(WeldClashFinding::input(
                    WeldClashKind::AmbiguousOwnership,
                    welds,
                    vec![operand.clone()],
                    message,
                ));
            }
            let handle = display.map_or(0, |s| s.source_handle);
            indices.insert(name, bodies.len());
            bodies.push((operand, handle));
            plan_bodies.push(PlanBody {
                handle,
                weld,
                focused,
                ambiguous,
            });
        }
        let mates = rows
            .iter()
            .map(|row| {
                row.participants
                    .iter()
                    .filter_map(|part| indices.get(part.solid.as_str()).copied())
                    .collect::<BTreeSet<_>>()
            })
            .collect();

        let mut joints = Vec::new();
        for row in &rows {
            if !wanted.contains(row.id.as_str()) {
                continue;
            }
            if (row.bodies.is_empty() && row.status != "DUPLICATE_FILLER")
                || row.status == "PARTIAL"
            {
                let name = self
                    .weld_records
                    .get(&row.id)
                    .and_then(|record| record.custom_filler.as_deref());
                let reference = name.map_or(String::new(), |name| format!(" ({name})"));
                findings.push(WeldClashFinding::input(
                    WeldClashKind::MissingBead,
                    vec![row.id.clone()],
                    Vec::new(),
                    format!(
                        "{}: modeled bead geometry is missing or incomplete{reference} ({}).",
                        row.id, row.status
                    ),
                ));
            }
            for bead in &row.bodies {
                if !indices.contains_key(bead.as_str()) {
                    findings.push(WeldClashFinding::input(
                        WeldClashKind::MissingBead,
                        vec![row.id.clone()],
                        Vec::new(),
                        format!(
                            "{}: bead {bead} is unavailable for the clash review.",
                            row.id
                        ),
                    ));
                }
            }
            if !row.bodies.is_empty() && row.participants.is_empty() {
                findings.push(WeldClashFinding::input(
                    WeldClashKind::MissingParticipant,
                    vec![row.id.clone()],
                    Vec::new(),
                    format!(
                        "{}: no solved mating participants. No intended contacts can be excluded.",
                        row.id
                    ),
                ));
            }
            for participant in &row.participants {
                if !participant.present {
                    findings.push(WeldClashFinding::input(
                        WeldClashKind::MissingParticipant,
                        vec![row.id.clone()],
                        Vec::new(),
                        format!(
                            "{}: mating body {} is unavailable.",
                            row.id, participant.solid
                        ),
                    ));
                }
            }
            joints.push(WeldClashJoint {
                weld: row.id.clone(),
                status: row.status.clone(),
                beads: row.bodies.clone(),
                intended_contacts: row.participants.clone(),
            });
        }

        self.weld_clash.next_id += 1;
        let job = self.weld_clash.next_id;
        if !self.runner.submit_weld_clash(WeldClashWork {
            job,
            task: Task::Plan {
                bodies: plan_bodies,
                mates,
            },
        }) {
            return Err(
                "The background geometry worker could not start the weld clash review.".into(),
            );
        }
        self.clear_weld_clash_location();
        self.weld_clash.job = Some(ReviewJob {
            revision: self.weld_clash_revision(),
            report: WeldClashReport {
                job,
                phase: WeldClashPhase::Planning,
                stage: self.weldment_state().view,
                joints,
                candidate_pairs: 0,
                exact_checked_pairs: 0,
                skipped_pairs: 0,
                volume_tolerance_mm3: VOLUME_EPSILON,
                findings,
                message: None,
            },
            bodies,
            pairs: VecDeque::new(),
        });
        Ok(job)
    }

    pub fn weld_clash_report(&self) -> Option<&WeldClashReport> {
        self.weld_clash.job.as_ref().map(|job| &job.report)
    }

    /// A completed review still matches the applied fabrication geometry,
    /// including edits made in the current frame before the next pump.
    pub fn current_weld_clash_report(&self) -> Option<&WeldClashReport> {
        self.weld_clash.job.as_ref().filter(|job| {
            job.report.phase == WeldClashPhase::Complete && self.weld_clash_is_current(job)
        }).map(|job| &job.report)
    }

    fn weld_clash_is_current(&self, job: &ReviewJob) -> bool {
        !self.run_pending() && self.expression_preview.is_none() && self.illustration_snapshot.is_none()
            && job.revision == self.weld_clash_revision()
    }

    pub fn cancel_weld_clash(&mut self, id: u64) -> Result<(), String> {
        self.refresh_weld_clash();
        let Some(job) = self
            .weld_clash
            .job
            .as_mut()
            .filter(|job| job.report.job == id)
        else {
            return Err(format!("No weld clash review {id} in this document."));
        };
        if job.report.phase.running() {
            job.report.phase = WeldClashPhase::Cancelled;
            job.pairs = VecDeque::new();
            job.report.message = Some("Review cancelled. Any findings shown are partial.".into());
            self.clear_weld_clash_witness();
        }
        Ok(())
    }

    pub fn refresh_weld_clash(&mut self) {
        let invalid = self.weld_clash.job.as_ref().is_some_and(|job| {
            job.report.phase != WeldClashPhase::Stale && !self.weld_clash_is_current(job)
        });
        if invalid {
            self.invalidate_weld_clash();
        } else if self
            .weld_clash
            .located_bodies
            .as_ref()
            .is_some_and(|names| !self.weld_clash_selection_matches(names))
        {
            self.weld_clash.located_bodies = None;
            self.clear_weld_clash_witness();
        }
    }

    pub(super) fn invalidate_weld_clash(&mut self) {
        if let Some(job) = self.weld_clash.job.as_mut() {
            job.report.phase = WeldClashPhase::Stale;
            job.report.findings.clear();
            job.report.message = Some("The model changed. Run the weld clash review again.".into());
            job.pairs = VecDeque::new();
            job.bodies.clear();
        }
        self.clear_weld_clash_location();
    }

    pub(super) fn pump_weld_clash(&mut self) {
        self.refresh_weld_clash();
        while let Some(reply) = self.runner.poll_weld_clash() {
            let Some(job) = self
                .weld_clash
                .job
                .as_mut()
                .filter(|job| job.report.job == reply.job && job.report.phase.running())
            else {
                continue;
            };
            match reply.result {
                WorkResult::Planned {
                    pairs,
                    skipped,
                    unavailable,
                } => {
                    job.report.candidate_pairs = pairs.len();
                    job.report.skipped_pairs = skipped;
                    job.pairs = pairs.into();
                    for i in unavailable {
                        let (body, _) = &job.bodies[i];
                        job.report.findings.push(WeldClashFinding::input(
                            WeldClashKind::MissingGeometry,
                            body.weld.clone().into_iter().collect(),
                            vec![body.clone()],
                            format!("{}: exact solid geometry is unavailable.", body.body),
                        ));
                    }
                    job.report.phase = WeldClashPhase::Checking;
                }
                WorkResult::Checked { count, findings } => {
                    job.report.exact_checked_pairs += count;
                    for finding in findings {
                        job.record_pair(finding);
                    }
                }
            }
            if job.pairs.is_empty() {
                job.report.phase = WeldClashPhase::Complete;
                continue;
            }
            let pairs = (0..PAIRS_PER_BATCH)
                .filter_map(|_| job.pairs.pop_front())
                .map(|operands| CheckPair {
                    handles: operands.map(|i| job.bodies[i].1),
                    operands,
                })
                .collect();
            if !self.runner.submit_weld_clash(WeldClashWork {
                job: reply.job,
                task: Task::Check(pairs),
            }) {
                job.report.phase = WeldClashPhase::Failed;
                job.report.message =
                    Some("The geometry worker stopped accepting clash checks.".into());
                job.pairs = VecDeque::new();
            }
        }
    }

    pub fn locate_weld_clash(&mut self, id: u64, row: usize) -> bool {
        self.refresh_weld_clash();
        let Some(finding) = self
            .weld_clash_report()
            .filter(|report| report.job == id && report.phase == WeldClashPhase::Complete)
            .and_then(|report| report.findings.get(row))
            .filter(|f| !f.operands.is_empty())
        else {
            return false;
        };
        let operands = finding
            .operands
            .iter()
            .map(|body| body.body.clone())
            .collect::<Vec<_>>();
        let witness = finding.witness_mm;
        self.set_selection(&operands, &[], &[], &[]);
        let mut bounds = crate::camera::Aabb::empty();
        for name in &operands {
            if let Some(body) = self.scene.solid(name) {
                bounds.union(&body.bbox);
            }
        }
        if !bounds.is_empty() {
            self.camera.zoom_to_fit(&bounds, 1.25);
            self.dirty = true;
        }
        self.clear_weld_clash_witness();
        self.weld_clash.located_bodies = Some(operands);
        if let Some(point) = witness {
            let overlay = serde_json::json!({"groups":[{"name":WITNESS_GROUP,
                "points":{"positions":point, "colors":[1.0, 0.18, 0.08], "size":10.0}}]});
            self.weld_clash.witness_visible = self.set_overlay_json(&overlay.to_string()).is_ok();
        }
        true
    }

    fn weld_clash_selection_matches(&self, names: &[String]) -> bool {
        self.emphasis.selected_solids.iter().eq(names)
            && self.emphasis.selected_faces.is_empty()
            && self.emphasis.selected_edges.is_empty()
            && self.emphasis.selected_datums.is_empty()
            && self.emphasis.selected_vertices.is_empty()
    }

    fn clear_weld_clash_location(&mut self) {
        if self
            .weld_clash
            .located_bodies
            .take()
            .is_some_and(|names| self.weld_clash_selection_matches(&names))
        {
            self.set_selection(&[], &[], &[], &[]);
        }
        self.clear_weld_clash_witness();
    }

    pub fn clear_weld_clash_witness(&mut self) {
        if std::mem::take(&mut self.weld_clash.witness_visible) {
            let overlay = serde_json::json!({"groups":[{"name":WITNESS_GROUP}]});
            let _ = self.set_overlay_json(&overlay.to_string());
        }
    }
}

impl ReviewJob {
    fn record_pair(&mut self, pair: PairFinding) {
        let operands = pair
            .operands
            .into_iter()
            .map(|i| self.bodies[i].0.clone())
            .collect::<Vec<_>>();
        let welds = operands.iter().filter_map(|b| b.weld.clone()).collect();
        let a = &operands[0].body;
        let b = &operands[1].body;
        let (kind, message, volume_mm3, witness_mm) = match pair.result {
            PairResult::Overlap { volume, witness } => (
                WeldClashKind::Overlap,
                format!("{a} overlaps {b}."),
                Some(volume),
                witness,
            ),
            PairResult::Touching => (
                WeldClashKind::Touching,
                format!("{a} touches {b} within the volume tolerance."),
                None,
                None,
            ),
            PairResult::Unverified(reason) => (
                WeldClashKind::Unverified,
                format!("Could not verify {a} against {b}: {reason}"),
                None,
                None,
            ),
        };
        self.report.findings.push(WeldClashFinding {
            kind,
            welds,
            operands,
            message,
            volume_mm3,
            witness_mm,
        });
    }
}
