//! Authored assembly weld jobs and their offline review in one setup frame.
use super::{cam_document, edit_cam_document, weld, CamDocument};
use crate::document::cam::{GrooveOpening, WeldPath};
use crate::ui_kit;
use crate::panels::{cam_sim::snapshot_of_solids, procedures::Plan, weld_inspections::fingerprint, weld_qualification};
use brep_cam::model::{Point3, RigidTransform};
use brep_cam::post::weld::Event;
use brep_cam::weld::{layers::{PipeLayers, Technique}, sequence::{Strategy, WorkpieceMotion, WorkpieceReview}, transfer::tip_contacts, Pose};
use brep_render::engine_state::{part_mass::WeldStockData, EngineState};
use brep_render::sheets::project::{WeldTravelerDrawing, WeldTravelerRow};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};

#[path = "cam_weld_job_machine.rs"]
pub(crate) mod machine;
#[path = "cam_weld_job_multi.rs"]
pub(super) mod multi;
#[path = "cam_weld_job_position.rs"]
mod position;
#[path = "cam_weld_job_estimate.rs"]
pub(super) mod estimate;
#[path = "cam_weld_job_quality.rs"]
pub(crate) mod quality;
#[path = "cam_weld_job_tacks.rs"]
mod tacks;
#[path = "cam_weld_job_rotary.rs"]
mod rotary;

const VERSION: u32 = 1;
pub(super) const UNVERIFIED: &str = "Offline review. Machine reach and full-torch clearance unverified.";

fn job_notice(rotating: bool) -> &'static str {
    if rotating {
        "Offline review. Machine reach, rotary-axis limits, full-torch clearance and moving-stock clearance unverified."
    } else {
        UNVERIFIED
    }
}

#[derive(Clone, Debug, Default, Deserialize, PartialEq, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(default, deny_unknown_fields, rename_all = "camelCase")]
pub struct TorchSettings {
    pub work_deg: f64,
    pub travel_deg: f64,
    pub ctwd: f64,
    /// Explicit review rate in mm/s when the procedure supplies no rate.
    pub speed: Option<f64>,
    pub clearance: f64,
    pub reverse: bool,
    pub technique: Option<Technique>,
    pub strategy: Option<Strategy>,
    pub run_order: String,
    pub locked: String,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(default, deny_unknown_fields, rename_all = "camelCase")]
pub struct JobSettings {
    pub torch: TorchSettings,
    /// Complete torch settings for an individual weld feature ID.
    pub overrides: BTreeMap<String, TorchSettings>,
    /// Radius around the tip for screening against the model tessellation.
    pub tip_clearance_mm: f64,
    /// Optional planned process-off tip travel rate in mm/min.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub transfer_rate_mm_min: Option<f64>,
    /// Map each modeled tack ID to the final fitted fillet it prepares.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub tack_for: BTreeMap<String, String>,
    /// Welds planned with the torch held at the crown and the pipe rotating.
    #[serde(default, skip_serializing_if = "BTreeSet::is_empty")]
    pub rotated_pipes: BTreeSet<String>,
    /// Complete seam order for each shared rotary setup that overrides fabrication order.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub rotary_seam_order: BTreeMap<String, Vec<String>>,
}

impl Default for JobSettings {
    fn default() -> Self {
        Self { torch: TorchSettings::default(), overrides: BTreeMap::new(), tip_clearance_mm: 1.0,
            transfer_rate_mm_min: None, tack_for: BTreeMap::new(), rotated_pipes: BTreeSet::new(),
            rotary_seam_order: BTreeMap::new() }
    }
}

impl JobSettings {
    fn weld_inputs(&self) -> impl Iterator<Item = &String> {
        self.overrides.keys().chain(self.rotated_pipes.iter())
    }
}

#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct Binding {
    weld: String,
    procedure: String,
    procedure_fingerprint: String,
    source_fingerprint: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    qualification: Option<weld_qualification::Binding>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    tack_for: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    groove_pass: Option<GroovePass>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pipe_motion: Option<WorkpieceMotion>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pipe_layer_count: Option<usize>,
}

impl Binding {
    fn feature_id(&self) -> &str {
        self.groove_pass.as_ref().map_or(&self.weld, |pass| &pass.feature)
    }
}

/// Identity of a deposit within a solved double groove. The job row key
/// is the deposit's resident bead name, and the feature owns its procedure.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct GroovePass {
    feature: String,
    side: GrooveOpening,
}

impl GroovePass {
    fn label(&self) -> &'static str {
        match self.side {
            GrooveOpening::OpeningFace => "Opening face",
            GrooveOpening::OppositeFace => "Opposite face",
        }
    }

    fn precedes(&self, next: &Self) -> bool {
        self.feature == next.feature && self.side == GrooveOpening::OpeningFace
            && next.side == GrooveOpening::OppositeFace
    }
}

fn weld_label(weld: &str, pass: Option<&GroovePass>) -> String {
    pass.map_or_else(|| weld.to_owned(), |pass| format!("{weld} · {}", pass.label()))
}

fn process_off_refixture(first: Option<&GroovePass>, second: Option<&GroovePass>, includes_pipe: bool) -> bool {
    includes_pipe || first.zip(second).is_some_and(|(first, second)| first.precedes(second))
}

#[derive(Debug, Deserialize, PartialEq, Serialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct SavedJob {
    version: u32,
    settings: JobSettings,
    frame: RigidTransform,
    bindings: Vec<Binding>,
    transfer_fingerprint: String,
}

fn load(doc: &CamDocument, setup: &str) -> Result<Option<SavedJob>, String> {
    let Some(entry) = doc.weld_jobs.get(setup) else { return Ok(None) };
    if entry["version"].as_u64() != Some(u64::from(VERSION)) {
        return Err(format!("{setup} has an unsupported assembly weld job version"));
    }
    serde_json::from_value(entry.clone()).map(Some)
        .map_err(|err| format!("{setup} has an invalid assembly weld job: {err}"))
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct Participant {
    solid: String,
    occurrence_path: Option<String>,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct Contact {
    pub part: String,
    pub fraction: f64,
    pub tip: Point3,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct Transfer {
    pub from_weld: String,
    pub to_weld: String,
    from: Pose,
    to: Pose,
    process_on: bool,
    distance_mm: f64,
    contacts: Vec<Contact>,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct Row {
    pub weld: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    groove_pass: Option<GroovePass>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tack_for: Option<String>,
    /// Modeled start and stop on the directed seam, in mm.
    #[serde(skip_serializing_if = "Option::is_none")]
    tack_stations: Option<Vec<[f64; 2]>>,
    participants: Vec<Participant>,
    pub procedure: Option<String>,
    pub expected_procedure: Option<String>,
    pub status: RowStatus,
    pub reason: Option<String>,
    pub speed_mm_sec: Option<f64>,
    pub rate_source: Option<&'static str>,
    deposited_mm: Option<f64>,
    joint_air_mm: Option<f64>,
    pub review_text: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub workpiece: Option<WorkpieceReview>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pipe_layers: Option<PipeLayers>,
    pub incoming: Option<Transfer>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub parked_reindex: Option<rotary::ReindexRequirement>,
    pub qualification: weld_qualification::Assessment,
}

impl Row {
    fn rotates_pipe(&self) -> bool {
        self.workpiece.is_some_and(|workpiece| workpiece.motion == WorkpieceMotion::RotatedPipe)
            || self.pipe_layers.as_ref().is_some_and(|pipe| pipe.motion == WorkpieceMotion::RotatedPipe)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub enum RowStatus { Ready, Refused, Stale }

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub(super) enum JobStatus { Draft, Current, Blocked, Stale }

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct ReviewPacket {
    version: u32,
    setup: String,
    length_unit: &'static str,
    time_unit: &'static str,
    notice: &'static str,
    status: JobStatus,
    pub settings: JobSettings,
    pub rows: Vec<Row>,
    pub issues: Vec<String>,
    /// Requested parts for which the preview could not read a tessellation.
    pub unchecked_parts: Vec<String>,
    pub deposited_mm: f64,
    pub joint_air_mm: f64,
    pub transfer_mm: f64,
    pub preview_fingerprint: Option<String>,
}

struct Motion {
    review: weld::WeldReview,
    approach: Pose,
    retract: Pose,
    directions: position::WeldDirections,
}

pub(super) struct ResolvedJob {
    pub(super) packet: ReviewPacket,
    motions: Vec<Option<Motion>>,
    to_model: Option<RigidTransform>,
    save: Option<SavedJob>,
}

fn token(procedure: &str) -> String {
    // The existing per-weld text accepts a single token. Preserve the exact
    // procedure key on the job row and escape bytes only in the nested text.
    use std::fmt::Write;
    let mut text = String::new();
    for byte in procedure.bytes() {
        if byte.is_ascii_alphanumeric() || b"-_.@".contains(&byte) {
            text.push(char::from(byte));
        } else {
            write!(text, "%{byte:02X}").expect("writing to a string");
        }
    }
    text
}

fn plan_row(
    state: &EngineState,
    setup: &str,
    frame: &RigidTransform,
    plan: &Plan,
    settings: &JobSettings,
    row: &mut Row,
) -> Result<(Binding, Motion), String> {
    let key = row.procedure.as_ref().ok_or("No procedure revision assigned")?;
    let procedure = plan.records.get(key).ok_or("Assigned procedure revision is missing")?;
    if procedure.status.as_deref() != Some("APPROVED") {
        return Err(format!("Procedure {key} is {}, expected APPROVED", procedure.status.as_deref().unwrap_or("unclassified")));
    }
    let torch = settings.overrides.get(&row.weld).unwrap_or(&settings.torch);
    let (speed, rate_source) = match procedure.travel_mm_min {
        Some(rate) => (rate / 60.0, "procedure"),
        None => (torch.speed.ok_or("Enter a review travel rate or assign a procedure revision with a rate")?, "review"),
    };
    row.speed_mm_sec = Some(speed);
    row.rate_source = Some(rate_source);
    let path = WeldPath {
        weld: row.weld.clone(),
        groove_opening: row.groove_pass.as_ref().map(|pass| pass.side),
        pipe_motion: settings.rotated_pipes.contains(&row.weld).then_some(WorkpieceMotion::RotatedPipe),
        procedure: token(key),
        technique: torch.technique,
        strategy: torch.strategy,
        run_order: torch.run_order.clone(),
        locked: torch.locked.clone(),
        reverse: torch.reverse,
        work_deg: torch.work_deg,
        travel_deg: torch.travel_deg,
        ctwd: torch.ctwd,
        speed,
        clearance: torch.clearance,
        ..Default::default()
    };
    let review = if row.tack_for.is_some() {
        let review = weld::review_tack_in_frame(state, setup, &path, frame)?;
        row.tack_stations = Some(state.fitted_tack_runs().iter()
            .filter(|run| run.joint.id == row.weld).map(|run| run.stations).collect());
        review
    } else {
        weld::review_in_frame(state, setup, &path, frame)?
    };
    let sequence = review.sequence().ok_or("Missing ordered weld runs")?;
    let rotated = review.rotated_events()?;
    let rotated_bounds = rotated.as_ref().map(|events| (events.first(), events.last()));
    let (Some(Event::Approach(approach)), Some(Event::Retract(retract))) =
        rotated_bounds.unwrap_or_else(|| (
            sequence.segments.first().and_then(|segment| segment.review.events.first()),
            sequence.segments.last().and_then(|segment| segment.review.events.last()),
        )) else {
        return Err("Missing approach or retract pose".into());
    };
    let (approach, retract) = (*approach, *retract);
    let pipe_layers = review.pipe_layers();
    let directions = position::review(sequence, rotated.as_deref(), pipe_layers)?;
    let (deposited, air) = sequence.distances();
    if !(deposited.is_finite() && air.is_finite()) {
        return Err("Weld travel distance is outside the review range".into());
    }
    let text = review.text()?;
    let source = json!([sequence.fingerprint, row.participants, text]);
    let source = if let Some(pipe) = state.circumferential_groove(&row.weld) {
        json!([source, pipe.wall_thicknesses])
    } else {
        source
    };
    let binding = Binding {
        weld: row.weld.clone(),
        procedure: key.clone(),
        procedure_fingerprint: fingerprint(json!(procedure)),
        source_fingerprint: fingerprint(source),
        qualification: None,
        tack_for: row.tack_for.clone(),
        groove_pass: row.groove_pass.clone(),
        pipe_motion: sequence.workpiece.map(|workpiece| workpiece.motion)
            .or_else(|| pipe_layers.map(|pipe| pipe.motion)),
        pipe_layer_count: pipe_layers.map(|pipe| pipe.passes.len()),
    };
    row.review_text = Some(text);
    row.workpiece = sequence.workpiece;
    row.pipe_layers = pipe_layers.cloned();
    row.deposited_mm = Some(deposited);
    row.joint_air_mm = Some(air);
    Ok((binding, Motion { review, approach, retract, directions }))
}

#[derive(Clone)]
struct JointInput {
    weld: String,
    participants: Vec<Participant>,
    kind: Option<String>,
    seams: BTreeSet<String>,
    tack_for: Option<String>,
    tack_issue: Option<String>,
    groove_pass: Option<GroovePass>,
}

struct JobInputs {
    plan: Plan,
    qualification: weld_qualification::Book,
    support_pairs: BTreeMap<String, BTreeSet<[String; 2]>>,
    base_stock: BTreeMap<String, WeldStockData>,
    bead_names: BTreeSet<String>,
    issues: Vec<String>,
}

fn job_inputs(state: &EngineState, settings: &JobSettings) -> Result<(JobInputs, Vec<JointInput>), String> {
    let plan = Plan::load_for_job(state)?;
    let qualification = weld_qualification::Book::load(state)?;
    let joints = state.weld_joint_rows();
    let mut support_pairs = BTreeMap::<String, BTreeSet<[String; 2]>>::new();
    let tacks = state.fitted_tack_runs().iter().filter(|run| settings.tack_for.contains_key(&run.joint.id));
    for run in state.fitted_fillet_runs().iter().chain(tacks) {
        let mut pair = run.joint.solids.clone();
        pair.sort();
        support_pairs.entry(run.joint.id.clone()).or_default().insert(pair);
    }
    for joint in &joints {
        if let Some(mut pair) = state.circumferential_groove(&joint.id).map(|groove| groove.solids.clone())
            .or_else(|| state.groove_fill(&joint.id).map(|fill| fill.solids.clone()))
            .or_else(|| state.double_groove_fill(&joint.id).map(|pair| pair.opening.solids.clone()))
        {
            pair.sort();
            support_pairs.entry(joint.id.clone()).or_default().insert(pair);
        } else if let [a, b] = joint.participants.as_slice() {
            if a.present && b.present {
                support_pairs.entry(joint.id.clone()).or_insert_with(|| {
                    let mut pair = [a.solid.clone(), b.solid.clone()];
                    pair.sort();
                    BTreeSet::from([pair])
                });
            }
        }
    }
    let base_stock = state.weld_stock_data(
        support_pairs.values().flatten().flatten().map(String::as_str)
            .chain(joints.iter().flat_map(|joint| &joint.participants).map(|part| part.solid.as_str())),
    );
    let mut rows = Vec::new();
    for id in plan.sequence.iter().filter(|id| !joints.iter().any(|joint| &joint.id == *id)) {
        rows.push(JointInput { weld: id.clone(), participants: Vec::new(), kind: None,
            seams: BTreeSet::new(), tack_for: None, tack_issue: None, groove_pass: None });
    }
    let bead_names: BTreeSet<_> = joints.iter().flat_map(|joint| joint.bodies.iter().cloned()).collect();
    for joint in joints {
        let participants = joint.participants.into_iter().map(|p| Participant {
            solid: p.solid, occurrence_path: p.occurrence_path,
        }).collect::<Vec<_>>();
        let seams = joint.references.into_iter().filter(|pick| matches!(pick.kind, Some("EDGE" | "PATH")))
            .map(|pick| pick.name).collect();
        rows.push(JointInput { weld: joint.id, participants, kind: Some(joint.kind),
            seams, tack_for: None, tack_issue: None, groove_pass: None });
    }
    rows.sort_by_key(|row| plan.sequence_index(&row.weld));
    let issues = tacks::prepare(state, &plan, &settings.tack_for, &mut rows);
    Ok((JobInputs { plan, qualification, support_pairs, base_stock, bead_names, issues }, rows))
}

fn review_row(
    state: &EngineState,
    inputs: &JobInputs,
    joint: JointInput,
    setup: Result<(&str, &RigidTransform), String>,
    settings: &JobSettings,
    prior: Option<&Binding>,
    pinned: Option<&Binding>,
) -> (Row, Result<(Binding, Motion), String>) {
    let JointInput { weld, participants, kind, tack_for, tack_issue, groove_pass, .. } = joint;
    let feature = groove_pass.as_ref().map_or(weld.as_str(), |pass| pass.feature.as_str());
    let empty_pairs = BTreeSet::new();
    let procedure = inputs.plan.assignments.get(feature).cloned();
    let record = inputs.qualification.current(procedure.as_deref());
    let pipe = state.circumferential_groove(feature);
    let pipe_refusal = (settings.rotated_pipes.contains(&weld) && pipe.is_none()).then(|| {
        let reason = state.weld_path_limit(feature).unwrap_or("Rotated pipe needs a verified circumferential V bead");
        format!("{weld}: {reason}")
    });
    let family = kind.as_deref().and_then(|kind| inputs.qualification.family(state, feature, kind))
        .or_else(|| {
            if tack_issue.is_some() { return None; }
            inputs.qualification.family(state, tack_for.as_deref()?, "WELD")
        });
    let (assessment, mut qualification_binding) = weld_qualification::assess(
        family,
        record,
        pinned.and_then(|b| b.qualification.as_ref()),
        inputs.support_pairs.get(feature).unwrap_or(&empty_pairs),
        &participants.iter().map(|p| p.solid.as_str()).collect::<Vec<_>>(),
        &inputs.base_stock,
        pipe,
    );
    let mut row = Row {
        weld, groove_pass, participants, procedure, expected_procedure: prior.map(|b| b.procedure.clone()),
        tack_for, tack_stations: None,
        status: RowStatus::Ready, reason: None, speed_mm_sec: None, rate_source: None,
        deposited_mm: None, joint_air_mm: None, review_text: None, workpiece: None, pipe_layers: None, incoming: None,
        parked_reindex: None,
        qualification: assessment,
    };
    let plotted = if let Some(reason) = tack_issue {
        Err(reason)
    } else if kind.as_deref() == Some("WELD.TACK") && row.tack_for.is_none() {
        Err("Select the final fillet this tack prepares in the job settings".into())
    } else if kind.is_none() {
        Err("Scheduled weld is missing".into())
    } else if let Some(reason) = pipe_refusal {
        Err(reason)
    } else if let Some(reason) = record.zip(pipe).and_then(|(record, pipe)| record.pipe_wall_refusal(pipe)) {
        Err(reason)
    } else {
        setup.and_then(|(setup, frame)| plan_row(state, setup, frame, &inputs.plan, settings, &mut row))
    };
    let position = plotted.as_ref().ok().map_or_else(weld_qualification::PositionReview::default,
        |(_, motion)| motion.directions.position.clone());
    row.qualification.assess_position(position, record, qualification_binding.as_mut(), pipe.is_some());
    let plotted = plotted.map(|(mut binding, motion)| {
        binding.qualification = qualification_binding;
        (binding, motion)
    });
    (row, plotted)
}

fn clear_stale_motion(row: &mut Row) {
    row.status = RowStatus::Stale;
    row.review_text = None;
    row.workpiece = None;
    row.pipe_layers = None;
    row.deposited_mm = None;
    row.joint_air_mm = None;
    row.tack_stations = None;
    row.parked_reindex = None;
}

type IndexedStock<'a> = (&'a rotary::SharedSetup, brep_cam::weld::sequence::PipeRotation);

struct TransferScreen {
    rotation: Option<brep_cam::weld::sequence::PipeRotation>,
    mesh: Option<brep_cam::MeshSnapshot>,
    unchecked: Vec<String>,
}

fn transfer_screen<'a>(
    cache: &'a mut Option<TransferScreen>, state: &EngineState, setup: &brep_cam::Setup,
    bead_names: &BTreeSet<String>, shared: Option<IndexedStock<'_>>, to_model: &RigidTransform,
) -> &'a TransferScreen {
    let rotation = shared.map(|(_, rotation)| rotation);
    let matches = cache.as_ref().is_some_and(|screen| match (screen.rotation, rotation) {
        (None, None) => true,
        (Some(old), Some(next)) => old.clock_change_to(next).abs() <= brep_cam::weld::sequence::CROWN_CLOCK_TOLERANCE_DEG,
        _ => false,
    });
    if !matches {
        let (mesh, unchecked) = transfer_mesh(state, setup, bead_names, shared, to_model);
        *cache = Some(TransferScreen { rotation, mesh, unchecked });
    }
    cache.as_ref().expect("transfer screen loaded")
}

fn transfer_mesh(
    state: &EngineState, setup: &brep_cam::model::Setup, bead_names: &BTreeSet<String>,
    shared: Option<IndexedStock<'_>>, to_model: &RigidTransform,
) -> (Option<brep_cam::MeshSnapshot>, Vec<String>) {
    let mut names: BTreeSet<_> = state.scene.solids().iter()
        .filter(|solid| !solid.is_sketch && !bead_names.contains(&solid.name))
        .map(|solid| solid.name.clone())
        .chain(setup.targets.iter().chain(&setup.protected).map(|target| target.solid.to_string()))
        .collect();
    if let Some((group, _)) = shared {
        names.extend(group.stock.iter().cloned());
        names.extend(setup.positioner_fixtures.iter().map(|target| target.solid.to_string()));
    }
    let names: Vec<_> = names.into_iter().collect();
    let mesh = snapshot_of_solids(state, &names, brep_cam::Tolerance::default()).and_then(|source| {
        let Some((group, rotation)) = shared else { return Some(source); };
        let pose = rotary::model_index(rotation, to_model)?;
        let carried = |name: &str| group.stock.contains(name)
            || setup.positioner_fixtures.iter().any(|fixture| fixture.solid.as_str() == name);
        let mut mesh = brep_cam::MeshSnapshot::builder(brep_cam::Tolerance::default());
        for face in &source.faces {
            mesh.add_face(face.clone());
        }
        for triangle in &source.triangles {
            let points = triangle.vertices();
            let [a, b, c] = if carried(&source.faces[triangle.face as usize].solid) {
                points.map(|point| pose.apply_point(point))
            } else {
                points
            };
            mesh.add_triangle(triangle.face, a, b, c).ok()?;
        }
        Some(mesh.finish())
    });
    let checked: BTreeSet<_> = mesh.iter().flat_map(|mesh| mesh.triangles.iter()
        .map(|triangle| mesh.faces[triangle.face as usize].solid.as_str())).collect();
    let unchecked = names.into_iter().filter(|name| !checked.contains(name.as_str())).collect();
    (mesh, unchecked)
}

fn reviewed_transfer(
    from: (&Row, &Motion), to: (&Row, &Motion), to_model: &RigidTransform,
    mesh: Option<&brep_cam::MeshSnapshot>, clearance_mm: f64,
) -> Transfer {
    let (from_row, from_motion) = from;
    let (to_row, to_motion) = to;
    let from = from_motion.retract;
    let to = to_motion.approach;
    let contacts = mesh.map(|mesh| tip_contacts(
        mesh, to_model.apply_point(from.tip), to_model.apply_point(to.tip), clearance_mm,
    )).unwrap_or_default().into_iter().map(|(part, fraction)| Contact {
        part, fraction, tip: from.tip.lerp(to.tip, fraction),
    }).collect();
    Transfer {
        from_weld: from_row.weld.clone(), to_weld: to_row.weld.clone(),
        from, to, process_on: false, distance_mm: from.tip.distance(to.tip), contacts,
    }
}

fn transfer_fingerprint<'a>(unchecked: &impl Serialize, rows: impl Iterator<Item = &'a Row>) -> String {
    let transitions = rows.map(|row| {
        row.parked_reindex.as_ref().map_or_else(|| json!(row.incoming), |reindex| json!(reindex))
    }).collect::<Vec<_>>();
    fingerprint(json!([unchecked, transitions]))
}

fn resolve(
    state: &EngineState,
    doc: &CamDocument,
    setup: &str,
    draft: Option<JobSettings>,
) -> Result<ResolvedJob, String> {
    state.body_readable()?;
    let setup_record = doc.setup(setup).ok_or("Select a CAM setup")?;
    let saved = load(doc, setup)?;
    let check_saved = draft.is_none();
    let settings = draft.or_else(|| saved.as_ref().map(|job| job.settings.clone())).unwrap_or_default();
    estimate::validate_transfer_rate(settings.transfer_rate_mm_min)?;
    if !settings.tip_clearance_mm.is_finite() || settings.tip_clearance_mm < 0.0 {
        return Err("Tip clearance must be finite and nonnegative".into());
    }
    if state.run_pending() || state.expression_preview().is_some() {
        return Err("Finish rebuilding and close any expression preview before reviewing the assembly job".into());
    }

    let (inputs, mut rows) = job_inputs(state, &settings)?;
    let expected = saved.as_ref().map(|job| job.bindings.iter()
        .map(|binding| (binding.weld.as_str(), binding)).collect::<BTreeMap<_, _>>()).unwrap_or_default();
    let mut issues = inputs.issues.clone();
    let seam_order = rotary::apply_seam_order(&mut rows, &settings, |_| Some(setup));
    let valid_order = seam_order.is_ok();
    issues.extend(seam_order.err());
    if rows.is_empty() {
        issues.push("No welds in the fabrication order".into());
    }
    let missing_settings: BTreeSet<_> = settings.weld_inputs().filter(|key| !rows.iter().any(|row| &row.weld == *key)).collect();
    for weld in &missing_settings {
        issues.push(format!("{weld} has saved job settings and is missing from the fabrication order"));
    }
    let frame = weld::resolved_frame(state, doc, setup);
    let mut order_changed = false;
    if let Some(job) = saved.as_ref().filter(|_| check_saved) {
        order_changed = !valid_order || !rows.iter().map(|row| &row.weld).eq(job.bindings.iter().map(|binding| &binding.weld));
        if order_changed {
            issues.push("Weld order changed. Review the current order before saving again.".into());
            for binding in &job.bindings {
                if !rows.iter().any(|row| row.weld == binding.weld) {
                    issues.push(format!("{} is missing from the fabrication order", binding.weld));
                }
            }
        }
        if frame.as_ref() != Ok(&job.frame) {
            issues.push("The setup frame changed or could not be resolved".into());
            order_changed = true;
        }
    }

    let mut bindings = Vec::new();
    let mut motions = Vec::new();
    let mut result_rows = Vec::new();
    for joint in rows {
        let prior = expected.get(joint.weld.as_str()).copied();
        let setup_frame = frame.as_ref().map(|frame| (setup, frame)).map_err(Clone::clone);
        let (mut row, plotted) = review_row(
            state, &inputs, joint, setup_frame, &settings, prior, prior.filter(|_| check_saved),
        );
        let mut motion = match plotted {
            Ok((binding, motion)) => {
                if check_saved && saved.is_some() && prior != Some(&binding) {
                    row.reason = Some(if prior.and_then(|b| b.qualification.as_ref()) != binding.qualification.as_ref() {
                        "Qualification evidence or checked joint facts changed"
                    } else {
                        "Solved geometry, procedure record or motion settings changed"
                    }.into());
                }
                bindings.push(binding);
                Some(motion)
            }
            Err(why) => {
                row.reason = Some(why);
                row.status = RowStatus::Refused;
                None
            }
        };
        if check_saved && saved.is_some() {
            if row.expected_procedure != row.procedure {
                let expected = row.expected_procedure.as_deref().unwrap_or("unassigned");
                let observed = row.procedure.as_deref().unwrap_or("unassigned");
                row.reason = Some(format!("Procedure assignment changed. Expected {expected}, observed {observed}"));
            }
            if order_changed || row.reason.is_some() {
                row.reason.get_or_insert_with(|| "Review the changed fabrication order or frame".into());
                clear_stale_motion(&mut row);
                motion = None;
            }
        }
        motions.push(motion.filter(|_| valid_order));
        result_rows.push(row);
    }

    let shared = match rotary::shared_setup(
        state, setup_record, &result_rows.iter().enumerate().collect::<Vec<_>>(), &settings,
    ) {
        Ok(shared) => shared,
        Err(reason) => {
            for (row, motion) in result_rows.iter_mut().zip(&mut motions) {
                if settings.rotated_pipes.contains(&row.weld) {
                    rotary::refuse(row, motion, &reason, check_saved && saved.is_some());
                }
            }
            None
        }
    };
    let mut unchecked_parts = BTreeSet::new();
    let to_model = frame.as_ref().ok().map(RigidTransform::inverse);
    if let Some(to_model) = to_model.as_ref() {
        let mut cache = None;
        let mut empty = false;
        for (i, pair) in motions.windows(2).enumerate() {
            let [Some(from), Some(to)] = pair else { continue };
            let [previous, next] = &mut result_rows[i..i + 2] else { continue };
            let indexed = shared.as_ref().zip(rotary::rotation(previous));
            if indexed.is_some() {
                next.parked_reindex = rotary::ReindexRequirement::between(previous, next);
                if next.parked_reindex.is_some() {
                    continue;
                }
            }
            let screen = transfer_screen(&mut cache, state, setup_record, &inputs.bead_names, indexed, to_model);
            empty |= screen.mesh.as_ref().is_none_or(|mesh| mesh.triangles.is_empty()) && screen.unchecked.is_empty();
            unchecked_parts.extend(screen.unchecked.iter().cloned());
            next.incoming = Some(reviewed_transfer(
                (previous, from), (next, to), to_model, screen.mesh.as_ref(), settings.tip_clearance_mm,
            ));
        }
        if empty {
            issues.push("No model solids available for transfer screening".into());
        }
    }

    let unchecked_parts: Vec<_> = unchecked_parts.into_iter().collect();
    let transfer_fingerprint = transfer_fingerprint(&unchecked_parts, result_rows.iter());
    let mut stale = order_changed || result_rows.iter().any(|row| row.status == RowStatus::Stale);
    if let Some(job) = saved.as_ref().filter(|_| check_saved && !stale) {
        if job.transfer_fingerprint != transfer_fingerprint {
            stale = true;
            issues.push("Between-joint transfer warnings changed. Review the current results before saving again.".into());
        }
    }
    let complete = valid_order && !stale && !result_rows.is_empty()
        && result_rows.iter().all(|row| row.status == RowStatus::Ready)
        && missing_settings.is_empty();
    let save = frame.ok().filter(|_| complete).map(|frame| SavedJob {
        version: VERSION, settings: settings.clone(), frame, bindings, transfer_fingerprint,
    });
    let packet = ReviewPacket {
        version: VERSION, setup: setup.into(), length_unit: "mm", time_unit: "s",
        notice: job_notice(!settings.rotated_pipes.is_empty()),
        status: if stale { JobStatus::Stale } else if !complete { JobStatus::Blocked }
            else if check_saved && saved.is_some() { JobStatus::Current } else { JobStatus::Draft },
        settings,
        issues,
        unchecked_parts,
        deposited_mm: result_rows.iter().filter_map(|row| row.deposited_mm).sum(),
        joint_air_mm: result_rows.iter().filter_map(|row| row.joint_air_mm).sum(),
        transfer_mm: result_rows.iter().filter_map(|row| row.incoming.as_ref()).fold(0.0, |total, link| total + link.distance_mm),
        preview_fingerprint: save.as_ref().map(|job| fingerprint(json!(job))),
        rows: result_rows,
    };
    Ok(ResolvedJob { packet, motions, to_model, save })
}

pub fn review_job(state: &EngineState, setup: &str, settings: Option<JobSettings>) -> Result<ReviewPacket, String> {
    Ok(resolve(state, &cam_document(state)?, setup, settings)?.packet)
}

pub(crate) fn drawing_traveler(
    state: &EngineState, job: &str, table: &brep_render::sheets::BomTable,
) -> WeldTravelerDrawing {
    let saved = cam_document(state).and_then(|doc| {
        let review = estimate::saved_review(state, &doc, job)?;
        Ok((doc, review))
    });
    let (doc, mut saved) = match saved {
        Ok(review) => review,
        Err(reason) => return WeldTravelerDrawing {
            title: format!("Weld traveler · UNAVAILABLE · {job}"),
            notes: vec![reason],
            rows: Vec::new(),
            estimate_totals: Vec::new(),
        },
    };
    let current = saved.current;
    let rotating = saved.bindings.iter().any(|(_, binding)| binding.pipe_motion == Some(WorkpieceMotion::RotatedPipe));
    let mut notes = vec![job_notice(rotating).to_owned()];
    let estimate = if table.weld_estimate || table.weld_inspection {
        match estimate::calculate(state, job, &saved) {
            Ok(report) => {
                if table.weld_estimate {
                    notes.push(estimate::NOTICE.to_owned());
                }
                Some(report)
            }
            Err(reason) => {
                if table.weld_estimate {
                    notes.push(format!("Estimate unavailable · {reason}"));
                }
                None
            }
        }
    } else {
        None
    };
    let mut quality_title = String::new();
    let mut inspection = None;
    if table.weld_inspection {
        let target = quality::JobRef::traveler(&doc, job);
        match quality::traveler_report(state, &doc, &target, &saved, estimate.as_ref()) {
            Ok(report) => {
                let label = match report.status {
                    quality::Status::Released => "RELEASED",
                    quality::Status::Stale => "RELEASE STALE",
                    quality::Status::Unconfigured => "INSPECTION NOT CONFIGURED",
                    quality::Status::Held | quality::Status::Ready => "RELEASE HELD",
                };
                quality_title = format!(" · {label}");
                if let Some(release) = report.releases.last() {
                    let label = if report.status == quality::Status::Released { "Release" } else { "Previous release" };
                    notes.push(format!("{label} {} · {} · {}", release.id, release.signature.date, release.signature.reviewer));
                    if let Some(reference) = &release.signature.evidence {
                        notes.push(format!("Release evidence · {reference}"));
                    }
                }
                notes.extend(report.release_changes.iter().cloned());
                inspection = Some(report);
            }
            Err(reason) => {
                quality_title = " · RELEASE UNAVAILABLE".into();
                notes.push(reason);
            }
        }
    }
    let estimate = estimate.filter(|_| table.weld_estimate);
    notes.append(&mut saved.notes);
    let mut refixtures = saved.bindings.windows(2).filter_map(|pair| {
        let [(from, first), (to, second)] = pair else { return None; };
        if from == to { return None; }
        let includes_pipe = first.pipe_motion.is_some() || second.pipe_motion.is_some();
        if !process_off_refixture(first.groove_pass.as_ref(), second.groove_pass.as_ref(), includes_pipe) {
            return None;
        }
        let from_name = doc.setup(from).map_or(from.as_str(), |setup| &setup.name);
        let to_name = doc.setup(to).map_or(to.as_str(), |setup| &setup.name);
        Some((second.weld.clone(), format!("Refixture · {from_name} to {to_name} · Process off")))
    }).collect::<BTreeMap<_, _>>();
    let rows = saved.bindings.into_iter().enumerate().map(|(index, (_, binding))| {
        let mut findings = Vec::new();
        findings.extend(refixtures.remove(&binding.weld));
        if let Some(pass) = &binding.groove_pass {
            findings.push(format!("{} · {}", pass.feature, pass.label()));
        }
        if let Some(final_weld) = &binding.tack_for {
            findings.push(format!("Tack phase · prepares {final_weld}"));
        }
        let evidence = binding.qualification.as_ref().map(|bound| &bound.evidence);
        if let Some(mode) = binding.pipe_motion {
            findings.push(weld::workpiece_motion_label(mode).into());
        }
        if let Some(count) = binding.pipe_layer_count {
            let motion = if binding.pipe_motion == Some(WorkpieceMotion::RotatedPipe) { "rotated-pipe" } else { "fixed-pipe" };
            findings.push(format!("{count} {motion} stringer layers"));
        }
        if let Some(row) = saved.live.remove(&binding.weld) {
            findings.extend(row.reason);
            if let Some(pipe) = row.pipe_layers {
                let first = &pipe.passes[0];
                let last = &pipe.passes[pipe.passes.len() - 1];
                for (number, pass) in [(1, first), (pipe.passes.len(), last)] {
                    findings.push(format!("Layer {number} · radius {:.2} mm · length {:.2} mm", pass.radius_mm, pass.length_mm));
                }
                findings.push(format!("Radius step · {:.2} mm per layer", pipe.passes[1].radius_mm - first.radius_mm));
                if let (Some(start), Some(end)) = (first.rotation, last.rotation) {
                    findings.push(format!("Pipe index {:+.1}° to {:+.1}° · holds during layer links",
                        start.index_deg, end.index_deg + end.sweep_deg));
                    findings.push(format!("First and last layer rates · {:+.1}°/s · {:+.1}°/s",
                        start.rate_deg_sec, end.rate_deg_sec));
                }
            }
            if let Some(rotation) = row.workpiece.and_then(|workpiece| workpiece.rotation) {
                findings.push(weld::pipe_rotation_label(rotation));
            }
            if let Some(basis) = row.qualification.pipe_basis_label() {
                findings.extend(row.qualification.base_stock.iter().map(weld_qualification::BaseStock::label));
                findings.push(basis);
            }
            if let Some(evidence) = evidence.filter(|pinned| row.qualification.evidence.as_ref() == Some(*pinned)) {
                findings.push(format!("Pinned evidence {}", evidence.label()));
            }
            let has_position_scope = !row.qualification.qualified_positions.is_empty();
            if has_position_scope {
                findings.push(format!("Position · {}", row.qualification.position.label()));
            }
            findings.extend(row.qualification.findings.into_iter()
                .filter(|finding| has_position_scope || finding.code != "inclinedPosition")
                .map(|finding| finding.message));
            if let Some(link) = row.incoming {
                findings.extend(link.contacts.into_iter().map(|contact| format!(
                    "Transfer from {} · {} at [{:.2}, {:.2}, {:.2}] mm (setup)",
                    link.from_weld, contact.part, contact.tip.x, contact.tip.y, contact.tip.z,
                )));
            }
            if let Some(reindex) = row.parked_reindex {
                findings.push(reindex.label());
            }
        } else {
            findings.push("Saved weld has no observed review row".into());
            if let Some(evidence) = evidence {
                findings.push(format!("Pinned evidence {}", evidence.label()));
            }
        }
        if let Some(inspection) = &inspection {
            let affects_row = |finding: &quality::Finding| {
                let weld = if finding.kind == quality::FindingKind::Clash { binding.feature_id() } else { &binding.weld };
                finding.welds.iter().any(|id| id == weld)
            };
            if let Some(row) = inspection.rows.iter().find(|row| row.weld == binding.weld) {
                for check in &row.checks {
                    let method = check.method.as_ref().map_or_else(String::new, |method| format!(" · {method}"));
                    findings.push(format!("{} · {}{method}", check.checkpoint.label(), check.status.label()));
                }
            }
            for entry in inspection.findings.iter().filter(|entry| affects_row(entry)) {
                if !findings.contains(&entry.message) {
                    findings.push(entry.message.clone());
                }
            }
            if let Some(release) = inspection.releases.last() {
                let label = if inspection.status == quality::Status::Released { "Waiver" } else { "Previous waiver" };
                for waiver in release.waivers.iter().filter(|waiver| affects_row(&waiver.finding)) {
                    let reason = format!("{label} · {}", waiver.reason);
                    if let Some(index) = findings.iter().position(|text| text == &waiver.finding.message) {
                        findings.insert(index + 1, reason);
                    } else {
                        findings.push(waiver.finding.message.clone());
                        findings.push(reason);
                    }
                }
            }
        }
        WeldTravelerRow {
            weld: binding.weld,
            procedure: binding.procedure,
            status: if current { "Current" } else { "Stale" },
            findings,
            estimate: estimate.as_ref().map_or_else(Vec::new, |report| report.row_lines(index, true)),
            link: None,
        }
    }).collect();
    let status = if current { "CURRENT" } else { "STALE" };
    let estimate_totals = estimate.as_ref().map_or_else(Vec::new, |report| report.total_lines(true));
    WeldTravelerDrawing { title: format!("Weld traveler · {status}{quality_title} · {job}"), notes, rows, estimate_totals }
}

pub fn save_job(
    state: &mut EngineState,
    setup: &str,
    settings: JobSettings,
    preview_fingerprint: &str,
) -> Result<ReviewPacket, String> {
    if let Some(reason) = state.history.locked().or_else(|| state.history.busy()) {
        return Err(reason.into());
    }
    let doc = cam_document(state)?;
    let resolved = resolve(state, &doc, setup, Some(settings))?;
    let Some(job) = resolved.save else {
        let blocked: Vec<_> = resolved.packet.rows.iter().filter_map(|row| {
            row.reason.as_ref().map(|reason| format!("{}: {reason}", row.weld))
        }).chain(resolved.packet.issues).collect();
        return Err(format!("Assembly job is incomplete. {}", blocked.join(". ")));
    };
    if resolved.packet.preview_fingerprint.as_deref() != Some(preview_fingerprint) {
        return Err("Assembly job changed. Review the current preview before saving.".into());
    }
    let value = serde_json::to_value(job).map_err(|err| err.to_string())?;
    if doc.weld_jobs.get(setup) != Some(&value) {
        edit_cam_document(state, None, |doc| {
            doc.weld_jobs.insert(setup.into(), value);
            Ok(())
        })?;
    }
    let mut packet = resolved.packet;
    packet.status = JobStatus::Current;
    for row in &mut packet.rows {
        row.expected_procedure = row.procedure.clone();
        row.qualification.expected_evidence = row.qualification.evidence.clone();
    }
    Ok(packet)
}

pub(super) type InputStamp = (u64, u64, u64, bool, bool);

pub(super) fn input_stamp(state: &EngineState) -> InputStamp {
    (state.history_revision(), state.applied_generation(), brep_render::brep_kernel::parts_library_revision(),
        state.run_pending(), state.expression_preview().is_some())
}

fn edit_pipe_settings(
    ui: &mut eframe::egui::Ui, state: &EngineState, settings: &mut JobSettings, weld: &str,
    prefix: &str, hits: &mut std::collections::HashMap<String, eframe::egui::Rect>,
) {
    use eframe::egui;
    let mut rotated = settings.rotated_pipes.contains(weld);
    if !rotated && state.circumferential_groove(weld).is_none() { return; }
    let key = format!("{prefix}:pipe-motion:{weld}");
    let picker = egui::ComboBox::from_id_salt(&key)
        .selected_text(if rotated { "Rotated pipe" } else { "Fixed pipe" })
        .show_ui(ui, |ui| {
            let fixed = ui.selectable_value(&mut rotated, false, "Fixed pipe");
            hits.insert(format!("{key}:fixed"), fixed.rect);
            let rotate = ui.selectable_value(&mut rotated, true, "Rotated pipe");
            hits.insert(format!("{key}:rotated"), rotate.rect);
        });
    let visible = picker.response.rect.intersect(ui.clip_rect());
    if visible.is_positive() { hits.insert(key, visible); }
    if rotated {
        settings.rotated_pipes.insert(weld.into());
    } else {
        settings.rotated_pipes.remove(weld);
    }
    if state.circumferential_groove(weld).is_none() { return; }
    let mut torch = settings.overrides.get(weld).unwrap_or(&settings.torch).clone();
    let prior = torch.technique.unwrap_or_default();
    let mut technique = prior;
    ui.push_id((prefix, weld), |ui| {
        ui.horizontal(|ui| {
            ui.label("Groove layers");
            let input = ui.add(egui::DragValue::new(&mut technique.layers).range(0..=128));
            let visible = input.rect.intersect(ui.clip_rect());
            if visible.is_positive() { hits.insert(format!("{prefix}:pipe-layer-count:{weld}"), visible); }
        });
        if technique.layers > 1 || technique.height != 0.0 || technique.lateral != 0.0 {
            drag(ui, "Height offset (mm)", &mut technique.height);
            drag(ui, "Axial offset (mm)", &mut technique.lateral);
        }
    });
    if technique != prior {
        torch.technique = (technique != Technique::default()).then_some(technique);
        settings.overrides.insert(weld.into(), torch);
    }
}

pub(super) struct JobPanel {
    pub(super) setup: String,
    draft: Option<JobSettings>,
    cache: Option<Result<ResolvedJob, String>>,
    stamp: Option<InputStamp>,
    estimate: estimate::Pane,
    quality: quality::ui::Pane,
    selected: Option<String>,
    station: usize,
}

impl JobPanel {
    pub(super) fn new(setup: String) -> Self {
        Self { setup, draft: None, cache: None, stamp: None, estimate: estimate::Pane::default(), quality: quality::ui::Pane::default(), selected: None, station: 0 }
    }

    pub(super) fn is_stale(&self, state: &EngineState) -> bool {
        self.stamp != Some(input_stamp(state))
    }

    pub(super) fn show(
        &mut self, ui: &mut eframe::egui::Ui, state: &mut EngineState, doc: &CamDocument,
        hits: &mut std::collections::HashMap<String, eframe::egui::Rect>,
        saves: &mut Vec<crate::panels::file::SaveRequest>,
        machine_check: &mut machine::Runtime, machine_pane: &mut machine::ui::Pane,
    ) -> (bool, Option<Value>) {
        use eframe::egui;
        let close = ui.button("Close assembly weld job");
        hits.insert("cam:weld-job:close".into(), close.rect);
        if close.clicked() || ui.input(|i| i.key_pressed(egui::Key::Escape)) {
            return (true, None);
        }
        ui.heading("Assembly weld job");
        ui.label(&self.setup);

        let stamp = input_stamp(state);
        if self.stamp != Some(stamp) || self.cache.is_none() {
            self.cache = Some(resolve(state, doc, &self.setup, self.draft.clone()));
            self.stamp = Some(stamp);
        }
        let result = self.cache.as_ref().expect("cache was filled above");
        let resolved = match result {
            Ok(resolved) => resolved,
            Err(reason) => {
                ui.label(reason);
                return (false, None);
            }
        };
        let packet = &resolved.packet;
        ui.label(packet.notice);
        let mut edited = None;
        if let Some(draft) = &self.draft {
            let mut settings = draft.clone();
            tacks::edit(ui, state, &mut settings.tack_for, "cam:weld-job", hits);
            rotary::edit_seam_order(ui, doc, &mut settings,
                packet.rows.iter().map(|row| (self.setup.as_str(), row.weld.as_str())),
                "cam:weld-job", hits);
            ui.collapsing("Torch settings", |ui| {
                edit_torch(ui, &mut settings.torch);
                estimate::edit_transfer_rate(ui, &mut settings.transfer_rate_mm_min);
                ui.horizontal(|ui| {
                    ui.label("Tip clearance (mm)");
                    ui.add(egui::DragValue::new(&mut settings.tip_clearance_mm).range(0.0..=f64::MAX).speed(0.1));
                });
                if let Some(id) = self.selected.as_deref() {
                    let mut has_override = settings.overrides.contains_key(id);
                    if ui.checkbox(&mut has_override, format!("Override settings for {id}")).changed() {
                        if has_override {
                            settings.overrides.insert(id.into(), settings.torch.clone());
                        } else {
                            settings.overrides.remove(id);
                        }
                    }
                    if let Some(torch) = settings.overrides.get_mut(id) {
                        edit_torch(ui, torch);
                    }
                }
                let missing: BTreeSet<_> = draft.weld_inputs().filter(|id| !packet.rows.iter().any(|row| &row.weld == *id)).collect();
                for id in missing {
                    if ui.button(format!("Remove settings for missing weld {id}")).clicked() {
                        settings.overrides.remove(id);
                        settings.rotated_pipes.remove(id);
                    }
                }
            });
            if &settings != draft {
                edited = Some(settings);
            }
        } else {
            let edit = ui.button("Review current inputs");
            hits.insert("cam:weld-job:review".into(), edit.rect);
            if edit.clicked() {
                edited = Some(packet.settings.clone());
            }
        }
        if let Some(settings) = edited {
            self.draft = Some(settings);
            self.cache = None;
            return (false, None);
        }

        for issue in &packet.issues {
            ui.label(issue);
        }
        for part in &packet.unchecked_parts {
            ui.label(format!("Transfer screening unavailable for {part}"));
        }
        let transfers = if packet.rows.iter().any(|row| row.parked_reindex.is_some()) {
            "in held transfers"
        } else {
            "between joints"
        };
        ui.label(format!("{:.2} mm deposited · {:.2} mm joint air travel · {:.2} mm {transfers}",
            packet.deposited_mm, packet.joint_air_mm, packet.transfer_mm));
        let mut overlay = None;
        let mut row_settings = self.draft.clone();
        let row_height = if self.draft.is_some() { (ui.available_height() - 34.0).max(100.0) } else { ui.available_height() };
        egui::ScrollArea::vertical().id_salt("assembly-weld-job").max_height(row_height).show(ui, |ui| {
            if self.draft.is_none() && doc.weld_jobs.contains_key(&self.setup) {
                self.estimate.show(ui, state, &self.setup, "cam:weld-job", hits, saves);
                let job = quality::JobRef::single(&self.setup);
                self.quality.show(ui, state, job.clone(), "cam:weld-job", hits);
                let pairs = machine::unwind_pairs(packet.rows.iter().map(|row| (Some(self.setup.as_str()), row)));
                machine_pane.show(ui, state, doc, machine_check, job,
                    BTreeSet::from([self.setup.as_str()]), &pairs, "cam:weld-job", hits);
            }
            for (i, row) in packet.rows.iter().enumerate() {
                let picked = self.selected.as_ref() == Some(&row.weld);
                let procedure = row.procedure.as_deref().unwrap_or("Unassigned");
                let status = match row.status {
                    RowStatus::Ready => "Ready", RowStatus::Refused => "Refused", RowStatus::Stale => "Stale",
                };
                let button = ui.selectable_label(picked, format!("{}. {} · {procedure} · {status}", i + 1, row.weld));
                let visible = button.rect.intersect(ui.clip_rect());
                if visible.is_positive() {
                    hits.insert(format!("cam:weld-job:row:{}", row.weld), visible);
                }
                if button.clicked() {
                    self.selected = Some(row.weld.clone());
                    self.station = 0;
                }
                if let Some(settings) = row_settings.as_mut() {
                    edit_pipe_settings(ui, state, settings, &row.weld, "cam:weld-job", hits);
                }
                if let Some(reason) = &row.reason {
                    ui.label(reason);
                }
                tacks::show_pairing(ui, row);
                ui.label(format!("Position · {}", row.qualification.position.label()));
                for finding in &row.qualification.findings {
                    ui.colored_label(ui_kit::status::warning(ui.ctx()), &finding.message);
                }
                if let Some(reindex) = &row.parked_reindex {
                    ui.label(reindex.label());
                }
                if let Some(link) = &row.incoming {
                    ui.label(format!("From {} · process off · {:.2} mm", link.from_weld, link.distance_mm));
                    for contact in &link.contacts {
                        ui.colored_label(ui_kit::status::warning(ui.ctx()), format!(
                            "{} · first tip contact at [{:.3}, {:.3}, {:.3}] mm",
                            contact.part, contact.tip.x, contact.tip.y, contact.tip.z,
                        ));
                    }
                }
                if self.selected.as_ref() != Some(&row.weld) {
                    continue;
                }
                if let Some(evidence) = &row.qualification.evidence {
                    let family = row.qualification.joint_family.map(weld_qualification::JointFamily::label).unwrap_or("Unknown family");
                    ui.label(format!("{} · {family}", evidence.label()));
                    if row.qualification.findings.is_empty() {
                        ui.label("Within declared scope");
                    }
                }
                for part in &row.qualification.base_stock {
                    ui.label(part.label());
                }
                if let Some(basis) = row.qualification.pipe_basis_label() {
                    ui.label(basis);
                }
                if let (Some(speed), Some(source)) = (row.speed_mm_sec, row.rate_source) {
                    ui.label(format!("{speed:.3} mm/s · {source} rate"));
                }
                if !row.participants.is_empty() {
                    let parts: Vec<_> = row.participants.iter().map(|p| p.occurrence_path.as_deref().unwrap_or(&p.solid)).collect();
                    ui.label(parts.join(", "));
                }
                if let (Some(motion), Some(to_model)) = (&resolved.motions[i], &resolved.to_model) {
                    let events = motion.review.events();
                    self.station = self.station.min(events.len() - 1);
                    ui.add(egui::Slider::new(&mut self.station, 0..=events.len() - 1).text("Event"));
                    if let Some(sequence) = motion.review.sequence() {
                        weld::workpiece_station_picker(ui, sequence, &mut self.station, "cam:weld-job", hits);
                    }
                    weld::pipe_layer_picker(ui, &motion.review, &mut self.station, "cam:weld-job", hits);
                    match motion.review.overlay(to_model, self.station) {
                        Ok(mut group) => {
                            if let Some(link) = &row.incoming {
                                draw_transfer(&mut group, to_model, link);
                            }
                            overlay = Some(group);
                        }
                        Err(error) => { ui.label(error); }
                    }
                }
            }
        });
        if row_settings != self.draft {
            self.draft = row_settings;
            self.cache = None;
            return (false, None);
        }
        if self.draft.is_some() {
            let can_save = packet.preview_fingerprint.is_some();
            let save = ui_kit::button::add_enabled(ui, can_save, ui_kit::Button::new("Save reviewed job"));
            hits.insert("cam:weld-job:save".into(), save.rect);
            if save.clicked() {
                if let Some(fingerprint) = packet.preview_fingerprint.as_deref() {
                    match save_job(state, &self.setup, packet.settings.clone(), fingerprint) {
                        Ok(_) => { self.draft = None; self.cache = None; }
                        Err(why) => { state.push_notice(why); self.cache = None; }
                    }
                    return (false, None);
                }
            }
        }
        (false, machine_pane.overlay.take().or(overlay))
    }
}

fn drag(ui: &mut eframe::egui::Ui, name: &str, value: &mut f64) {
    ui.horizontal(|ui| {
        ui.label(name);
        ui.add(eframe::egui::DragValue::new(value).speed(0.1));
    });
}

fn edit_torch(ui: &mut eframe::egui::Ui, torch: &mut TorchSettings) {
    drag(ui, "Work offset (°)", &mut torch.work_deg);
    drag(ui, "Push or drag (°)", &mut torch.travel_deg);
    drag(ui, "Contact tip distance (mm)", &mut torch.ctwd);
    drag(ui, "Approach and retract (mm)", &mut torch.clearance);
    let speed = torch.speed.get_or_insert(0.0);
    drag(ui, "Review rate if missing from procedure (mm/s)", speed);
    if *speed == 0.0 {
        torch.speed = None;
    }
    ui.checkbox(&mut torch.reverse, "Reverse travel");
    ui.horizontal(|ui| {
        ui.label("Run order");
        ui.text_edit_singleline(&mut torch.run_order);
    });
    ui.horizontal(|ui| {
        ui.label("Locked positions");
        ui.text_edit_singleline(&mut torch.locked);
    });
    let mut strategy = torch.strategy.unwrap_or_default();
    eframe::egui::ComboBox::from_label("Sequence")
        .selected_text(format!("{strategy:?}"))
        .show_ui(ui, |ui| {
            for choice in [Strategy::Natural, Strategy::Skip, Strategy::Backstep] {
                ui.selectable_value(&mut strategy, choice, format!("{choice:?}"));
            }
        });
    torch.strategy = (strategy != Strategy::Natural).then_some(strategy);
    ui.collapsing("Layer and weave", |ui| {
        use brep_cam::weld::layers::Weave;
        let mut technique = torch.technique.unwrap_or_default();
        eframe::egui::ComboBox::from_label("Pattern")
            .selected_text(format!("{:?}", technique.weave))
            .show_ui(ui, |ui| {
                for choice in [Weave::Straight, Weave::Triangle, Weave::Zigzag, Weave::Circle] {
                    ui.selectable_value(&mut technique.weave, choice, format!("{choice:?}"));
                }
            });
        drag(ui, "Total width (mm)", &mut technique.width);
        drag(ui, "Frequency (Hz)", &mut technique.hz);
        drag(ui, "Side dwell (s)", &mut technique.dwell);
        drag(ui, "Height offset (mm)", &mut technique.height);
        drag(ui, "Lateral offset (mm)", &mut technique.lateral);
        ui.horizontal(|ui| {
            ui.label("Groove layers");
            ui.add(eframe::egui::DragValue::new(&mut technique.layers).range(0..=128));
        });
        torch.technique = (technique != Technique::default()).then_some(technique);
    });
}

fn draw_transfer(group: &mut Value, to_model: &RigidTransform, link: &Transfer) {
    let lines = &mut group["lines"];
    // The existing preview draws model-space line pairs. Accent the checked
    // straight transfer and put a small cross at each first contact point.
    let mut add = |a: Point3, b: Point3, color: [f32; 3]| {
        if let Some(positions) = lines["positions"].as_array_mut() {
            for point in [a, b] {
                let p = to_model.apply_point(point);
                positions.extend([json!(p.x), json!(p.y), json!(p.z)]);
            }
        }
        if let Some(colors) = lines["colors"].as_array_mut() {
            colors.extend(color.into_iter().map(|channel| json!(channel)));
        }
    };
    let color = if link.contacts.is_empty() { [0.55, 0.66, 0.90] } else { [1.0, 0.45, 0.10] };
    add(link.from.tip, link.to.tip, color);
    for contact in &link.contacts {
        for axis in [Point3::X, Point3::Y, Point3::Z] {
            add(contact.tip.sub(axis), contact.tip.add(axis), color);
        }
    }
}
