//! Capture the current saved weld job once and qualify its phases using
//! immutable geometry, with one shared result for the pane and the SDK.
use super::{
    cam_document, edit_cam_document, fingerprint, multi,
    quality::{JobKind, JobRef},
    resolve, rotary, JobStatus, Motion, Row,
};
use crate::document::cam::CamDocument;
use crate::panels::cam_sim::snapshot_of_solids;
use brep_cam::cancel::{CancelToken, Progress, ProgressSink, WorkBudget};
use brep_cam::post::weld::Event as ReviewEvent;
use brep_cam::weld::machine::{
    self, CheckOptions, DepositMotion, DepositedBead, Event, FixedObstacle, FixtureBody, Leg, MachineLinkObstacle, MotionSource, ParkedUnwind, Phase, PhaseGeometry, PhaseReport, PositionerPass, Role,
    TravelPlan, TravelPlanStatus,
};
use brep_cam::weld::Pose;
use brep_cam::weld::sequence::{crown_clock_change, CROWN_CLOCK_TOLERANCE_DEG};
use brep_cam::{
    Machine, MachineKind, MeshSnapshot, RigidTransform, Runner, Setup, Stock, Tolerance,
};
use brep_render::engine_state::EngineState;
use brep_render::brep_kernel::BrepSolid;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::{mpsc, Arc, Mutex};

#[path = "cam_weld_job_machine_ui.rs"]
pub(in crate::panels::cam) mod ui;

const VERSION: u32 = 2;

#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct Placement {
    /// Transform from the job's setup frame to the calibrated machine base.
    pub base_from_setup: RigidTransform,
    pub start_axes: Vec<f64>,
    pub end_axes: Vec<f64>,
    pub entry_seconds: Option<f64>,
    pub exit_seconds: Option<f64>,
    /// Fixed index, or the unwrapped starting coordinate for rotating work.
    pub index_deg: Option<f64>,
    /// Process-off turns between explicitly paired rotating seams in this setup.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub unwinds: Vec<ParkedUnwind>,
}

#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields, rename_all = "camelCase")]
pub struct Settings {
    pub setups: BTreeMap<String, Placement>,
    pub limits: CheckOptions,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct TravelPlanRequest {
    pub job: JobRef,
    pub setup: String,
    pub settings: Settings,
    /// Receiving weld IDs whose authored parked turns can vary.
    pub flexible: BTreeSet<String>,
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct TravelProposal {
    pub plan: TravelPlan,
    pub token: Option<String>,
}

#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SetupBinding {
    pub setup: String,
    pub machine: String,
    pub model_in_base: RigidTransform,
    /// Present when the checker captured stock at a fixed index.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub indexed_model_in_base: Option<RigidTransform>,
    pub profile_fingerprint: String,
    pub geometry_fingerprint: String,
}

#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Binding {
    pub job_revision: String,
    pub settings_fingerprint: String,
    pub setups: Vec<SetupBinding>,
    pub checker_version: u32,
}

#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Report {
    pub version: u32,
    pub job: JobRef,
    pub settings: Settings,
    pub binding: Binding,
    pub phases: Vec<PhaseReport>,
    pub token: String,
}

#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Saved {
    pub report: Option<Report>,
    pub current: bool,
    pub observed: Option<Binding>,
    pub reason: Option<String>,
}

pub(super) struct JobMotion {
    pub setup: String,
    pub row: Row,
    pub motion: Motion,
}

pub(super) struct SeamPair<'a> {
    from: &'a str,
    to: &'a str,
    axis: brep_cam::Point3,
    clock_change_deg: f64,
}

impl SeamPair<'_> {
    fn change_in_machine(&self, registration: &RigidTransform, axis: brep_cam::Point3) -> f64 {
        let sense = if registration.apply_vector(self.axis).dot(axis) < 0. { -1. } else { 1. };
        let change = crown_clock_change(0., sense * self.clock_change_deg);
        if change.abs() <= CROWN_CLOCK_TOLERANCE_DEG { 0. } else { change }
    }
}

pub(super) type SeamPairs<'a> = BTreeMap<&'a str, Vec<SeamPair<'a>>>;

pub(super) fn unwind_pairs<'a>(rows: impl Iterator<Item = (Option<&'a str>, &'a Row)>) -> SeamPairs<'a> {
    let mut pairs = SeamPairs::new();
    let mut previous: Option<(Option<&str>, &Row)> = None;
    for (setup, row) in rows {
        if let (Some(setup), Some((Some(last_setup), last))) = (setup, previous) {
            if setup == last_setup {
                if let Some((from, to)) = rotary::rotation(last).zip(rotary::rotation(row)) {
                    pairs.entry(setup).or_default().push(SeamPair {
                        from: &last.weld, to: &row.weld, axis: from.axis,
                        clock_change_deg: from.clock_change_to(to),
                    });
                }
            }
        }
        previous = Some((setup, row));
    }
    pairs
}

struct SetupInput {
    machine: Machine,
    geometry: SetupGeometry,
}

enum SetupGeometry {
    Fixed {
        obstacles: Vec<FixedObstacle>,
        missing: Vec<String>,
    },
    Rotary {
        mesh: MeshSnapshot,
        missing: Vec<String>,
        fixtures: Vec<FixtureBody>,
        stock: Vec<FixtureBody>,
        registration: RigidTransform,
    },
}

impl SetupInput {
    #[cfg(not(target_arch = "wasm32"))]
    fn exact_names(&self) -> impl Iterator<Item = &str> {
        let (fixed, fixtures, stock) = match &self.geometry {
            SetupGeometry::Fixed { obstacles, .. } => (obstacles.as_slice(), &[][..], &[][..]),
            SetupGeometry::Rotary { fixtures, stock, .. } => (&[][..], fixtures.as_slice(), stock.as_slice()),
        };
        fixed.iter().map(|body| body.name.as_str())
            .chain(fixtures.iter().chain(stock).map(|body| body.name.as_str()))
    }
}

struct Inputs {
    job: JobRef,
    settings: Settings,
    binding: Binding,
    setups: BTreeMap<String, SetupInput>,
    phases: Vec<Phase>,
    deposits: Vec<PlannedDeposit>,
    bead_solids: BTreeMap<String, Option<BrepSolid>>,
}

impl Inputs {
    #[cfg(not(target_arch = "wasm32"))]
    fn exact_names(&self) -> impl Iterator<Item = &str> {
        self.setups.values().flat_map(SetupInput::exact_names)
            .chain(self.bead_solids.keys().map(String::as_str))
    }
}

struct PlannedDeposit {
    weld: String,
    pass: String,
    name: Option<String>,
    participants: BTreeSet<String>,
    phase: usize,
    completed_at: usize,
    superseded_at: Option<(usize, usize)>,
    revisits_at: Option<usize>,
    motion: Option<DepositMotion>,
}

const PARTIAL_BEAD: &str = "several passes share this solid; the partially deposited bead has no separate model";

fn phase_deposits(
    state: &EngineState,
    participants: &BTreeMap<String, BTreeSet<String>>,
    phase: usize,
    rows: &[JobMotion],
    rotating: bool,
    model_from_setup: RigidTransform,
) -> Result<Vec<PlannedDeposit>, String> {
    let mut planned = Vec::new();
    let mut event_index = 0;
    for row in rows {
        let weld = &row.row.weld;
        let review = &row.motion.review;
        let mut add = |pass: &str, name: Option<String>, review: &brep_cam::post::weld::Review| {
            let off = review.events.iter().position(|event| matches!(event, ReviewEvent::Off))
                .ok_or_else(|| format!("{pass}: missing process-off event"))?;
            let roots: Vec<_> = review.events.iter().enumerate().filter_map(|(at, event)| match event {
                ReviewEvent::Approach(pose) | ReviewEvent::Deposit(pose) => Some((at, pose.root)),
                _ => None,
            }).skip(1).collect();
            if roots.len() < 2 {
                return Err(format!("{pass}: missing solved deposition motion"));
            }
            let revisits_at = roots.iter().enumerate().find_map(|(i, &(at, root))| {
                roots[..i.saturating_sub(1)].iter().any(|&(_, earlier)| {
                    root.distance(earlier) <= Tolerance::default().distance_eps
                }).then_some(if rotating { planned.len() } else { event_index + at })
            });
            let completed_at = if rotating { planned.len() + 1 } else { event_index + off + 1 };
            planned.push(PlannedDeposit {
                weld: weld.clone(), pass: pass.into(), name,
                participants: participants.get(&review.source).or_else(|| participants.get(weld))
                    .cloned().unwrap_or_default(),
                phase, completed_at, superseded_at: None, revisits_at,
                motion: DepositMotion::from_review(review, event_index, model_from_setup),
            });
            event_index += review.events.len();
            Ok::<_, String>(())
        };
        match review {
            super::weld::WeldReview::Single(review) => {
                let names: BTreeSet<_> = state.fitted_fillet_runs().iter()
                    .filter(|run| run.joint.id == review.source)
                    .map(|run| run.bead.clone()).collect();
                let name = (names.len() == 1).then(|| names.into_iter().next()).flatten();
                add(&review.source, name, review)?;
            }
            _ => {
                let sequence = review.sequence().expect("non-single weld review has segments");
                for segment in &sequence.segments {
                    add(&segment.key, Some(segment.bead.clone()), &segment.review)?;
                }
            }
        }
    }
    Ok(planned)
}

fn job_revision(doc: &CamDocument, job: &JobRef) -> Result<String, String> {
    let record = match job.kind {
        JobKind::SingleSetup => doc.weld_jobs.get(&job.id),
        JobKind::MultiSetup => doc.multi_setup_weld_jobs.get(&job.id),
    }
    .ok_or_else(|| format!("No saved weld job {}", job.id))?;
    Ok(fingerprint(json!([job, record])))
}

fn motion_rows(
    state: &EngineState,
    doc: &CamDocument,
    job: &JobRef,
) -> Result<(Option<f64>, Vec<JobMotion>), String> {
    if job.kind == JobKind::MultiSetup {
        return multi::machine_rows(state, doc, &job.id);
    }
    let review = resolve(state, doc, &job.id, None)?;
    if review.packet.status != JobStatus::Current {
        return Err(format!(
            "{}: save a current complete weld job before checking its machine",
            job.id
        ));
    }
    let rate = review.packet.settings.transfer_rate_mm_min;
    let rows = review
        .packet
        .rows
        .into_iter()
        .zip(review.motions)
        .map(|(row, motion)| {
            Ok(JobMotion {
                setup: job.id.clone(),
                row,
                motion: motion.ok_or("Missing solved weld motion")?,
            })
        })
        .collect::<Result<_, String>>()?;
    Ok((rate, rows))
}

fn tcp(pose: &Pose, placement: &Placement) -> Result<RigidTransform, String> {
    RigidTransform::from_frame(pose.tip, pose.x, pose.z)
        .map(|frame| frame.inverse().then(&placement.base_from_setup))
        .map_err(|e| e.to_string())
}

fn phase_motion(
    placement: &Placement,
    rows: &[JobMotion],
    transfer_rate_mm_min: Option<f64>,
) -> Result<Vec<Event>, String> {
    let transfer_rate = transfer_rate_mm_min.map(|rate| rate / 60.);
    let mut events = Vec::new();
    let mut previous: Option<(&Pose, &str, Role)> = None;
    for row in rows {
        let id = row.row.weld.as_str();
        for event in row.motion.review.events() {
            let (pose, mut role, rate) = match event {
                ReviewEvent::On => {
                    events.push(Event::On { weld: id.into() });
                    continue;
                }
                ReviewEvent::Off => {
                    events.push(Event::Off { weld: id.into() });
                    continue;
                }
                ReviewEvent::Approach(pose) => (pose, Role::Approach, transfer_rate),
                ReviewEvent::Deposit(pose) => (pose, Role::Deposit, row.row.speed_mm_sec),
                ReviewEvent::Retract(pose) => (pose, Role::Retract, transfer_rate),
            };
            if role == Role::Approach && previous.is_some_and(|(_, _, role)| role == Role::Retract)
            {
                role = Role::Transfer;
            }
            let length = previous.map(|(prev, _, _)| {
                if role == Role::Deposit {
                    pose.root.distance(prev.root)
                } else {
                    pose.tip.distance(prev.tip)
                }
            });
            let source = MotionSource {
                weld: id.into(),
                role,
                leg: events.len(),
                from_weld: previous
                    .filter(|_| role == Role::Transfer)
                    .map(|(_, weld, _)| weld.into()),
            };
            let target = tcp(pose, placement).map_err(|e| format!("{id}: {e}"))?;
            events.push(Event::Move(Leg {
                source,
                target,
                seconds: length.zip(rate).map(|(mm, rate)| mm / rate),
            }));
            previous = Some((pose, id, role));
        }
    }
    Ok(events)
}

fn positioner_passes(
    placement: &Placement,
    row: &JobMotion,
    transfer_rate_mm_min: Option<f64>,
) -> Result<Vec<PositionerPass>, String> {
    let review = &row.motion.review;
    let sequence = review.sequence().ok_or_else(|| format!("{}: missing solved pipe sequence", row.row.weld))?;
    let layers = review.pipe_layers();
    let events = review.rotated_events()?.ok_or_else(|| format!("{}: missing rotating pipe poses", row.row.weld))?;
    let mut events = events.as_slice();
    sequence.segments.iter().enumerate().map(|(i, segment)| {
        let rotation = match layers {
            Some(pipe) => pipe.passes.get(i).and_then(|pass| pass.rotation),
            None => sequence.workpiece.and_then(|piece| piece.rotation),
        };
        let mut rotation = rotation.ok_or_else(|| format!("{}: missing solved pipe rotation", segment.key))?;
        let (pass, rest) = events.split_at_checked(segment.review.events.len())
            .ok_or_else(|| format!("{}: missing rotating pass poses", segment.key))?;
        events = rest;
        let [ReviewEvent::Approach(lead_in), ReviewEvent::Approach(crown), .., ReviewEvent::Retract(retract)] = pass else {
            return Err(format!("{}: missing held-index approach, crown or retract pose", segment.key));
        };
        let frame = |pose| tcp(pose, placement).map_err(|reason| format!("{}: {reason}", segment.key));
        rotation.centre = placement.base_from_setup.apply_point(rotation.centre);
        rotation.axis = placement.base_from_setup.apply_vector(rotation.axis);
        Ok(PositionerPass {
            weld: row.row.weld.clone(),
            key: segment.key.clone(),
            rotation,
            crown: frame(crown)?,
            unwind_before: if i == 0 {
                placement.unwinds.iter().find(|unwind| unwind.to_weld == row.row.weld).cloned()
            } else {
                None
            },
            process_off: Some(machine::PositionerOffMotion {
                lead_in: frame(lead_in)?,
                retract: frame(retract)?,
                has_preceding_link: segment.transfer.is_some() || i == 0 && row.row.incoming.is_some(),
                rate_mm_sec: transfer_rate_mm_min.map(|rate| rate / 60.),
            }),
        })
    }).collect()
}

fn validate_unwinds(placement: &Placement, group: &[JobMotion]) -> Result<(), String> {
    let mut destinations = BTreeSet::new();
    for unwind in &placement.unwinds {
        let adjacent = group.windows(2).find(|pair| {
            pair[0].row.weld == unwind.from_weld && pair[1].row.weld == unwind.to_weld
                && pair.iter().all(|item| item.row.rotates_pipe())
        });
        if adjacent.is_none() || !destinations.insert(&unwind.to_weld) || !(-1..=1).contains(&unwind.turns) {
            return Err(format!("{}: unwind {} to {} needs a unique, consecutive rotary seam pair and an extra turn of -1, 0 or 1",
                group[0].setup, unwind.from_weld, unwind.to_weld));
        }
    }
    Ok(())
}

fn welding_machine(doc: &CamDocument, setup: &Setup) -> Result<Machine, String> {
    let id = &setup.id;
    let machine = setup.machine.as_ref().and_then(|id| doc.machine(id.as_str()))
        .ok_or_else(|| format!("{id}: assign a welding machine in the CAM setup"))?;
    if !matches!(&machine.kind, MachineKind::Welding { .. }) {
        return Err(format!("{id}: {} is not a welding machine profile", machine.name));
    }
    machine.validate().map_err(|reason| format!("{id} · {}: {reason}", machine.name))?;
    Ok(machine)
}

fn machine_phase(setup: &str, placement: &Placement, events: Vec<Event>, passes: Vec<PositionerPass>) -> Phase {
    Phase {
        setup: setup.into(), index_deg: placement.index_deg,
        start: placement.start_axes.clone(), end: placement.end_axes.clone(),
        entry_seconds: placement.entry_seconds, exit_seconds: placement.exit_seconds,
        events, positioner_passes: passes,
    }
}

pub fn travel_proposal(state: &EngineState, request: &TravelPlanRequest) -> Result<TravelProposal, String> {
    let doc = cam_document(state)?;
    let id = &request.setup;
    let revision = job_revision(&doc, &request.job)?;
    let (transfer_rate, rows) = motion_rows(state, &doc, &request.job)?;
    let group = rows.chunk_by(|a,b| a.setup == b.setup).find(|group| &group[0].setup == id)
        .ok_or_else(|| format!("{id}: the saved weld job has no phase in this setup"))?;
    if !group.iter().all(|row| row.row.rotates_pipe()) {
        return Err(format!("{id}: choose a rotating weld setup"));
    }
    let setup = doc.setup(id).ok_or_else(|| format!("Missing CAM setup {id}"))?;
    let placement = request.settings.setups.get(id)
        .ok_or_else(|| format!("{id}: enter the machine registration and starting index"))?;
    placement.base_from_setup.validate().map_err(|reason| format!("{id}: {reason}"))?;
    validate_unwinds(placement, group)?;
    let profile = welding_machine(&doc, setup)?;
    let MachineKind::Welding { model } = &profile.kind else { unreachable!("validated welding profile") };
    let mut passes = Vec::new();
    for row in group {
        passes.extend(positioner_passes(placement, row, transfer_rate)?);
    }
    let phase = machine_phase(id, placement, Vec::new(), passes);
    let plan = machine::plan_positioner_travel(model, &phase, request.settings.limits, &request.flexible)?;
    let token = (plan.status == TravelPlanStatus::Proposed).then(|| {
        let model_inputs = crate::panels::weld_inspections::inputs(&state.history.prefix_request(), state.history.parts_library());
        fingerprint(json!([revision, request, setup, profile, model_inputs, machine::CHECKER_VERSION, plan]))
    });
    Ok(TravelProposal { plan, token })
}

pub fn apply_travel_proposal(state: &EngineState, mut request: TravelPlanRequest, token: &str) -> Result<Settings, String> {
    let proposal = travel_proposal(state, &request)?;
    if proposal.token.as_deref() != Some(token) {
        return Err("The rotary travel proposal is stale. Plan from the current machine placement.".into());
    }
    let chosen = proposal.plan.passes.iter().filter_map(|pass| {
        pass.parked_turn.as_ref().map(|turn| (pass.weld.as_str(), turn.turns))
    }).collect::<BTreeMap<_, _>>();
    let placement = request.settings.setups.get_mut(&request.setup).expect("planned setup");
    placement.unwinds.retain_mut(|turn| {
        if !request.flexible.contains(&turn.to_weld) {
            return true;
        }
        if let Some(&turns) = chosen.get(turn.to_weld.as_str()) {
            turn.turns = turns;
            true
        } else {
            false
        }
    });
    Ok(request.settings)
}

fn fixed_obstacles(
    state: &EngineState,
    setup: &Setup,
    beads: &BTreeSet<String>,
    model_in_base: RigidTransform,
    indexed_model_in_base: RigidTransform,
    model_revision: &str,
) -> (Vec<FixedObstacle>, Vec<String>, String) {
    let fixed: BTreeSet<_> = setup.protected.iter()
        .map(|target| target.solid.to_string()).collect();
    let carried: BTreeSet<_> = setup.positioner_fixtures.iter()
        .map(|fixture| fixture.solid.to_string()).collect();
    let mut names: BTreeSet<_> = state
        .scene
        .solids()
        .iter()
        .filter(|solid| !solid.is_sketch && !beads.contains(&solid.name))
        .map(|solid| solid.name.clone())
        .chain(setup.targets.iter().map(|target| target.solid.to_string()))
        .chain(carried.iter().cloned())
        .chain(fixed.iter().cloned())
        .collect();
    if let Stock::FromSolid { solid } = &setup.stock {
        names.insert(solid.clone());
    }
    let missing: Vec<_> = stock_geometry_issue(&setup.stock).into_iter().collect();
    let key = fingerprint(json!([
        model_revision, setup.stock, setup.targets, names, fixed, carried,
        model_in_base, indexed_model_in_base, missing
    ]));
    let bodies = names.into_iter().map(|name| {
        let (kind, in_base) = if fixed.contains(&name) {
            (MachineLinkObstacle::FixedFixture, model_in_base)
        } else if carried.contains(&name) {
            (MachineLinkObstacle::CarriedFixture, indexed_model_in_base)
        } else {
            (MachineLinkObstacle::Stock, indexed_model_in_base)
        };
        FixedObstacle { name, solid: None, in_base, kind }
    }).collect();
    (bodies, missing, key)
}

fn rotating_stock_mesh(
    state: &EngineState,
    setup: &Setup,
    group: &[JobMotion],
    model_in_base: RigidTransform,
    model_revision: &str,
) -> Result<(MeshSnapshot, Vec<String>, String, Vec<FixtureBody>), String> {
    let mut names = BTreeSet::new();
    for motion in group {
        let weld = &motion.row.weld;
        let solved = state.circumferential_groove(weld)
            .ok_or_else(|| format!("{weld}: missing solved rotating pipe bodies"))?;
        names.extend(solved.solids.iter().cloned());
    }
    let welds: BTreeSet<_> = group.iter().map(|motion| motion.row.weld.as_str()).collect();
    if let Stock::FromSolid { solid } = &setup.stock {
        names.insert(solid.clone());
    }
    let mut missing: Vec<_> = stock_geometry_issue(&setup.stock).into_iter().collect();
    for (role, fixtures) in [
        ("a fixed fixture", &setup.protected),
        ("a positioner-carried fixture", &setup.positioner_fixtures),
    ] {
        for fixture in fixtures {
            if names.contains(fixture.solid.as_str()) || welds.contains(fixture.solid.as_str()) {
                return Err(format!("{} is both {role} and weld stock or deposited metal", fixture.solid));
            }
        }
    }
    for weld in welds {
        if names.remove(weld) {
            missing.push(format!("{weld}: select the rotating stock body instead of the modeled bead"));
        }
    }
    let revision = fingerprint(json!([model_revision, setup.targets, setup.protected, setup.stock, setup.positioner_fixtures]));
    let stock = names.iter().map(|name| FixtureBody {
        name: name.clone(),
        carried: true,
        solid: None,
    }).collect();
    let (mesh, missing, fingerprint) =
        registered_mesh(state, names, |_| model_in_base, missing, &revision)?;
    Ok((mesh, missing, fingerprint, stock))
}

fn stock_geometry_issue(stock: &Stock) -> Option<String> {
    match stock {
        Stock::Box { .. } | Stock::Cylinder { .. } | Stock::FromRest { .. } => {
            Some("CAM stock: select a modeled stock solid for weld checking".into())
        }
        Stock::BoundsOffset { x, y, top, bottom }
            if [x, y, top, bottom].into_iter().any(|&offset| offset != 0.) =>
        {
            Some("Offset CAM stock: select a modeled stock solid for weld checking".into())
        }
        _ => None,
    }
}

fn registered_mesh(
    state: &EngineState,
    names: BTreeSet<String>,
    transform_for: impl Fn(&str) -> RigidTransform,
    unavailable: Vec<String>,
    model_revision: &str,
) -> Result<(MeshSnapshot, Vec<String>, String), String> {
    let names: Vec<_> = names.into_iter().collect();
    let source = snapshot_of_solids(state, &names, Tolerance::default()).unwrap_or_default();
    let mut triangles_by_body = BTreeMap::<&str, Vec<[[u64; 3]; 3]>>::new();
    let mut mesh = MeshSnapshot::builder(Tolerance::default());
    for face in &source.faces {
        mesh.add_face(face.clone());
    }
    for tri in &source.triangles {
        let name = &source.faces[tri.face as usize].solid;
        let transform = transform_for(name);
        let [a, b, c] = tri.vertices().map(|v| transform.apply_point(v));
        let mut vertices = [a, b, c].map(|p| [p.x, p.y, p.z].map(mesh_coordinate_key));
        // Preserve winding while dropping renderer order and starting vertex.
        // Exact model inputs independently pin edits below mesh resolution.
        let first = (0..3)
            .min_by_key(|&i| vertices[i])
            .expect("three triangle corners");
        vertices.rotate_left(first);
        triangles_by_body.entry(name).or_default().push(vertices);
        mesh.add_triangle(tri.face, a, b, c)
            .map_err(|e| e.to_string())?;
    }
    let mesh = mesh.finish();
    let available: BTreeSet<_> = mesh
        .triangles
        .iter()
        .map(|triangle| mesh.faces[triangle.face as usize].solid.as_str())
        .collect();
    let mut missing: Vec<_> = names
        .into_iter()
        .filter(|name| !available.contains(name.as_str()))
        .collect();
    missing.extend(unavailable);
    let mut digest = Sha256::new();
    for (name, mut triangles) in triangles_by_body {
        triangles.sort_unstable();
        digest.update((name.len() as u64).to_le_bytes());
        digest.update(name.as_bytes());
        digest.update((triangles.len() as u64).to_le_bytes());
        for coordinate in triangles.into_iter().flatten().flatten() {
            digest.update(coordinate.to_le_bytes());
        }
    }
    let key = fingerprint(json!([
        model_revision,
        format!("{:x}", digest.finalize()),
        missing
    ]));
    Ok((mesh, missing, key))
}

/// A 1e-9 mm grid removes floating-point roundoff from equivalent
/// regenerated tessellations. This key is only for binding, never collision.
fn mesh_coordinate_key(value: f64) -> u64 {
    let snapped = (value * 1e9).round() / 1e9;
    if snapped == 0.0 {
        0
    } else {
        let coordinate = if snapped.is_finite() { snapped } else { value };
        coordinate.to_bits()
    }
}

fn capture(state: &EngineState, job: JobRef, settings: Settings) -> Result<Inputs, String> {
    state.body_readable()?;
    let doc = cam_document(state)?;
    let revision = job_revision(&doc, &job)?;
    let model_revision = fingerprint(crate::panels::weld_inspections::inputs(
        &state.history.prefix_request(),
        state.history.parts_library(),
    ));
    let (transfer_rate, rows) = motion_rows(state, &doc, &job)?;
    let joints = state.weld_joint_rows();
    let participants = joints.iter().map(|joint| {
        (joint.id.clone(), joint.participants.iter()
            .map(|part| part.solid.clone()).collect())
    }).collect();
    let modelled_beads = joints.into_iter().flat_map(|joint| joint.bodies).collect();
    let mut bindings = Vec::new();
    let mut setups = BTreeMap::new();
    let mut phases = Vec::new();
    let mut deposits = Vec::new();
    for group in rows.chunk_by(|a, b| a.setup == b.setup) {
        let id = &group[0].setup;
        let setup = doc
            .setup(id)
            .ok_or_else(|| format!("Missing CAM setup {id}"))?;
        let conflicts = setup.positioner_fixture_conflicts();
        if !conflicts.is_empty() {
            return Err(format!("{id}: {}", conflicts.join(". ")));
        }
        let placement = settings.setups.get(id).ok_or_else(|| {
            format!("{id}: declare the machine registration and start and end axes")
        })?;
        placement
            .base_from_setup
            .validate()
            .map_err(|e| format!("{id}: {e}"))?;
        validate_unwinds(placement, group)?;
        let rotating = group.iter().any(|row| row.row.rotates_pipe());
        let mut passes = Vec::new();
        if rotating {
            for row in group {
                passes.extend(positioner_passes(placement, row, transfer_rate)?);
            }
        }
        let frame = super::weld::resolved_frame(state, &doc, id)?;
        if !setups.contains_key(id) {
            let machine = welding_machine(&doc, setup)?;
            let MachineKind::Welding { model } = &machine.kind else { unreachable!("validated welding profile") };
            let model_in_base = frame.then(&placement.base_from_setup);
            let (indexed_model_in_base, geometry, geometry_fingerprint) = if rotating {
                let fixtures = [(false, &setup.protected), (true, &setup.positioner_fixtures)]
                    .into_iter()
                    .flat_map(|(carried, refs)| refs.iter().map(move |fixture| (carried, fixture.solid.to_string())))
                    .collect::<BTreeSet<_>>()
                    .into_iter()
                    .map(|(carried, name)| FixtureBody { name, carried, solid: None })
                    .collect();
                let (mesh, missing, key, stock) = rotating_stock_mesh(state, setup, group, model_in_base, &model_revision)?;
                let geometry = SetupGeometry::Rotary { mesh, missing, fixtures, stock, registration: model_in_base };
                (None, geometry, key)
            } else {
                let index = model.indexed_part(placement.index_deg).map_err(|e| format!("{id}: {e}"))?;
                let indexed_model = model_in_base.then(&index);
                let (obstacles, missing, key) = fixed_obstacles(state, setup, &modelled_beads, model_in_base, indexed_model, &model_revision);
                (Some(indexed_model), SetupGeometry::Fixed { obstacles, missing }, key)
            };
            bindings.push(SetupBinding {
                setup: id.clone(),
                machine: machine.id.to_string(),
                model_in_base,
                indexed_model_in_base,
                profile_fingerprint: fingerprint(json!(&machine)),
                geometry_fingerprint,
            });
            setups.insert(id.clone(), SetupInput { machine, geometry });
        }
        let events = if rotating { Vec::new() } else { phase_motion(placement, group, transfer_rate)? };
        deposits.extend(phase_deposits(state, &participants, phases.len(), group, rotating, frame.inverse())?);
        phases.push(machine_phase(id, placement, events, passes));
    }
    if phases.is_empty() {
        return Err("The saved weld job has no CAM phases".into());
    }
    if let Some(setup) = settings
        .setups
        .keys()
        .find(|setup| !setups.contains_key(*setup))
    {
        return Err(format!(
            "{setup}: machine placement has no phase in this weld job"
        ));
    }
    let mut after = BTreeMap::new();
    let mut shared = BTreeSet::new();
    for bead in deposits.iter_mut().rev() {
        if let Some(name) = &bead.name {
            bead.superseded_at = after.insert(name.clone(), (bead.phase, bead.completed_at));
            if bead.superseded_at.is_some() {
                shared.insert(name.clone());
            }
        }
    }
    for bead in &mut deposits {
        if bead.name.as_ref().is_some_and(|name| shared.contains(name)) {
            bead.motion = None;
        }
    }
    let bead_solids: BTreeMap<_, _> = after.into_keys().map(|name| (name, None)).collect();
    for (id, input) in &mut setups {
        let declared: Vec<_> = match &mut input.geometry {
            SetupGeometry::Fixed { obstacles, .. } => {
                let setup = doc.setup(id).expect("captured setup");
                let stock = match &setup.stock { Stock::FromSolid { solid } => Some(solid.as_str()), _ => None };
                // A target can identify a deposit. Its presence is governed by the job's pass order.
                obstacles.retain(|body| !bead_solids.contains_key(&body.name)
                    || body.kind != MachineLinkObstacle::Stock || stock == Some(body.name.as_str()));
                obstacles.iter().map(|body| body.name.as_str()).collect()
            }
            SetupGeometry::Rotary { fixtures, stock, .. } => fixtures.iter().chain(stock.iter()).map(|body| body.name.as_str()).collect(),
        };
        if let Some(name) = declared.into_iter().find(|name| bead_solids.contains_key(*name)) {
            return Err(format!("{id}: {name} is both a deposited bead and declared stock or fixture"));
        }
    }
    let settings_fingerprint = fingerprint(json!(&settings));
    Ok(Inputs {
        job,
        settings,
        binding: Binding {
            job_revision: revision,
            setups: bindings,
            settings_fingerprint,
            checker_version: machine::CHECKER_VERSION,
        },
        setups,
        phases,
        deposits,
        bead_solids,
    })
}

fn beads_in_phase<'a>(inputs: &'a Inputs, phase: usize, geometry: &SetupGeometry) -> Vec<DepositedBead<'a>> {
    inputs.deposits.iter().filter_map(|deposit| {
        if deposit.phase > phase || deposit.superseded_at.is_some_and(|(end, _)| end < phase) {
            return None;
        }
        let start = if deposit.phase == phase { deposit.completed_at } else { 0 };
        let end = deposit.superseded_at.filter(|(end, _)| *end == phase)
            .map_or(usize::MAX, |(_, station)| station);
        let carried = match geometry {
            SetupGeometry::Fixed { .. } => true,
            SetupGeometry::Rotary { stock, .. } => !deposit.participants.is_empty()
                && deposit.participants.iter().all(|name| stock.iter().any(|body| &body.name == name && body.solid.is_some())),
        };
        let solid = if !carried {
            Err("this setup does not identify the earlier bead as positioner-carried")
        } else if deposit.superseded_at.is_some() {
            Err(PARTIAL_BEAD)
        } else if let Some(name) = &deposit.name {
            inputs.bead_solids[name].as_ref().ok_or("exact model bead solid unavailable")
        } else {
            Err("this pass does not identify one unique model bead")
        };
        Some(DepositedBead {
            weld: &deposit.weld, pass: &deposit.pass, name: deposit.name.as_deref(), solid,
            active: start..end,
            motion: deposit.motion.as_ref().filter(|_| solid.is_ok() && deposit.phase == phase),
            revisits_at: deposit.revisits_at.filter(|_| deposit.phase == phase),
        })
    }).collect()
}

fn solve(
    inputs: Inputs,
    token: CancelToken,
    sink: &mut dyn ProgressSink,
) -> Result<Report, String> {
    let mut runner = Runner::new(token, sink, WorkBudget::new(512));
    let mut reports = Vec::new();
    for (phase_index, phase) in inputs.phases.iter().enumerate() {
        let setup = &inputs.setups[&phase.setup];
        let MachineKind::Welding { model } = &setup.machine.kind else {
            unreachable!()
        };
        let beads = beads_in_phase(&inputs, phase_index, &setup.geometry);
        let geometry = match &setup.geometry {
            SetupGeometry::Fixed { missing, obstacles } => {
                let beads_in_base = inputs.binding.setups.iter().find(|item| item.setup == phase.setup)
                    .and_then(|item| item.indexed_model_in_base).expect("fixed phase registration");
                PhaseGeometry::Fixed { missing, obstacles, beads: &beads, beads_in_base }
            }
            SetupGeometry::Rotary { mesh, missing, .. } => PhaseGeometry::Rotary { mesh, missing },
        };
        let mut report = machine::check_phase(
                model,
                &setup.machine.collision.solids,
                geometry,
                phase,
                inputs.settings.limits,
                &mut runner,
            ).map_err(|e| e.to_string())?;
        if let SetupGeometry::Rotary { fixtures, stock, missing, registration, .. } = &setup.geometry {
            machine::check_positioner_fixtures(
                model, &setup.machine.collision.solids, machine::PositionerGeometry {
                    fixtures, stock, missing_stock: missing, registration: *registration, beads: &beads,
                },
                phase, &mut report, &mut runner,
            ).map_err(|e| e.to_string())?;
        }
        reports.push(report);
    }
    let token = fingerprint(json!([
        VERSION,
        &inputs.job,
        &inputs.settings,
        &inputs.binding,
        &reports
    ]));
    Ok(Report {
        version: VERSION,
        job: inputs.job,
        settings: inputs.settings,
        binding: inputs.binding,
        phases: reports,
        token,
    })
}

fn saved_record(doc: &CamDocument, job: &JobRef) -> Result<Option<Report>, String> {
    let Some(value) = doc.weld_machine_reports.get(&job.id) else {
        return Ok(None);
    };
    if value["version"].as_u64() != Some(u64::from(VERSION)) {
        return Err("Unsupported saved machine report version".into());
    }
    let report: Report = serde_json::from_value(value.clone()).map_err(|e| e.to_string())?;
    if report.job != *job {
        return Err("The saved machine report belongs to another weld job".into());
    }
    Ok(Some(report))
}

pub fn saved(state: &EngineState, job: &JobRef) -> Result<Saved, String> {
    let doc = cam_document(state)?;
    let Some(report) = saved_record(&doc, job)? else {
        return Ok(Saved {
            report: None,
            current: false,
            observed: None,
            reason: None,
        });
    };
    let observed =
        capture(state, job.clone(), report.settings.clone()).map(|inputs| inputs.binding);
    let current = observed
        .as_ref()
        .is_ok_and(|binding| *binding == report.binding);
    let reason = match &observed {
        Err(e) => Some(e.clone()),
        Ok(_) if !current => Some(
            "Saved job, machine calibration, setup placement or checked geometry changed".into(),
        ),
        Ok(_) => None,
    };
    Ok(Saved {
        report: Some(report),
        current,
        observed: observed.ok(),
        reason,
    })
}

struct Sink(Arc<Mutex<Option<Progress>>>);

impl ProgressSink for Sink {
    fn progress(&mut self, progress: &Progress) {
        if let Ok(mut current) = self.0.lock() {
            *current = Some(progress.clone());
        }
    }
}

struct Run {
    id: u64,
    job: JobRef,
    stamp: super::InputStamp,
    stop: CancelToken,
    progress: Arc<Mutex<Option<Progress>>>,
    waiting: Option<Inputs>,
    receiver: Option<mpsc::Receiver<Result<Report, String>>>,
    result: Option<Result<Report, String>>,
}

impl Run {
    #[cfg(not(target_arch = "wasm32"))]
    fn dispatch(&mut self, state: &EngineState) -> Result<(), String> {
        let Some(pending) = &self.waiting else { return Ok(()) };
        if state.topology_pending() && pending.exact_names()
            .any(|name| state.scene.exact_solid(name).is_none())
        {
            return Ok(());
        }
        let mut inputs = self.waiting.take().expect("pending machine check");
        for (name, solid) in &mut inputs.bead_solids {
            *solid = state.scene.exact_solid(name).cloned();
        }
        for setup in inputs.setups.values_mut() {
            match &mut setup.geometry {
                SetupGeometry::Fixed { obstacles, .. } => {
                    for body in obstacles {
                        body.solid = state.scene.exact_solid(&body.name).cloned();
                    }
                }
                SetupGeometry::Rotary { fixtures, stock, .. } => {
                    for body in fixtures.iter_mut().chain(stock) {
                        body.solid = state.scene.exact_solid(&body.name).cloned();
                    }
                }
            }
        }
        let (sender, receiver) = mpsc::channel();
        let token = self.stop.clone();
        let mut sink = Sink(self.progress.clone());
        std::thread::Builder::new()
            .name("weld-machine-check".into())
            .spawn(move || { let _ = sender.send(solve(inputs, token, &mut sink)); })
            .map_err(|e| e.to_string())?;
        self.receiver = Some(receiver);
        Ok(())
    }
}

#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct CheckState {
    pub id: u64,
    pub status: String,
    pub phase: Option<String>,
    pub current: Option<u64>,
    pub total: Option<u64>,
    pub report: Option<Report>,
    pub reason: Option<String>,
}

#[derive(Default)]
pub struct Runtime {
    next_id: u64,
    run: Option<Run>,
}

impl Runtime {
    pub(in crate::panels::cam) fn id_for(&self, job: &JobRef) -> Option<u64> {
        self.run
            .as_ref()
            .filter(|run| &run.job == job)
            .map(|run| run.id)
    }

    pub fn start(
        &mut self,
        state: &mut EngineState,
        job: JobRef,
        settings: Settings,
    ) -> Result<u64, String> {
        #[cfg(target_arch = "wasm32")]
        {
            let _ = (state, job, settings);
            return Err("Offline weld machine checking requires the desktop compute worker".into());
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            let inputs = capture(state, job.clone(), settings)?;
            state.request_exact_solids(inputs.exact_names());
            let mut run = Run {
                id: self.next_id + 1,
                job,
                stop: CancelToken::new(),
                progress: Arc::new(Mutex::new(None)),
                waiting: Some(inputs),
                receiver: None,
                stamp: super::input_stamp(state),
                result: None,
            };
            run.dispatch(state)?;
            self.stop();
            self.next_id += 1;
            self.run = Some(run);
            Ok(self.next_id)
        }
    }

    fn stop(&self) {
        if let Some(run) = &self.run {
            run.stop.cancel();
        }
    }

    pub fn cancel(&mut self, id: u64) -> Result<(), String> {
        let run = self
            .run
            .as_mut()
            .filter(|run| run.id == id)
            .ok_or("No active machine check with this ID")?;
        if run.result.is_none() {
            run.stop.cancel();
            run.waiting = None;
            run.result = Some(Err("cancelled".into()));
        }
        Ok(())
    }

    pub fn state(&mut self, state: &EngineState, id: u64) -> Result<CheckState, String> {
        let run = self
            .run
            .as_mut()
            .filter(|run| run.id == id)
            .ok_or("No machine check with this ID")?;
        let stale = run.stamp != super::input_stamp(state);
        if stale {
            run.stop.cancel();
            run.waiting = None;
        }
        if run.result.is_none() && !stale {
            #[cfg(not(target_arch = "wasm32"))]
            if let Err(reason) = run.dispatch(state) {
                run.result = Some(Err(reason));
            }
            if let Some(receiver) = &run.receiver {
                match receiver.try_recv() {
                    Ok(result) => run.result = Some(result),
                    Err(mpsc::TryRecvError::Disconnected) => {
                        run.result = Some(Err("machine check worker exited".into()))
                    }
                    Err(mpsc::TryRecvError::Empty) => {}
                }
            }
        }
        let progress = run.progress.lock().ok().and_then(|value| value.clone());
        let (status, report, reason) = if stale {
            (
                "stale",
                None,
                Some("The model or CAM document changed during machine checking".into()),
            )
        } else {
            match &run.result {
                None => ("running", None, None),
                Some(Ok(report)) => ("complete", Some(report.clone()), None),
                Some(Err(reason)) if run.stop.is_cancelled() => {
                    ("cancelled", None, Some(reason.clone()))
                }
                Some(Err(reason)) => ("failed", None, Some(reason.clone())),
            }
        };
        Ok(CheckState {
            id,
            status: status.into(),
            report,
            reason,
            phase: progress.as_ref().map(|p| p.phase.clone())
                .or_else(|| run.waiting.is_some().then(|| "Fetching exact stock, fixtures and weld beads".into())),
            current: progress.as_ref().map(|p| p.current),
            total: progress.map(|p| p.total),
        })
    }

    pub fn save(
        &mut self,
        state: &mut EngineState,
        id: u64,
        token: &str,
    ) -> Result<Report, String> {
        let report = self
            .state(state, id)?
            .report
            .ok_or("Run a fresh complete machine check before saving")?;
        if token != report.token {
            return Err(
                "Machine check token changed. Review the current report before saving".into(),
            );
        }
        let observed = capture(state, report.job.clone(), report.settings.clone())?;
        if observed.binding != report.binding {
            return Err(
                "Machine check is stale. The saved job, machine or checked geometry changed".into(),
            );
        }
        edit_cam_document(state, None, |doc| {
            doc.weld_machine_reports
                .insert(report.job.id.clone(), json!(report));
            Ok(())
        })?;
        if let Some(run) = &mut self.run {
            run.stamp = super::input_stamp(state);
        }
        Ok(report)
    }
}

impl Drop for Runtime {
    fn drop(&mut self) {
        self.stop();
    }
}

