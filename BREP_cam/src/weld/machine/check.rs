use super::{
    clearance::{Clearance, Contact, MeshClearance},
    crown,
    fixed_timeline::{FixedMotionPose, FixedMotionRow, FixedTrace},
    kinematics::{interpolate, rotation_delta},
    positioner, Frame, KinematicError, PoseTolerance, PositionerPass, PositionerReview, WeldMachine,
};
use crate::cancel::Cancelled;
use crate::model::{Link, LinkSolid, Point3, RigidTransform};
use crate::{MeshSnapshot, Runner, TreeIndex, TreeOptions};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

pub const NOTICE: &str = "Offline geometric assessment of the declared stock, fixtures and machine solids. The report states its sampled pose tolerances, piecewise axis rate limits and geometric coverage. Cell commissioning is a separate integrator review.";

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields, rename_all = "camelCase")]
pub struct CheckOptions {
    pub pose: PoseTolerance,
    pub max_tcp_step_mm: f64,
    pub max_rotary_step_deg: f64,
    pub max_linear_step_mm: f64,
    pub max_intervals: usize,
}

impl Default for CheckOptions {
    fn default() -> Self {
        Self {
            pose: PoseTolerance::default(),
            max_tcp_step_mm: 5.0,
            max_rotary_step_deg: 2.0,
            max_linear_step_mm: 5.0,
            max_intervals: 100_000,
        }
    }
}

impl CheckOptions {
    pub(super) fn validate(self) -> Result<(), String> {
        self.pose.validate().map_err(|error| error.to_string())?;
        if [
            self.max_tcp_step_mm,
            self.max_rotary_step_deg,
            self.max_linear_step_mm,
        ]
        .iter()
        .any(|v| !v.is_finite() || *v <= 0.0)
            || !(1..=1_000_000).contains(&self.max_intervals)
        {
            return Err(
                "machine check needs positive subdivision limits and a bounded interval budget"
                    .into(),
            );
        }
        Ok(())
    }
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum Role {
    Entry,
    Approach,
    Deposit,
    Retract,
    Transfer,
    Park,
    Reindex,
    Unwind,
    Unpark,
    Exit,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct MotionSource {
    pub weld: String,
    /// Zero-based motion event index in the phase. Entry and exit are at
    /// the phase boundaries.
    pub leg: usize,
    pub role: Role,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub from_weld: Option<String>,
}

#[derive(Clone, Debug)]
pub struct Leg {
    pub source: MotionSource,
    /// Tool frame in the machine base at the positioner's zero angle.
    pub target: RigidTransform,
    pub seconds: Option<f64>,
}

#[derive(Clone, Debug)]
pub enum Event {
    Move(Leg),
    On { weld: String },
    Off { weld: String },
}

/// A refixture starts a new phase. There is no motion between phases.
pub struct Phase {
    pub setup: String,
    pub index_deg: Option<f64>,
    pub start: Vec<f64>,
    pub end: Vec<f64>,
    pub entry_seconds: Option<f64>,
    pub exit_seconds: Option<f64>,
    pub events: Vec<Event>,
    pub positioner_passes: Vec<PositionerPass>,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(
    tag = "kind",
    rename_all = "camelCase",
    rename_all_fields = "camelCase"
)]
pub enum Resolved {
    Start {
        axes: Vec<f64>,
    },
    Move {
        source: MotionSource,
        from_fraction: f64,
        fraction: f64,
        axes: Vec<f64>,
        seconds: Option<f64>,
    },
    On {
        weld: String,
    },
    Off {
        weld: String,
    },
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(
    tag = "kind",
    rename_all = "camelCase",
    rename_all_fields = "camelCase"
)]
pub enum FindingKind {
    Kinematics {
        error: KinematicError,
    },
    AxisSpeed {
        axis: String,
        required: f64,
        maximum: f64,
    },
    Collision {
        link: String,
        obstacle: String,
        point_in_base: Point3,
    },
    ClearanceUnverified {
        link: String,
        obstacle: String,
    },
    MissingGeometry {
        name: String,
    },
    MissingTiming,
    EarlierMotionUnresolved,
    UnresolvedMotion,
    BudgetExceeded,
    PositionerTravel {
        axis: String,
        pass: String,
        start_deg: f64,
        end_deg: f64,
        min_deg: f64,
        max_deg: f64,
    },
    PositionerSpeedMissing {
        axis: String,
    },
    PositionerRate {
        axis: String,
        pass: String,
        required_deg_sec: f64,
        maximum_deg_sec: f64,
    },
    CoordinatedRotationUnverified,
    CrownUnreachable {
        pass: String,
        error: super::CrownReachError,
    },
    CrownReachUnverified {
        pass: String,
        error: super::CrownReachError,
    },
    CrownBranchFlip {
        pass: String,
    },
    PositionerMotionUnverified {
        pass: String,
        angle_deg: f64,
        reason: String,
    },
    PositionerMotionKinematics {
        pass: String,
        angle_deg: f64,
        error: super::CrownReachError,
    },
    PositionerMotionRate {
        pass: String,
        angle_deg: f64,
        axis: String,
        required: f64,
        maximum: f64,
    },
    RotatingStockCollision {
        pass: String,
        torch: String,
        stock: String,
        angle_deg: f64,
        point_in_base: Point3,
        point_at_zero_in_base: Point3,
    },
    RotatingStockClearanceUnverified {
        pass: String,
        torch: String,
        stock: String,
    },
    FixtureClearanceBreach {
        pass: String,
        moving_or_tool: String,
        first_carried: bool,
        obstacle: String,
        obstacle_carried: bool,
        angle_deg: f64,
        gap_mm: f64,
        overlap_mm3: f64,
        #[serde(skip_serializing_if = "Option::is_none")]
        point_at_obstacle_zero_in_base: Option<Point3>,
    },
    FixtureClearanceUnverified {
        pass: String,
        moving_or_tool: String,
        obstacle: String,
        angle_deg: f64,
        reason: String,
    },
    MachineLinkClearanceBreach {
        pass: String,
        link: String,
        obstacle: String,
        obstacle_kind: super::MachineLinkObstacle,
        angle_deg: f64,
        gap_mm: f64,
        overlap_mm3: f64,
        #[serde(skip_serializing_if = "Option::is_none")]
        point_at_display_index_in_base: Option<Point3>,
    },
    MachineLinkClearanceUnverified {
        pass: String,
        link: String,
        obstacle: String,
        obstacle_kind: super::MachineLinkObstacle,
        angle_deg: f64,
        reason: String,
    },
    InvalidInput {
        reason: String,
    },
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Finding {
    pub detail: FindingKind,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub source: Option<MotionSource>,
    pub fraction: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tip_in_base: Option<Point3>,
}

impl Finding {
    pub fn is_unverified(&self) -> bool {
        matches!(
            self.detail,
            FindingKind::MissingGeometry { .. }
                | FindingKind::MissingTiming
                | FindingKind::EarlierMotionUnresolved
                | FindingKind::ClearanceUnverified { .. }
                | FindingKind::UnresolvedMotion
                | FindingKind::BudgetExceeded
                | FindingKind::PositionerSpeedMissing { .. }
                | FindingKind::CoordinatedRotationUnverified
                | FindingKind::CrownReachUnverified { .. }
                | FindingKind::CrownBranchFlip { .. }
                | FindingKind::PositionerMotionUnverified { .. }
                | FindingKind::PositionerMotionKinematics { .. }
                | FindingKind::RotatingStockClearanceUnverified { .. }
                | FindingKind::FixtureClearanceUnverified { .. }
                | FindingKind::MachineLinkClearanceUnverified { .. }
                | FindingKind::Kinematics {
                    error: KinematicError::Unresolved
                }
        )
    }
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum Status {
    Checked,
    Blocked,
    Unverified,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct PhaseReport {
    pub setup: String,
    pub index_deg: Option<f64>,
    pub status: Status,
    pub limits: CheckOptions,
    pub axis_limits: Vec<super::AxisLimits>,
    pub rotary_axes: Vec<String>,
    pub clearance_mm: f64,
    pub declaration: String,
    pub available_links: Vec<String>,
    pub available_obstacles: Vec<String>,
    pub intervals_clear: usize,
    pub intervals_tested: usize,
    pub findings: Vec<Finding>,
    pub resolved: Vec<Resolved>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub motion_timeline: Vec<FixedMotionRow>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub positioner: Option<PositionerReview>,
}

#[derive(Clone)]
struct Sample {
    fraction: f64,
    axes: Vec<f64>,
    frame: Frame,
}

struct Segment<'a> {
    source: &'a MotionSource,
    seconds: Option<f64>,
    /// Cartesian requirements evaluated over a normalized segment station.
    desired: Option<(RigidTransform, RigidTransform)>,
}

struct Check<'a, 'b, 'c> {
    clearance: Clearance<'a>,
    report: &'b mut PhaseReport,
    runner: &'b mut Runner<'c>,
    trace: FixedTrace,
}

pub(super) fn checked_duration(value: Option<f64>) -> Option<f64> {
    value.filter(|v| v.is_finite() && *v > 0.0)
}

fn location(
    detail: FindingKind,
    source: Option<&MotionSource>,
    sample: Option<&Sample>,
) -> Finding {
    Finding {
        detail,
        source: source.cloned(),
        fraction: sample.map_or(0.0, |p| p.fraction),
        tip_in_base: sample.map(|p| p.frame.tcp.translation),
    }
}

fn ik_finding(error: KinematicError, source: &MotionSource, fraction: f64, tip: Point3) -> Finding {
    Finding {
        detail: FindingKind::Kinematics { error },
        source: Some(source.clone()),
        fraction,
        tip_in_base: Some(tip),
    }
}

/// Check the given phase in base coordinates. The obstacle snapshot is the
/// declared model and fixture tessellation after registration and indexing.
/// Use an additional name in `missing` for each unavailable declared body.
pub fn check_phase(
    machine: &WeldMachine,
    solids: &[LinkSolid],
    mesh: &MeshSnapshot,
    missing: &[String],
    phase: &Phase,
    options: CheckOptions,
    runner: &mut Runner<'_>,
) -> Result<PhaseReport, Cancelled> {
    runner.stage(
        "weld-machine-setup",
        &phase.setup,
        0,
        (phase.events.len() + phase.positioner_passes.len()) as u64,
    )?;
    let available_obstacles = mesh
        .triangles
        .iter()
        .filter_map(|t| mesh.faces.get(t.face as usize))
        .map(|face| face.solid.clone())
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();
    let mut report = PhaseReport {
        setup: phase.setup.clone(),
        index_deg: phase.index_deg,
        status: Status::Blocked,
        limits: options,
        axis_limits: machine.limits().into_iter().cloned().collect(),
        rotary_axes: machine
            .limits()
            .into_iter()
            .enumerate()
            .filter(|(i, _)| machine.is_rotary(*i))
            .map(|(_, axis)| axis.name.clone())
            .collect(),
        clearance_mm: machine.clearance_mm,
        declaration: NOTICE.to_owned(),
        available_obstacles,
        available_links: solids.iter().map(|s| s.name.clone()).collect(),
        intervals_clear: 0,
        intervals_tested: 0,
        findings: Vec::new(),
        resolved: Vec::new(),
        motion_timeline: Vec::new(),
        positioner: None,
    };
    if !phase.positioner_passes.is_empty() {
        positioner::check(machine, phase, &mut report, runner)?;
        if report.positioner.is_some() && report.findings.iter().all(Finding::is_unverified) {
            crown::check(machine, solids, mesh, missing, &phase.positioner_passes, &mut report, runner)?;
        }
        super::reach::check(machine, phase, &mut report, runner)?;
        update_status(&mut report);
        return Ok(report);
    }
    let checked = machine
        .validate()
        .and_then(|_| options.validate())
        .and_then(|_| validated_links(machine, solids))
        .and_then(|_| validate_events(phase))
        .and_then(|_| machine.indexed_part(phase.index_deg));
    let part_in_base = match checked {
        Ok(frame) => frame,
        Err(reason) => {
            report
                .findings
                .push(location(FindingKind::InvalidInput { reason }, None, None));
            return Ok(report);
        }
    };
    if invalid_obstacles(mesh) {
        report.findings.push(location(
            FindingKind::InvalidInput {
                reason: "invalid obstacle tessellation".into(),
            },
            None,
            None,
        ));
        return Ok(report);
    }
    for name in missing {
        report.findings.push(location(
            FindingKind::MissingGeometry { name: name.clone() },
            None,
            None,
        ));
    }
    let links = std::iter::once(("machine base".to_string(), Link::Base))
        .chain(std::iter::once((
            "torch body and nozzle".to_string(),
            Link::Tool,
        )))
        .chain(
            machine
                .limits()
                .into_iter()
                .enumerate()
                .map(|(index, axis)| (axis.name.clone(), Link::Joint { index })),
        );
    for (name, link) in links {
        if !solids.iter().any(|solid| solid.link == link) {
            report
                .findings
                .push(location(FindingKind::MissingGeometry { name }, None, None));
        }
    }
    let open = open_obstacles(mesh, runner)?;
    for name in &open {
        report.findings.push(location(
            FindingKind::MissingGeometry {
                name: format!("{name}: obstacle tessellation is open"),
            },
            None,
            None,
        ));
    }
    let index = TreeIndex::build_with_runner(mesh, TreeOptions::default(), runner)?;
    let clearance = Clearance {
        machine,
        solids,
        obstacles: MeshClearance { mesh, index, open },
        part_in_base,
    };
    let trace = FixedTrace::new(phase, !report.findings.is_empty());
    let mut check = Check {
        clearance,
        report: &mut report,
        runner,
        trace,
    };
    check.phase(phase)?;
    report.motion_timeline = check.trace.finish();
    let completed = matches!(report.resolved.last(),
        Some(Resolved::Move { source, fraction, .. }) if source.role == Role::Exit && *fraction == 1.0);
    if !completed {
        let mut considered: BTreeSet<_> = report
            .findings
            .iter()
            .filter_map(|item| item.source.as_ref())
            .chain(report.resolved.iter().filter_map(|event| match event {
                Resolved::Move { source, .. } => Some(source),
                _ => None,
            }))
            .map(|source| source.weld.clone())
            .collect();
        for event in &phase.events {
            if let Event::Move(leg) = event {
                if considered.insert(leg.source.weld.clone()) {
                    report.findings.push(location(
                        FindingKind::EarlierMotionUnresolved,
                        Some(&leg.source),
                        None,
                    ));
                }
            }
        }
    }
    update_status(&mut report);
    Ok(report)
}

pub(super) fn update_status(report: &mut PhaseReport) {
    report.status = if report.findings.iter().any(|item| !item.is_unverified()) {
        Status::Blocked
    } else if report.findings.is_empty()
        && report.positioner.as_ref().is_none_or(super::PositionerReview::fully_checked)
    {
        Status::Checked
    } else {
        Status::Unverified
    };
    // Resolved motion is an all-or-nothing artifact for the phase.
    if report.status != Status::Checked {
        report.resolved.clear();
    }
}

pub(super) fn invalid_obstacles(mesh: &MeshSnapshot) -> bool {
    mesh.triangles.iter().any(|t| mesh.faces.get(t.face as usize).is_none() || !t.bounds.is_finite())
}

pub(super) fn open_obstacles(mesh: &MeshSnapshot, runner: &mut Runner<'_>) -> Result<Vec<String>, Cancelled> {
    let mut bodies = std::collections::BTreeMap::<&str, Vec<Point3>>::new();
    for triangle in &mesh.triangles {
        runner.work(1, "weld-machine-mesh", 0, mesh.triangle_count() as u64)?;
        let name = mesh.faces[triangle.face as usize].solid.as_str();
        bodies.entry(name).or_default().extend(triangle.vertices());
    }
    let mut open = Vec::new();
    for (name, positions) in bodies {
        runner.token().check()?;
        let indices: Vec<_> = (0..positions.len() as u32).collect();
        if !(crate::mesh::core::MeshCore {
            positions: &positions,
            indices: &indices,
        })
        .is_closed()
        {
            open.push(name.into());
        }
    }
    Ok(open)
}

pub(super) fn validated_links(machine: &WeldMachine, solids: &[LinkSolid]) -> Result<(), String> {
    let count = machine.limits().len();
    let mut names = BTreeSet::new();
    for solid in solids {
        if solid.name.trim().is_empty() || !names.insert(&solid.name) {
            return Err("weld machine collision solids need unique names".into());
        }
        if matches!(solid.link, Link::Joint { index } if index >= count) {
            return Err(format!("{} references a missing joint link", solid.name));
        }
        solid.shape.validate()?;
    }
    Ok(())
}

fn validate_events(phase: &Phase) -> Result<(), String> {
    if !matches!(phase.events.first(), Some(Event::Move(_))) {
        return Err("weld phase requires an approach pose".into());
    }
    let mut active = None;
    let mut previous = None;
    for event in &phase.events {
        match event {
            Event::Move(leg) => {
                leg.target
                    .validate()
                    .map_err(|error| format!("{}: {error}", leg.source.weld))?;
                let depositing = leg.source.role == Role::Deposit;
                if (depositing != active.is_some())
                    || active.is_some_and(|a| a != leg.source.weld.as_str())
                {
                    return Err(format!(
                        "{} motion and process state disagree",
                        leg.source.weld
                    ));
                }
                previous = Some(leg.source.weld.as_str());
            }
            Event::On { weld } if active.is_none() && previous == Some(weld.as_str()) => {
                active = Some(weld.as_str());
            }
            Event::Off { weld } if active == Some(weld.as_str()) => active = None,
            Event::On { weld } | Event::Off { weld } => {
                return Err(format!("{weld} has an out-of-sequence process transition"))
            }
        }
    }
    if active.is_some() {
        return Err("weld phase must end with the process off".into());
    }
    Ok(())
}

impl Check<'_, '_, '_> {
    fn issue(&mut self, finding: Finding, sample: Option<&Sample>) {
        self.report.findings.push(finding);
        let pose = sample.map(|sample| FixedMotionPose {
            fraction: sample.fraction,
            axes: sample.axes.clone(),
            tcp_in_base: sample.frame.tcp,
        });
        self.trace.finding(&self.report.findings, pose);
    }

    fn flag(&mut self, kind: FindingKind, source: &MotionSource, sample: Option<&Sample>) {
        self.issue(location(kind, Some(source), sample), sample);
    }

    fn phase(&mut self, phase: &Phase) -> Result<(), Cancelled> {
        let machine = self.clearance.machine;
        let tol = self.report.limits.pose;
        let first = match &phase.events[0] {
            Event::Move(leg) => leg,
            _ => unreachable!(),
        };
        let entry = self.trace.begin().clone();
        let start = match machine.forward_checked(&phase.start).and_then(|frame| {
            machine.check_singularity(&frame, tol)?;
            Ok(frame)
        }) {
            Ok(frame) => Sample {
                fraction: 0.0,
                axes: phase.start.clone(),
                frame,
            },
            Err(error) => {
                self.flag(FindingKind::Kinematics { error }, &entry, None);
                return Ok(());
            }
        };
        self.report.resolved.push(Resolved::Start {
            axes: start.axes.clone(),
        });
        let target = first.target.then(&self.clearance.part_in_base);
        let Some(entry_end) = self.solve(target, &start.axes, 1.0, &entry) else {
            return Ok(());
        };
        let segment = Segment {
            source: &entry,
            seconds: checked_duration(phase.entry_seconds),
            desired: None,
        };
        if !self.segment(&segment, &start, &entry_end)? {
            return Ok(());
        }
        let mut last = entry_end;
        let mut last_target = target;
        for (i, event) in phase.events.iter().enumerate().skip(1) {
            self.runner.stage(
                "weld-machine-motion",
                &phase.setup,
                i as u64,
                phase.events.len() as u64,
            )?;
            match event {
                Event::Move(leg) => {
                    self.trace.begin();
                    let target = leg.target.then(&self.clearance.part_in_base);
                    let count = self.initial_steps(last_target, target);
                    last.fraction = 0.0;
                    if count
                        > self
                            .report
                            .limits
                            .max_intervals
                            .saturating_sub(self.report.intervals_tested)
                    {
                        self.flag(FindingKind::BudgetExceeded, &leg.source, Some(&last));
                        return Ok(());
                    }
                    let segment = Segment {
                        source: &leg.source,
                        seconds: checked_duration(leg.seconds),
                        desired: Some((last_target, target)),
                    };
                    // A pose-only repeat consumes no process time or axis travel.
                    if last_target == target {
                        self.trace.still();
                        self.trace.checked(last.fraction, &last.axes, last.frame.tcp);
                        continue;
                    }
                    if segment.seconds.is_none() {
                        self.flag(FindingKind::MissingTiming, segment.source, Some(&last));
                    }
                    for step in 1..=count {
                        let fraction = step as f64 / count as f64;
                        let requested = interpolate(last_target, target, fraction);
                        let Some(next) =
                            self.solve(requested, &last.axes, fraction, segment.source)
                        else {
                            return Ok(());
                        };
                        if !self.interval(&segment, &last, &next, 0)? {
                            return Ok(());
                        }
                        last = next;
                    }
                    last_target = target;
                }
                Event::On { weld } => self
                    .report
                    .resolved
                    .push(Resolved::On { weld: weld.clone() }),
                Event::Off { weld } => self
                    .report
                    .resolved
                    .push(Resolved::Off { weld: weld.clone() }),
            }
        }
        let exit = self.trace.begin().clone();
        let frame = match machine.forward_checked(&phase.end).and_then(|frame| {
            machine.check_singularity(&frame, tol)?;
            Ok(frame)
        }) {
            Ok(frame) => frame,
            Err(error) => {
                self.flag(FindingKind::Kinematics { error }, &exit, None);
                return Ok(());
            }
        };
        let next = Sample {
            fraction: 1.0,
            axes: phase.end.clone(),
            frame,
        };
        last.fraction = 0.0;
        let segment = Segment {
            source: &exit,
            seconds: checked_duration(phase.exit_seconds),
            desired: None,
        };
        self.segment(&segment, &last, &next)?;
        Ok(())
    }

    fn solve(
        &mut self,
        target: RigidTransform,
        seed: &[f64],
        fraction: f64,
        source: &MotionSource,
    ) -> Option<Sample> {
        let machine = self.clearance.machine;
        match machine.inverse_checked(target, seed, self.report.limits.pose) {
            Ok(axes) => {
                let frame = machine
                    .forward_checked(&axes)
                    .expect("inverse verified the returned axis limits");
                Some(Sample {
                    fraction,
                    axes,
                    frame,
                })
            }
            Err(error) => {
                self.issue(ik_finding(error, source, fraction, target.translation), None);
                None
            }
        }
    }

    fn initial_steps(&self, from: RigidTransform, to: RigidTransform) -> usize {
        let limits = self.report.limits;
        (from.translation.distance(to.translation) / limits.max_tcp_step_mm)
            .max(rotation_delta(from, to).length().to_degrees() / limits.max_rotary_step_deg)
            .ceil()
            .max(1.0) as usize
    }

    fn segment(
        &mut self,
        segment: &Segment<'_>,
        start: &Sample,
        end: &Sample,
    ) -> Result<bool, Cancelled> {
        if segment.seconds.is_none() {
            if start.axes == end.axes {
                self.trace.still();
            } else {
                self.flag(FindingKind::MissingTiming, segment.source, Some(start));
            }
        }
        self.interval(segment, start, end, 0)
    }

    fn interval(
        &mut self,
        segment: &Segment<'_>,
        start: &Sample,
        end: &Sample,
        depth: usize,
    ) -> Result<bool, Cancelled> {
        let machine = self.clearance.machine;
        let options = self.report.limits;
        if self.report.intervals_tested >= options.max_intervals {
            self.flag(FindingKind::BudgetExceeded, segment.source, Some(start));
            return Ok(false);
        }
        self.report.intervals_tested += 1;
        self.runner.work(
            1,
            "weld-machine-interval",
            self.report.intervals_tested as u64,
            options.max_intervals as u64,
        )?;
        let axes: Vec<_> = start
            .axes
            .iter()
            .zip(&end.axes)
            .map(|(a, b)| a * 0.5 + b * 0.5)
            .collect();
        let fraction = (start.fraction + end.fraction) * 0.5;
        let frame = machine
            .forward_checked(&axes)
            .expect("interpolation of limited axis values");
        let mut mid = Sample {
            fraction,
            axes,
            frame,
        };
        let max_step_exceeded = start
            .axes
            .iter()
            .zip(&end.axes)
            .enumerate()
            .any(|(i, (a, b))| {
                let limit = if machine.is_rotary(i) {
                    options.max_rotary_step_deg
                } else {
                    options.max_linear_step_mm
                };
                (a - b).abs() > limit
            });
        let desired = segment.desired.map(|(a, b)| interpolate(a, b, fraction));
        let pose_exceeded =
            desired.is_some_and(|target| !options.pose.matches(mid.frame.tcp, target));
        let contact = self
            .clearance
            .check(&mid.frame, &start.axes, &end.axes, self.runner)?;
        let may_touch = contact
            .as_ref()
            .is_some_and(|contact| contact.point.is_none());
        let subdivision_needed = pose_exceeded || max_step_exceeded || may_touch;
        // Keep bounded work and a declared spatial resolution for clearance
        // cases where the midpoint has no definite witness.
        let moving = start.axes != end.axes;
        if subdivision_needed && depth < 10 && (moving || pose_exceeded) {
            if let Some(target) = desired {
                let Some(refined) = self.solve(target, &start.axes, fraction, segment.source)
                else {
                    return Ok(false);
                };
                mid = refined;
            }
            return Ok(self.interval(segment, start, &mid, depth + 1)?
                && self.interval(segment, &mid, end, depth + 1)?);
        }
        if let Some(contact) = contact {
            let blocked = self.contact(segment, &mid, contact);
            if blocked {
                return Ok(false);
            }
        } else {
            self.report.intervals_clear += 1;
        }
        if pose_exceeded || max_step_exceeded {
            self.issue(location(FindingKind::UnresolvedMotion, Some(segment.source), Some(&mid)), None);
            return Ok(false);
        }
        if let Err(error) = machine.check_singularity(&mid.frame, options.pose) {
            self.flag(FindingKind::Kinematics { error }, segment.source, Some(&mid));
            return Ok(false);
        }
        let seconds = segment.seconds.map(|v| v * (end.fraction - start.fraction));
        if let Some(time) = seconds {
            for (axis, (a, b)) in machine
                .limits()
                .into_iter()
                .zip(start.axes.iter().zip(&end.axes))
            {
                let required = (b - a).abs() / time;
                if required.is_finite() && required > axis.speed * (1.0 + 1e-9) {
                    let kind = FindingKind::AxisSpeed {
                        axis: axis.name.clone(),
                        required,
                        maximum: axis.speed,
                    };
                    self.flag(kind, segment.source, Some(&mid));
                    return Ok(false);
                }
                if !required.is_finite() {
                    self.flag(FindingKind::MissingTiming, segment.source, Some(&mid));
                    return Ok(false);
                }
            }
        }
        self.trace.checked(start.fraction, &start.axes, start.frame.tcp);
        self.trace.checked(end.fraction, &end.axes, end.frame.tcp);
        self.report.resolved.push(Resolved::Move {
            source: segment.source.clone(),
            from_fraction: start.fraction,
            fraction: end.fraction,
            axes: end.axes.clone(),
            seconds,
        });
        Ok(true)
    }

    fn contact(&mut self, segment: &Segment<'_>, mid: &Sample, contact: Contact) -> bool {
        let blocked = contact.point.is_some();
        let kind = match contact.point {
            Some(point_in_base) => FindingKind::Collision {
                link: contact.link,
                obstacle: contact.obstacle,
                point_in_base,
            },
            None => FindingKind::ClearanceUnverified {
                link: contact.link,
                obstacle: contact.obstacle,
            },
        };
        // Keep the first unresolved interval of a named pair on each leg.
        if blocked
            || !self
                .report
                .findings
                .iter()
                .any(|f| f.source.as_ref() == Some(segment.source) && f.detail == kind)
        {
            self.flag(kind, segment.source, Some(mid));
        }
        blocked
    }
}
