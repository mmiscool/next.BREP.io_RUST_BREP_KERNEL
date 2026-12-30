//! Fixture checks at a stationary deposition pose. Exact geometry is consulted
//! for contact and gap; conservative envelopes prove separation over rotation.
use super::check::{open_obstacles, update_status, validated_links};
use super::links::{LinkChecks, Obstacles};
use super::solid_pairs::{sample_pair, Margin, PairResult, SolidAt, MAX_EXACT_CHECKS_PER_PHASE};
use super::{
    positioner_pose, DepositMotion, DepositedBead, Finding, FindingKind, FixtureClearance, Frame, MachineLinkClearance, MotionSource, Phase, PhaseReport,
    Role, Status, WeldMachine,
};
use crate::cancel::Cancelled;
use crate::kernel_adapter::{snapshot_from_bodies, solid_clearance, BodyInput};
use crate::model::{Bounds3, Link, LinkSolid, Point3, RigidTransform, RotaryAxis};
use crate::{Runner, Tolerance};
use brep_kernel::BrepSolid;
use std::{collections::VecDeque, ops::Range};

pub(super) const CHORD_MM: f64 = 0.02;
const MIN_STEP_DEG: f64 = 0.01;

pub struct FixtureBody {
    pub name: String,
    pub carried: bool,
    pub solid: Option<BrepSolid>,
}

pub struct PositionerGeometry<'a> {
    pub fixtures: &'a [FixtureBody],
    pub stock: &'a [FixtureBody],
    pub missing_stock: &'a [String],
    pub registration: RigidTransform,
    pub beads: &'a [DepositedBead<'a>],
}

pub(super) struct RotaryBead {
    pub body: Body,
    pub active: Range<usize>,
    pub motion: Option<DepositMotion>,
}

impl RotaryBead {
    pub(super) fn own_at(&self, station: usize) -> Option<&DepositMotion> {
        self.motion.as_ref().filter(|_| station.checked_add(1) == Some(self.active.start))
    }
}

pub(super) struct Body {
    pub name: String,
    exact: BrepSolid,
    bounds: Bounds3,
    radius: f64,
    deposit_radius: Option<f64>,
}

impl Body {
    fn new(
        name: String,
        exact: BrepSolid,
        radius: f64,
        axis: &RotaryAxis,
        direction: Point3,
    ) -> Result<Self, String> {
        let (bounds, guarded_radius) =
            solid_clearance::control_envelope(&exact, axis.origin, direction)?;
        Ok(Self {
            name,
            exact,
            bounds,
            radius: radius.max(guarded_radius),
            deposit_radius: None,
        })
    }

    fn torch(
        solid: &LinkSolid,
        pose: RigidTransform,
        axis: &RotaryAxis,
        direction: Point3,
    ) -> Result<Self, String> {
        let exact = solid_clearance::link_shape(&solid.shape)?;
        Self::new(
            solid.name.clone(),
            solid_clearance::transform(&exact, pose)?,
            0.,
            axis,
            direction,
        )
    }
}

fn prepare(
    fixture: &FixtureBody,
    registration: RigidTransform,
    axis: &RotaryAxis,
    direction: Point3,
    runner: &mut Runner<'_>,
) -> Result<Result<Body, String>, Cancelled> {
    runner.token().check()?;
    let Some(exact) = &fixture.solid else {
        return Ok(Err("exact model solid unavailable".into()));
    };
    Ok(prepare_body(&fixture.name, exact, registration, axis, direction, runner)?
        .map(|(body, _)| body))
}

pub(super) fn prepare_body(
    name: &str,
    exact: &BrepSolid,
    registration: RigidTransform,
    axis: &RotaryAxis,
    direction: Point3,
    runner: &mut Runner<'_>,
) -> Result<Result<(Body, f64), String>, Cancelled> {
    runner.token().check()?;
    let mesh = match snapshot_from_bodies(
        &[BodyInput {
            name,
            solid: exact,
            protected_only: true,
        }],
        CHORD_MM,
        Tolerance::default(),
    ) {
        Ok(mesh) => mesh,
        Err(e) => return Ok(Err(e.to_string())),
    };
    if mesh.is_empty() || !open_obstacles(&mesh, runner)?.is_empty() {
        return Ok(Err("clearance shell is missing or open".into()));
    }
    let mut radius: f64 = 0.;
    let mut local_radius: f64 = 0.;
    for point in mesh.triangles.iter().flat_map(|triangle| triangle.vertices()) {
        local_radius = local_radius.max(point.length());
        radius = radius.max(
            registration.apply_point(point).sub(axis.origin).cross(direction).length()
        );
    }
    Ok(solid_clearance::transform(exact, registration)
        .and_then(|exact| Body::new(name.into(), exact, radius, axis, direction))
        .map(|body| (body, local_radius)))
}

pub(super) struct Pair<'a> {
    pub moving_or_tool: &'a Body,
    pub obstacle: &'a Body,
    pub rotate_first: bool,
    pub rotate_second: bool,
    pub deposit: Option<&'a DepositMotion>,
}

pub(super) struct Limits<'a> {
    pub axis: &'a RotaryAxis,
    pub clearance: f64,
    pub numerical: f64,
    pub interval_budget: usize,
}

pub(super) struct SweepFinding {
    pub fraction: f64,
    pub angle: f64,
    pub result: PairResult,
}

#[derive(Default)]
pub(super) struct Intervals {
    pub tested: usize,
    pub clear: usize,
}

impl<'a> Pair<'a> {
    fn rotates(&self) -> bool {
        self.rotate_first || self.rotate_second
    }

    pub fn sample(
        &self,
        poses: [Option<RigidTransform>; 2],
        growth: f64,
        limits: &Limits<'_>,
        remaining_exact: &mut usize,
    ) -> PairResult {
        self.sample_interval(poses, growth, limits, remaining_exact, [1., 1.])
    }

    fn sample_interval(
        &self,
        poses: [Option<RigidTransform>; 2],
        growth: f64,
        limits: &Limits<'_>,
        remaining_exact: &mut usize,
        progress: [f64; 2],
    ) -> PairResult {
        let at = |body: &'a Body, pose| SolidAt {
            solid: &body.exact,
            bounds: body.bounds,
            pose,
        };
        let [a_pose, b_pose] = poses;
        let pair = [at(self.moving_or_tool, a_pose), at(self.obstacle, b_pose)];
        let margin = Margin { clearance: limits.clearance, numerical: limits.numerical, tessellation: CHORD_MM };
        let mut result = match self.deposit {
            Some(motion) => super::own_deposit::sample(motion, progress, pair, growth, margin, remaining_exact),
            None => sample_pair(pair, growth, margin, remaining_exact),
        };
        if let PairResult::Breach { witness, .. } = &mut result {
            *witness = witness.map(|p| b_pose.map_or(p, |pose| pose.inverse().apply_point(p)));
        }
        result
    }

    pub fn review(
        &self,
        [start, end]: [f64; 2],
        fixed_poses: [Option<RigidTransform>; 2],
        limits: &Limits<'_>,
        intervals: &mut Intervals,
        remaining_exact: &mut usize,
        runner: &mut Runner<'_>,
    ) -> Result<Option<SweepFinding>, Cancelled> {
        let sweep = end - start;
        let radius = [
            (self.rotate_first, self.moving_or_tool.radius),
            (self.rotate_second, self.obstacle.radius),
        ].into_iter().filter(|(rotates, _)| *rotates).map(|(_, radius)| radius + CHORD_MM).sum::<f64>();
        let mut pending = VecDeque::from([[0., 0.]]);
        if self.deposit.is_some() && !self.rotate_first && self.rotate_second {
            let axis = limits.axis;
            let bounds = fixed_poses[0].map_or(self.moving_or_tool.bounds,
                |pose| pose.apply_bounds(&self.moving_or_tool.bounds));
            let direction = axis.direction.normalized().expect("verified rotary axis");
            let inner = bounds.center().sub(axis.origin).cross(direction).length()
                - bounds.diagonal() * 0.5;
            let outer = self.obstacle.deposit_radius.unwrap_or(self.obstacle.radius);
            if inner > outer + limits.clearance + limits.numerical + CHORD_MM {
                if intervals.tested >= limits.interval_budget {
                    return Ok(Some(SweepFinding { fraction: 0., angle: start, result: PairResult::IntervalBudgetExceeded }));
                }
                runner.work(1, "weld-deposit-radial-clearance", intervals.tested as u64, limits.interval_budget as u64)?;
                intervals.tested += 1;
                intervals.clear += 1;
                return Ok(None);
            }
        }
        if self.deposit.is_some() {
            pending.extend([[1., 1.], [0., 1.]]);
        } else if self.rotates() {
            pending.extend([[0., 1.], [1., 1.]]);
        }
        let mut unresolved = None;
        while let Some([from, to]) = pending.pop_front() {
            let fraction = (from + to) * 0.5;
            let angle = start + sweep * fraction;
            let finding = |result| SweepFinding { fraction, angle, result };
            if intervals.tested == limits.interval_budget {
                return Ok(Some(unresolved.unwrap_or_else(|| {
                    finding(PairResult::IntervalBudgetExceeded)
                })));
            }
            intervals.tested += 1;
            runner.work(
                1,
                "weld-fixture-interval",
                intervals.tested as u64,
                limits.interval_budget as u64,
            )?;
            let span = sweep.abs() * (to - from);
            let quarter_turn = (span * 0.25).to_radians().min(std::f64::consts::FRAC_PI_2);
            let growth = 2. * radius * quarter_turn.sin();
            let motion =
                positioner_pose(limits.axis, angle.rem_euclid(360.)).expect("verified rotary axis");
            let poses = [
                self.rotate_first.then_some(motion).or(fixed_poses[0]),
                self.rotate_second.then_some(motion).or(fixed_poses[1]),
            ];
            match self.sample_interval(poses, growth, limits, remaining_exact, [from, to]) {
                PairResult::Separate => intervals.clear += 1,
                PairResult::ExactBudgetExceeded => {
                    unresolved.get_or_insert_with(|| finding(PairResult::ExactBudgetExceeded));
                }
                PairResult::IntervalBudgetExceeded => unreachable!("a sample does not spend intervals"),
                result @ PairResult::Possible(_) if span <= MIN_STEP_DEG => {
                    unresolved.get_or_insert_with(|| finding(result));
                }
                PairResult::Possible(_) => {
                    pending.push_back([from, fraction]);
                    pending.push_back([fraction, to]);
                }
                result @ PairResult::Breach { .. } => return Ok(Some(finding(result))),
            }
        }
        Ok(unresolved)
    }

    fn fixture_finding(&self, pass: &str, angle_deg: f64, observation: PairResult) -> Option<FindingKind> {
        let unverified = |reason| FindingKind::FixtureClearanceUnverified {
            pass: pass.into(),
            moving_or_tool: self.moving_or_tool.name.clone(),
            obstacle: self.obstacle.name.clone(),
            angle_deg,
            reason,
        };
        Some(match observation {
            PairResult::Separate => return None,
            PairResult::Possible(reason) => unverified(reason),
            PairResult::ExactBudgetExceeded => unverified("exact fixture query budget exhausted".into()),
            PairResult::IntervalBudgetExceeded => unverified("clearance interval budget exhausted".into()),
            PairResult::Breach { gap, volume, witness } => FindingKind::FixtureClearanceBreach {
                pass: pass.into(),
                moving_or_tool: self.moving_or_tool.name.clone(),
                first_carried: self.rotate_first,
                obstacle: self.obstacle.name.clone(),
                obstacle_carried: self.rotate_second,
                angle_deg,
                gap_mm: gap,
                overlap_mm3: volume,
                point_at_obstacle_zero_in_base: witness,
            },
        })
    }
}

/// Extend a completed positioner review with fixed and carried fixture checks.
pub fn check_positioner_fixtures(
    machine: &WeldMachine,
    torch_solids: &[LinkSolid],
    geometry: PositionerGeometry<'_>,
    phase: &Phase,
    report: &mut PhaseReport,
    runner: &mut Runner<'_>,
) -> Result<(), Cancelled> {
    if validated_links(machine, torch_solids).is_err() {
        return Ok(());
    }
    let Some(review) = report.positioner.as_mut() else {
        return Ok(());
    };
    let passes = &phase.positioner_passes;
    let axis = machine.positioner.as_ref().expect("verified positioner");
    let direction = axis
        .direction
        .normalized()
        .expect("verified axis direction");
    let mut beads = Vec::new();
    for bead in geometry.beads {
        runner.token().check()?;
        let prepared = match bead.solid {
            Ok(exact) => match super::deposited::validate_solid(exact)
                .and_then(|()| solid_clearance::control_envelope(exact, Point3::ZERO, Point3::Z)) {
                Ok((bounds, _)) => prepare_body(bead.name.unwrap_or(bead.pass), exact, geometry.registration, axis, direction, runner)?
                    .map(|(body, _)| (body, bounds.max.sub(bounds.min))),
                Err(reason) => Err(reason),
            },
            Err(reason) => Err(reason.into()),
        };
        let extent = prepared.map(|(mut body, size)| {
            if bead.motion.is_some() {
                body.deposit_radius = solid_clearance::deposit_radius(&body.exact, axis.origin, direction);
            }
            beads.push(RotaryBead {
                body,
                active: bead.active.clone(),
                motion: bead.motion.map(|motion| motion.transformed(geometry.registration)),
            });
            size
        });
        report.deposited_beads.push(bead.coverage(extent));
    }
    let mut fixed = Vec::new();
    let mut carried = Vec::new();
    let mut missing = Vec::new();
    for fixture in geometry.fixtures {
        match prepare(fixture, geometry.registration, axis, direction, runner)? {
            Ok(body) if fixture.carried => carried.push(body),
            Ok(body) => fixed.push(body),
            Err(reason) => missing.push(format!("{}: {reason}", fixture.name)),
        }
    }
    let new_summary = |exact_check_budget| FixtureClearance {
        status: Status::Checked,
        fixed: geometry.fixtures
            .iter()
            .filter(|f| !f.carried)
            .map(|f| f.name.clone())
            .collect(),
        carried: geometry.fixtures
            .iter()
            .filter(|f| f.carried)
            .map(|f| f.name.clone())
            .collect(),
        pairs: 0,
        intervals_tested: 0,
        intervals_clear: 0,
        exact_checks: 0,
        exact_check_budget,
        tessellation_deviation_mm: CHORD_MM,
    };
    // A solid interference query can cost far more than an envelope test.
    let mut exact_budget = report.limits.max_intervals.min(MAX_EXACT_CHECKS_PER_PHASE);
    for (index, (pass, checked)) in passes.iter().zip(&mut review.passes).enumerate() {
        let active_beads = beads.iter().filter(|bead| bead.active.contains(&index)).map(|bead| &bead.body);
        let own = beads.iter().filter_map(|bead| bead.own_at(index).map(|motion| (&bead.body, motion)));
        if geometry.fixtures.is_empty() && active_beads.clone().next().is_none() && own.clone().next().is_none() {
            continue;
        }
        let mut summary = new_summary(exact_budget);
        let source = MotionSource {
            weld: pass.weld.clone(),
            role: Role::Deposit,
            leg: index,
            from_weld: None,
        };
        let mut findings = Vec::new();
        let mut push = |fraction, detail| {
            findings.push(Finding {
                detail,
                source: Some(source.clone()),
                fraction,
                tip_in_base: Some(pass.crown.translation),
            })
        };
        for name in &missing {
            push(0., FindingKind::MissingGeometry { name: name.clone() });
        }
        let mut torch = Vec::new();
        for solid in torch_solids.iter().filter(|solid| solid.link == Link::Tool) {
            match Body::torch(solid, pass.crown, axis, direction) {
                Ok(body) => torch.push(body),
                Err(e) => push(
                    0.,
                    FindingKind::MissingGeometry {
                        name: format!("{}: {e}", solid.name),
                    },
                ),
            }
        }
        if torch.is_empty() {
            push(
                0.,
                FindingKind::MissingGeometry {
                    name: "torch solids for fixture clearance".into(),
                },
            );
        }
        let interval_budget = report
            .limits
            .max_intervals
            .saturating_sub(report.intervals_tested);
        let limits = Limits {
            axis,
            clearance: machine.clearance_mm,
            numerical: Tolerance::default().distance_eps,
            interval_budget,
        };
        let fixed_pairs = torch
            .iter()
            .map(|body| (body, false))
            .chain(carried.iter().map(|body| (body, true)))
            .flat_map(|(body, rotate_first)| {
                fixed.iter().map(move |obstacle| Pair {
                    moving_or_tool: body,
                    obstacle,
                    rotate_first,
                    rotate_second: false,
                    deposit: None,
                })
            });
        let rotating_pairs = torch.iter().flat_map(|body| {
            carried.iter().chain(active_beads.clone()).map(|obstacle| (obstacle, None))
                .chain(own.clone().map(|(obstacle, motion)| (obstacle, Some(motion))))
                .map(move |(obstacle, deposit)| Pair {
                moving_or_tool: body,
                obstacle,
                rotate_first: false,
                rotate_second: true,
                deposit,
            })
        });
        let mut intervals = Intervals::default();
        for pair in fixed_pairs.chain(rotating_pairs) {
            summary.pairs += 1;
            if let Some(result) =
                pair.review([checked.start_deg, checked.end_deg], [None, None], &limits, &mut intervals, &mut exact_budget, runner)?
            {
                if let Some(detail) = pair.fixture_finding(&pass.key, result.angle, result.result) {
                    push(result.fraction, detail);
                }
            }
        }
        summary.intervals_tested = intervals.tested;
        summary.intervals_clear = intervals.clear;
        summary.exact_checks = summary.exact_check_budget - exact_budget;
        if findings.iter().any(|f| !f.is_unverified()) {
            summary.status = Status::Blocked;
        } else if !findings.is_empty() {
            summary.status = Status::Unverified;
        }
        report.intervals_tested += summary.intervals_tested;
        report.intervals_clear += summary.intervals_clear;
        report.findings.extend(findings);
        checked.fixture_clearance = Some(summary);
    }
    if !geometry.fixtures.is_empty() {
        report.declaration = format!(
        "Offline positioner and stationary crown review with declared stock, torch and fixtures. Fixture distances are measured on exact solids. Tessellation deviation is included in the interval margin. {} Clearance outside the declared pairs remains unverified.",
        super::reach::REACH_DECLARATION,
        );
    }
    let mut stock = Vec::new();
    missing.extend_from_slice(geometry.missing_stock);
    for body in geometry.stock {
        match prepare(body, geometry.registration, axis, direction, runner)? {
            Ok(body) => stock.push(body),
            Err(reason) => missing.push(format!("{}: {reason}", body.name)),
        }
    }
    if geometry.stock.is_empty() {
        missing.push("modeled pipe stock is unavailable".into());
    }
    let links = LinkChecks::new(
        machine, torch_solids, missing.clone(), report.limits.max_intervals,
        passes.iter().any(|pass| pass.unwind_before.is_some()), runner,
    )?;
    links.crown(passes, report, Obstacles { fixed: &fixed, carried: &carried, stock: &stock, beads: &beads, station: 0 }, runner)?;
    report.declaration.push_str(
        " Declared machine link coverage includes pipe stock, fixtures and non-adjacent arm links.",
    );
    if !geometry.beads.is_empty() {
        report.declaration.push(' ');
        report.declaration.push_str(super::deposited::EXCLUSION);
    }
    let mut tools = Vec::new();
    for solid in torch_solids.iter().filter(|solid| solid.link == Link::Tool) {
        match Body::torch(solid, RigidTransform::identity(), axis, direction) {
            Ok(body) => tools.push((body, super::clearance::shape_radius(&solid.shape))),
            Err(reason) => missing.push(format!("{}: {reason}", solid.name)),
        }
    }
    if tools.is_empty() {
        missing.push("declared torch solids are unavailable".into());
    }
    let mut clearance = HeldClearance {
        machine,
        tools,
        fixed,
        carried,
        stock,
        beads,
        station: 0,
        links,
        missing,
        exact_budget: report.limits.max_intervals.min(MAX_EXACT_CHECKS_PER_PHASE),
    };
    super::held::check(phase, report, &mut clearance, geometry.beads, runner)?;
    update_status(report);
    Ok(())
}

pub(super) struct HeldClearance<'a> {
    pub machine: &'a WeldMachine,
    tools: Vec<(Body, f64)>,
    fixed: Vec<Body>,
    carried: Vec<Body>,
    stock: Vec<Body>,
    beads: Vec<RotaryBead>,
    pub station: usize,
    pub links: LinkChecks<'a>,
    pub missing: Vec<String>,
    exact_budget: usize,
}

pub(super) struct ParkedClearance {
    pub findings: Vec<(f64, FindingKind)>,
    pub intervals: Intervals,
    pub links: MachineLinkClearance,
}

impl HeldClearance<'_> {
    pub fn parked_turn(
        &mut self,
        pass: &str,
        angles: [f64; 2],
        frame: &Frame,
        interval_budget: usize,
        runner: &mut Runner<'_>,
    ) -> Result<ParkedClearance, Cancelled> {
        let limits = Limits {
            axis: self.machine.positioner.as_ref().expect("verified positioner"),
            clearance: self.machine.clearance_mm,
            numerical: Tolerance::default().distance_eps,
            interval_budget,
        };
        let obstacles = Obstacles { fixed: &self.fixed, carried: &self.carried, stock: &self.stock, beads: &self.beads, station: self.station };
        let mut intervals = Intervals::default();
        let mut findings = Vec::new();
        let fixed = &self.fixed;
        let carried = &self.carried;
        let stock = &self.stock;
        let torch_pairs = self.tools.iter().flat_map(|(tool, _)| {
            fixed.iter().map(|body| (body, false)).chain(carried.iter().chain(stock).chain(obstacles.bead_bodies()).map(|body| (body, true)))
                .map(move |(body, carried)| (Pair {
                    moving_or_tool: tool,
                    obstacle: body,
                    rotate_first: false,
                    rotate_second: carried,
                    deposit: None,
                }, Some(frame.tcp)))
        });
        let fixture_pairs = carried.iter().chain(stock).flat_map(|moving| fixed.iter().map(move |fixed| (Pair {
            moving_or_tool: moving,
            obstacle: fixed,
            rotate_first: true,
            rotate_second: false,
            deposit: None,
        }, None)));
        for (pair, tool_pose) in torch_pairs.chain(fixture_pairs) {
            let Some(hit) = pair.review(
                angles, [tool_pose, None], &limits, &mut intervals, &mut self.exact_budget, runner,
            )? else { continue };
            let exhausted = matches!(hit.result, PairResult::IntervalBudgetExceeded);
            if let Some(detail) = pair.fixture_finding(pass, hit.angle, hit.result) {
                findings.push((hit.fraction, detail));
            }
            if exhausted {
                break;
            }
        }
        let (link_findings, links) = self.links.sweep(
            pass, angles, frame, obstacles, true, false, &limits, &mut intervals, &mut self.exact_budget, runner,
        )?;
        findings.extend(link_findings);
        Ok(ParkedClearance { findings, intervals, links })
    }

    pub fn can_refine(&self, machine_link: bool) -> bool {
        if machine_link {
            self.links.can_refine()
        } else {
            self.exact_budget > 0
        }
    }

    pub fn sample(
        &mut self,
        pass: &str,
        angle_deg: f64,
        frame: &Frame,
        axes: [&[f64]; 2],
        runner: &mut Runner<'_>,
    ) -> Result<Option<FindingKind>, Cancelled> {
        let torch = self.sample_torch(pass, angle_deg, frame.tcp, axes, runner)?;
        if matches!(torch, Some(FindingKind::FixtureClearanceBreach { .. })) {
            return Ok(torch);
        }
        let obstacles = Obstacles { fixed: &self.fixed, carried: &self.carried, stock: &self.stock, beads: &self.beads, station: self.station };
        let link = self.links.held(pass, angle_deg, frame, axes, obstacles, runner)?;
        if matches!(link, Some(FindingKind::MachineLinkClearanceBreach { .. })) {
            return Ok(link);
        }
        Ok(torch.or(link))
    }

    fn sample_torch(
        &mut self,
        pass: &str,
        angle_deg: f64,
        torch_pose: RigidTransform,
        axes: [&[f64]; 2],
        runner: &mut Runner<'_>,
    ) -> Result<Option<FindingKind>, Cancelled> {
        let axis = self.machine.positioner.as_ref().expect("verified positioner");
        let motion = positioner_pose(axis, angle_deg.rem_euclid(360.))
            .expect("verified held index");
        let limits = Limits {
            axis,
            clearance: self.machine.clearance_mm,
            numerical: Tolerance::default().distance_eps,
            interval_budget: 0,
        };
        let mut uncertain = None;
        let obstacles = Obstacles { fixed: &self.fixed, carried: &self.carried, stock: &self.stock, beads: &self.beads, station: self.station };
        for (tool, radius) in &self.tools {
            let growth = super::clearance::motion_bound(
                self.machine, Link::Tool, *radius, axes[0], axes[1],
            );
            if !growth.is_finite() {
                return Ok(Some(FindingKind::PositionerMotionUnverified {
                    pass: pass.into(),
                    angle_deg,
                    reason: format!("{}: torch motion exceeds the numeric range", tool.name),
                }));
            }
            for (body, carried) in self.fixed.iter().map(|body| (body, false))
                .chain(self.carried.iter().chain(&self.stock).chain(obstacles.bead_bodies()).map(|body| (body, true)))
            {
                runner.token().check()?;
                let pair = Pair {
                    moving_or_tool: tool,
                    obstacle: body,
                    rotate_first: false,
                    rotate_second: carried,
                    deposit: None,
                };
                let measured = pair.sample(
                    [Some(torch_pose), carried.then_some(motion)],
                    growth,
                    &limits,
                    &mut self.exact_budget,
                );
                if let Some(finding) = pair.fixture_finding(pass, angle_deg, measured) {
                    if matches!(finding, FindingKind::FixtureClearanceBreach { .. }) {
                        return Ok(Some(finding));
                    }
                    uncertain.get_or_insert(finding);
                }
            }
        }
        Ok(uncertain)
    }
}
