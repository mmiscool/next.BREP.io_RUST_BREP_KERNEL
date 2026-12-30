//! Exact clearance of declared machine envelopes for rotating pipe phases.
use super::clearance::{motion_bound, shape_radius};
use super::workholding::{
    prepare_body, Body, Intervals, Limits, Pair, RotaryBead, CHORD_MM,
};
use super::solid_pairs::{arm_self_pair, PairResult, MAX_EXACT_CHECKS_PER_PHASE};
use super::{
    positioner_pose, CrownReach, Finding, FindingKind, Frame, MachineLinkClearance,
    MachineLinkCoverage, MachineLinkObstacle, MotionSource, PhaseReport, PositionerPass, Profile,
    Role, Status, WeldMachine,
};
use crate::cancel::Cancelled;
use crate::kernel_adapter::solid_clearance;
use crate::model::{Link, LinkSolid, RigidTransform};
use crate::{Runner, Tolerance};

struct Envelope {
    link: Link,
    body: Body,
    radius: f64,
}

impl Envelope {
    fn pose(&self, frame: &Frame) -> RigidTransform {
        match self.link {
            Link::Base => RigidTransform::identity(),
            Link::Joint { index } => frame.links[index],
            Link::Tool => frame.tcp,
            Link::Part => unreachable!("workpieces are obstacles"),
        }
    }
}

#[derive(Clone, Copy)]
pub(super) struct Obstacles<'a> {
    pub fixed: &'a [Body],
    pub carried: &'a [Body],
    pub stock: &'a [Body],
    pub beads: &'a [RotaryBead],
    pub station: usize,
}

impl<'a> Obstacles<'a> {
    fn bodies(self) -> impl Iterator<Item = (&'a Body, MachineLinkObstacle)> {
        self.fixed
            .iter()
            .map(|body| (body, MachineLinkObstacle::FixedFixture))
            .chain(
                self.carried
                    .iter()
                    .map(|body| (body, MachineLinkObstacle::CarriedFixture)),
            )
            .chain(
                self.stock
                    .iter()
                    .map(|body| (body, MachineLinkObstacle::Stock)),
            )
            .chain(self.bead_bodies().map(|body| (body, MachineLinkObstacle::DepositedBead)))
    }

    pub(super) fn bead_bodies(self) -> impl Iterator<Item = &'a Body> {
        self.beads.iter().filter(move |bead| bead.active.contains(&self.station)).map(|bead| &bead.body)
    }
}

fn is_carried(kind: MachineLinkObstacle) -> bool {
    matches!(
        kind,
        MachineLinkObstacle::CarriedFixture | MachineLinkObstacle::Stock | MachineLinkObstacle::DepositedBead
    )
}

pub(super) struct LinkChecks<'a> {
    machine: &'a WeldMachine,
    envelopes: Vec<Envelope>,
    self_pairs: Vec<(usize, usize)>,
    coverage: MachineLinkCoverage,
    held_exact: usize,
    held_intervals: Intervals,
}

#[derive(Clone, Copy)]
pub(super) struct HeldCounts {
    exact_remaining: usize,
    tested: usize,
    clear: usize,
}

impl<'a> LinkChecks<'a> {
    pub fn new(
        machine: &'a WeldMachine,
        solids: &[LinkSolid],
        mut missing: Vec<String>,
        max_intervals: usize,
        include_base: bool,
        runner: &mut Runner<'_>,
    ) -> Result<Self, Cancelled> {
        let axis = machine.positioner.as_ref().expect("verified positioner");
        let direction = axis
            .direction
            .normalized()
            .expect("verified axis direction");
        let arm = matches!(machine.profile, Profile::Articulated { .. });
        let mut envelopes = Vec::new();
        for solid in solids.iter().filter(|solid| {
            matches!(solid.link, Link::Joint { .. })
                || solid.link == Link::Base && (arm || include_base)
                || arm && solid.link == Link::Tool
        }) {
            let exact = match solid_clearance::link_shape(&solid.shape) {
                Ok(exact) => exact,
                Err(reason) => {
                    missing.push(format!("{}: {reason}", solid.name));
                    continue;
                }
            };
            match prepare_body(
                &solid.name,
                &exact,
                RigidTransform::identity(),
                axis,
                direction,
                runner,
            )? {
                Ok((body, tessellated_radius)) => envelopes.push(Envelope {
                    link: solid.link,
                    body,
                    // The analytic bound guards the mesh and the chord allowance
                    // travels with the link through every joint sweep.
                    radius: tessellated_radius.max(shape_radius(&solid.shape)) + CHORD_MM,
                }),
                Err(reason) => missing.push(format!("{}: {reason}", solid.name)),
            }
        }
        let axes = machine.limits();
        let expected_joints = axes
            .iter()
            .enumerate()
            .map(|(index, axis)| (Link::Joint { index }, axis.name.as_str()));
        let expected_ends = arm
            .then_some([
                (Link::Base, "arm base"),
                (Link::Tool, "torch for self-clearance"),
            ])
            .into_iter()
            .flatten();
        for (link, name) in expected_joints.chain(expected_ends) {
            if !envelopes.iter().any(|envelope| envelope.link == link) {
                missing.push(format!("{name}: no usable link envelope"));
            }
        }
        let mut self_pairs = Vec::new();
        if arm {
            for (i, first) in envelopes.iter().enumerate() {
                for (j, second) in envelopes.iter().enumerate().skip(i + 1) {
                    if arm_self_pair(first.link, second.link, axes.len()) {
                        self_pairs.push((i, j));
                    }
                }
            }
        }
        let coverage = MachineLinkCoverage {
            links: envelopes
                .iter()
                .map(|item| item.body.name.clone())
                .collect(),
            missing,
            self_pairs: self_pairs.len(),
            tessellation_deviation_mm: CHORD_MM,
        };
        Ok(Self {
            machine,
            envelopes,
            self_pairs,
            coverage,
            held_exact: max_intervals.min(MAX_EXACT_CHECKS_PER_PHASE),
            held_intervals: Intervals::default(),
        })
    }

    fn limits(&self, interval_budget: usize) -> Limits<'a> {
        Limits {
            axis: self
                .machine
                .positioner
                .as_ref()
                .expect("verified positioner"),
            clearance: self.machine.clearance_mm,
            numerical: Tolerance::default().distance_eps,
            interval_budget,
        }
    }

    pub fn can_refine(&self) -> bool {
        self.held_exact > 0
    }

    pub fn held_counts(&self) -> HeldCounts {
        HeldCounts {
            exact_remaining: self.held_exact,
            tested: self.held_intervals.tested,
            clear: self.held_intervals.clear,
        }
    }

    pub fn held_report(
        &self,
        before: HeldCounts,
        leg_status: &Status,
        blocked: bool,
    ) -> MachineLinkClearance {
        let tested = self.held_intervals.tested - before.tested;
        MachineLinkClearance {
            status: if blocked {
                Status::Blocked
            } else if *leg_status == Status::Checked
                && self.coverage.missing.is_empty()
                && tested > 0
            {
                Status::Checked
            } else {
                Status::Unverified
            },
            intervals_tested: tested,
            intervals_clear: self.held_intervals.clear - before.clear,
            exact_checks: before.exact_remaining - self.held_exact,
        }
    }

    pub fn sweep(
        &self,
        pass: &str,
        angles: [f64; 2],
        frame: &Frame,
        obstacles: Obstacles<'_>,
        include_base: bool,
        depositing: bool,
        limits: &Limits<'_>,
        intervals: &mut Intervals,
        remaining_exact: &mut usize,
        runner: &mut Runner<'_>,
    ) -> Result<(Vec<(f64, FindingKind)>, MachineLinkClearance), Cancelled> {
        let before = (intervals.tested, intervals.clear, *remaining_exact);
        let mut findings = Vec::new();
        let external = self.envelopes.iter().filter(|link| {
            matches!(link.link, Link::Joint { .. }) || include_base && link.link == Link::Base
        }).flat_map(|link| {
            obstacles.bodies().map(move |(body, kind)| (link, body, kind, None, None))
                .chain(obstacles.beads.iter().filter_map(move |bead| {
                    let motion = depositing.then(|| bead.own_at(obstacles.station)).flatten()?;
                    Some((link, &bead.body, MachineLinkObstacle::DepositedBead, None, Some(motion)))
                }))
        });
        let internal = self.self_pairs.iter().map(|&(i, j)| {
            let [a, b] = [&self.envelopes[i], &self.envelopes[j]];
            (a, &b.body, MachineLinkObstacle::MachineLink, Some(b.pose(frame)), None)
        });
        for (link, body, kind, pose, deposit) in external.chain(internal) {
            let pair = Pair {
                moving_or_tool: &link.body,
                obstacle: body,
                rotate_first: false,
                rotate_second: is_carried(kind),
                deposit,
            };
            let Some(hit) = pair.review(
                angles, [Some(link.pose(frame)), pose], limits, intervals, remaining_exact, runner,
            )? else { continue };
            let exhausted = matches!(hit.result, PairResult::IntervalBudgetExceeded);
            if let Some(detail) = finding(&pair, pass, hit.angle, kind, pose, hit.result) {
                findings.push((hit.fraction, detail));
            }
            if exhausted {
                break;
            }
        }
        let tested = intervals.tested - before.0;
        let status = if findings.iter().any(|(_, detail)| matches!(detail, FindingKind::MachineLinkClearanceBreach { .. })) {
            Status::Blocked
        } else if findings.is_empty() && self.coverage.missing.is_empty() && tested > 0 {
            Status::Checked
        } else {
            Status::Unverified
        };
        let summary = MachineLinkClearance {
            status,
            intervals_tested: tested,
            intervals_clear: intervals.clear - before.1,
            exact_checks: before.2 - *remaining_exact,
        };
        Ok((findings, summary))
    }

    pub fn crown(
        &self,
        passes: &[PositionerPass],
        report: &mut PhaseReport,
        obstacles: Obstacles<'_>,
        runner: &mut Runner<'_>,
    ) -> Result<(), Cancelled> {
        let Some(positioner) = report.positioner.as_mut() else {
            return Ok(());
        };
        positioner.machine_link_coverage = Some(self.coverage.clone());
        let mut remaining_exact = report.limits.max_intervals.min(MAX_EXACT_CHECKS_PER_PHASE);
        let [min, max] = positioner.limits_deg;
        for (index, (pass, outcome)) in passes.iter().zip(&mut positioner.passes).enumerate() {
            let mut summary = MachineLinkClearance {
                status: Status::Unverified,
                intervals_tested: 0,
                intervals_clear: 0,
                exact_checks: 0,
            };
            let angles = [outcome.start_deg, outcome.end_deg];
            if let Some(CrownReach::Reachable { axes, .. }) = &outcome.crown_reach {
                if angles.iter().all(|angle| (min..=max).contains(angle)) {
                    let frame = self.machine.forward_checked(axes).expect("verified crown");
                    let limits = self.limits(
                        report.limits.max_intervals.saturating_sub(report.intervals_tested),
                    );
                    let (findings, checked) = self.sweep(
                        &pass.key, angles, &frame, Obstacles { station: index, ..obstacles }, false, true, &limits,
                        &mut Intervals::default(), &mut remaining_exact, runner,
                    )?;
                    report.findings.extend(findings.into_iter().map(|(fraction, detail)| Finding {
                        source: Some(MotionSource {
                            weld: pass.weld.clone(),
                            role: Role::Deposit,
                            leg: index,
                            from_weld: None,
                        }),
                        detail,
                        fraction,
                        tip_in_base: Some(frame.tcp.translation),
                    }));
                    summary = checked;
                }
            }
            report.intervals_tested += summary.intervals_tested;
            report.intervals_clear += summary.intervals_clear;
            outcome.machine_link_clearance = Some(summary);
        }
        Ok(())
    }

    pub fn held(
        &mut self,
        pass: &str,
        angle: f64,
        frame: &Frame,
        axes: [&[f64]; 2],
        obstacles: Obstacles<'_>,
        runner: &mut Runner<'_>,
    ) -> Result<Option<FindingKind>, Cancelled> {
        let limits = self.limits(0);
        let rotation =
            positioner_pose(limits.axis, angle.rem_euclid(360.)).expect("verified held index");
        let mut uncertain = None;
        let mut queried = false;
        let mut review_pair =
            |a: &Envelope, b: &Body, kind, b_pose, growth: f64, runner: &mut Runner<'_>| {
                runner.work(1, "weld-machine-link-pair", 0, 0)?;
                queried = true;
                let pair = Pair {
                    moving_or_tool: &a.body,
                    obstacle: b,
                    rotate_first: false,
                    rotate_second: is_carried(kind),
                    deposit: None,
                };
                let result = if growth.is_finite() {
                    pair.sample(
                        [Some(a.pose(frame)), b_pose],
                        growth,
                        &limits,
                        &mut self.held_exact,
                    )
                } else {
                    PairResult::Possible("link motion exceeds the numeric range".into())
                };
                Ok::<_, Cancelled>(finding(&pair, pass, angle, kind, b_pose, result))
            };
        for a in self
            .envelopes
            .iter()
            .filter(|item| matches!(item.link, Link::Joint { .. }))
        {
            let growth = motion_bound(self.machine, a.link, a.radius, axes[0], axes[1]);
            for (b, kind) in obstacles.bodies() {
                if let Some(finding) = review_pair(
                    a,
                    b,
                    kind,
                    is_carried(kind).then_some(rotation),
                    growth,
                    runner,
                )? {
                    if matches!(finding, FindingKind::MachineLinkClearanceBreach { .. }) {
                        self.held_intervals.tested += 1;
                        return Ok(Some(finding));
                    }
                    uncertain.get_or_insert(finding);
                }
            }
        }
        for &(i, j) in &self.self_pairs {
            let [a, b] = [&self.envelopes[i], &self.envelopes[j]];
            let growth = [a, b]
                .iter()
                .map(|item| motion_bound(self.machine, item.link, item.radius, axes[0], axes[1]))
                .sum::<f64>();
            if let Some(finding) = review_pair(
                a,
                &b.body,
                MachineLinkObstacle::MachineLink,
                Some(b.pose(frame)),
                growth,
                runner,
            )? {
                if matches!(finding, FindingKind::MachineLinkClearanceBreach { .. }) {
                    self.held_intervals.tested += 1;
                    return Ok(Some(finding));
                }
                uncertain.get_or_insert(finding);
            }
        }
        if queried {
            self.held_intervals.tested += 1;
            if uncertain.is_none() {
                self.held_intervals.clear += 1;
            }
        }
        Ok(uncertain)
    }
}

fn finding(
    pair: &Pair<'_>,
    pass: &str,
    angle_deg: f64,
    obstacle_kind: MachineLinkObstacle,
    obstacle_pose: Option<RigidTransform>,
    result: PairResult,
) -> Option<FindingKind> {
    let unknown = |reason| FindingKind::MachineLinkClearanceUnverified {
        pass: pass.into(),
        link: pair.moving_or_tool.name.clone(),
        obstacle: pair.obstacle.name.clone(),
        obstacle_kind,
        angle_deg,
        reason,
    };
    Some(match result {
        PairResult::Separate => return None,
        PairResult::Possible(reason) => unknown(reason),
        PairResult::ExactBudgetExceeded => unknown("exact link query budget exhausted".into()),
        PairResult::IntervalBudgetExceeded => unknown("clearance interval budget exhausted".into()),
        PairResult::Breach {
            gap,
            volume,
            witness,
        } => {
            // A carried obstacle uses its zero-index position for the drawing.
            // A machine link witness instead needs its checked pose in base.
            let point_at_display_index_in_base = witness.map(|point| {
                if obstacle_kind == MachineLinkObstacle::MachineLink {
                    obstacle_pose
                        .expect("self-contact has a checked link pose")
                        .apply_point(point)
                } else {
                    point
                }
            });
            FindingKind::MachineLinkClearanceBreach {
                pass: pass.into(),
                link: pair.moving_or_tool.name.clone(),
                obstacle: pair.obstacle.name.clone(),
                obstacle_kind,
                angle_deg,
                gap_mm: gap,
                overlap_mm3: volume,
                point_at_display_index_in_base,
            }
        }
    })
}
