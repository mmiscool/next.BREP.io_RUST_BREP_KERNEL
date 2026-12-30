//! Offline review of process-off motion while the pipe is stationary.
use super::workholding::HeldClearance;
use super::kinematics::{bounded_turn, condition_number, interpolate, rotation_delta};
use super::timeline::{deposition, set_elapsed};
use super::positioner::{timed_rotation_rate, travel_limit};
use super::{
    CheckOptions, CrownReach, CrownReachError, Finding, FindingKind, Frame, KinematicError,
    MotionSource, ParkedUnwind, Phase, PhaseReport, PositionerMotionPose, PositionerMotionRow, PositionerOffLeg,
    PositionerPass, PositionerPassReview, Profile, Role, Status, WeldMachine,
};
use crate::cancel::Cancelled;
use crate::weld::sequence::{crown_clock_change, CROWN_CLOCK_TOLERANCE_DEG};
use crate::model::{Point3, RigidTransform};
use crate::Runner;
use std::collections::VecDeque;
use std::f64::consts::SQRT_2;

const MAX_TIMELINE_ENDPOINTS: usize = 4096;

struct Leg<'a> {
    pass: &'a PositionerPass,
    source: MotionSource,
    index: f64,
    tcp_path: Option<[RigidTransform; 2]>,
    seconds: Option<f64>,
}

impl<'a> Leg<'a> {
    fn new(
        pass: &'a PositionerPass,
        ordinal: usize,
        role: Role,
        index: f64,
        from: RigidTransform,
        to: RigidTransform,
        rate: Option<f64>,
    ) -> Self {
        let length = from.translation.distance(to.translation);
        let roundoff = 64.
            * f64::EPSILON
            * from
                .translation
                .length()
                .max(to.translation.length())
                .max(1.);
        let coincident = length.is_finite()
            && roundoff.is_finite()
            && length <= roundoff
            && from.validate().is_ok()
            && to.validate().is_ok()
            && rotation_delta(from, to).length() <= 64. * f64::EPSILON;
        let seconds = if coincident {
            Some(0.)
        } else {
            rate.filter(|rate| rate.is_finite() && *rate > 0. && length > 1e-9)
                .map(|rate| length / rate)
                .filter(|seconds| seconds.is_finite() && *seconds > 0.)
        };
        Self {
            pass,
            source: MotionSource {
                weld: pass.weld.clone(),
                leg: ordinal,
                role,
                from_weld: None,
            },
            index,
            tcp_path: Some([from, to]),
            seconds,
        }
    }

    fn boundary(
        pass: &'a PositionerPass,
        ordinal: usize,
        role: Role,
        index: f64,
        seconds: Option<f64>,
    ) -> Self {
        Self {
            pass,
            source: MotionSource { weld: pass.weld.clone(), leg: ordinal, role, from_weld: None },
            index,
            tcp_path: None,
            seconds: seconds.filter(|seconds| seconds.is_finite() && *seconds > 0.),
        }
    }

    fn target(&self, t: f64) -> Option<RigidTransform> {
        let [from, to] = self.tcp_path?;
        Some(if t == 0. {
            from
        } else if t == 1. {
            to
        } else {
            interpolate(from, to, t)
        })
    }

    fn finding(&self, fraction: f64, tip: Point3, detail: FindingKind) -> Finding {
        Finding {
            detail,
            source: Some(self.source.clone()),
            fraction,
            tip_in_base: Some(tip),
        }
    }

    fn unverified(&self, fraction: f64, reason: impl Into<String>) -> Finding {
        Finding {
            fraction,
            tip_in_base: self.target(fraction).map(|pose| pose.translation),
            source: Some(self.source.clone()),
            detail: FindingKind::PositionerMotionUnverified {
                pass: self.pass.key.clone(),
                angle_deg: self.index,
                reason: reason.into(),
            },
        }
    }

    fn error(&self, fraction: f64, error: CrownReachError) -> Finding {
        Finding {
            fraction,
            tip_in_base: self.target(fraction).map(|pose| pose.translation),
            source: Some(self.source.clone()),
            detail: FindingKind::PositionerMotionKinematics {
                pass: self.pass.key.clone(),
                angle_deg: self.index,
                error,
            },
        }
    }
}

#[derive(Clone)]
struct Sample {
    t: f64,
    axes: Vec<f64>,
    frame: Frame,
    arm: Option<(f64, f64, bool)>,
}

impl Sample {
    fn recorded(&self, index_deg: f64) -> PositionerMotionPose {
        PositionerMotionPose {
            fraction: self.t,
            index_deg,
            axes: self.axes.clone(),
            tcp_in_base: self.frame.tcp,
        }
    }
}

struct PreviousMotion {
    pose: RigidTransform,
    index: f64,
    axes: Option<Vec<f64>>,
    deposition: Status,
}

fn joint_linear_seconds(machine: &WeldMachine, start: &[f64], end: &[f64]) -> Option<f64> {
    let limits = machine.limits();
    if start.len() != limits.len() || end.len() != limits.len() {
        return None;
    }
    let seconds = start.iter().zip(end).zip(limits)
        .map(|((&a, &b), axis)| (b - a).abs() / axis.speed)
        .fold(0., f64::max);
    seconds.is_finite().then_some(seconds)
}

#[derive(Default)]
struct Trace {
    first: Option<PositionerMotionPose>,
    witness: Option<PositionerMotionPose>,
    endpoints: Vec<PositionerMotionPose>,
    limited: bool,
}

impl Trace {
    fn retain_endpoint(&mut self, sample: &Sample, index_deg: f64, remaining: &mut usize) {
        if *remaining == 0 {
            self.limited = true;
        } else {
            self.endpoints.push(sample.recorded(index_deg));
            *remaining -= 1;
        }
    }
}

fn kinematics(error: KinematicError) -> CrownReachError {
    CrownReachError::Kinematics { error }
}

struct Check<'a, 'b, 'c> {
    clearance: &'a mut HeldClearance<'b>,
    options: CheckOptions,
    report: &'a mut PhaseReport,
    runner: &'a mut Runner<'c>,
    timeline: Vec<PositionerMotionRow>,
    remaining_endpoints: usize,
}

impl Check<'_, '_, '_> {
    fn machine(&self) -> &WeldMachine {
        self.clearance.machine
    }

    fn condition_limit(&self) -> f64 {
        self.options.pose.singularity_margin.recip().min(f64::MAX)
    }

    fn condition(&self, frame: &Frame) -> Result<Option<(f64, f64, bool)>, CrownReachError> {
        if !matches!(self.machine().profile, Profile::Articulated { .. }) {
            return Ok(None);
        }
        let (min, max, sign) = self.machine().arm_singular_range(frame);
        let number = condition_number(min, max);
        let limit = self.condition_limit();
        if !number.is_some_and(|value| value <= limit) {
            return Err(CrownReachError::Singularity {
                condition_number: number,
                condition_limit: limit,
            });
        }
        Ok(Some((min, max, sign)))
    }

    fn verified(&self, leg: &Leg<'_>, t: f64, axes: Vec<f64>) -> Result<Sample, CrownReachError> {
        let frame = self.machine().forward_checked(&axes).map_err(kinematics)?;
        if let Some(target) = leg.target(t) {
            target
                .validate()
                .map_err(|error| kinematics(KinematicError::Invalid(error.to_string())))?;
            if !self.options.pose.matches(frame.tcp, target) {
                return Err(kinematics(KinematicError::Unresolved));
            }
        }
        let arm = self.condition(&frame)?;
        Ok(Sample {
            t,
            axes,
            frame,
            arm,
        })
    }

    fn solve(&self, leg: &Leg<'_>, t: f64, seed: &[f64]) -> Result<Sample, CrownReachError> {
        let machine = self.machine();
        let tolerance = self.options.pose;
        // Leave room between the solved sample error and the whole-interval bound.
        let mut strict = tolerance;
        strict.position_mm *= 0.25;
        strict.orientation_deg *= 0.25;
        let target = leg.target(t).expect("IK is only used for a commanded TCP path");
        let mut axes = machine
            .solve_pose_checked(target, seed, strict)
            .or_else(|_| machine.solve_pose_checked(target, seed, tolerance))
            .map_err(kinematics)?;
        for (i, (axis, limit)) in axes.iter_mut().zip(machine.limits()).enumerate() {
            if machine.is_rotary(i) {
                *axis = bounded_turn(*axis, seed[i], limit).map_err(kinematics)?;
            }
        }
        self.verified(leg, t, axes)
    }

    fn interval_budget(&mut self) -> Result<bool, Cancelled> {
        if self.report.intervals_tested >= self.options.max_intervals {
            return Ok(false);
        }
        self.report.intervals_tested += 1;
        self.runner.work(
            1,
            "weld-positioner-process-off",
            self.report.intervals_tested as u64,
            self.options.max_intervals as u64,
        )?;
        Ok(true)
    }

    fn bounded(&self, leg: &Leg<'_>, start: &Sample, end: &Sample, middle: &Sample) -> bool {
        let machine = self.machine();
        let mut rotary_delta = 0.;
        for (i, (&a, &b)) in start.axes.iter().zip(&end.axes).enumerate() {
            let delta = (b - a).abs();
            if machine.is_rotary(i) {
                if delta > self.options.max_rotary_step_deg {
                    return false;
                }
                rotary_delta += delta.to_radians();
            } else if delta > self.options.max_linear_step_mm {
                return false;
            }
        }
        let tcp_travel = 2.
            * super::clearance::motion_bound(
                machine,
                crate::model::Link::Tool,
                0.,
                &start.axes,
                &end.axes,
            );
        if !tcp_travel.is_finite() || tcp_travel > self.options.max_tcp_step_mm {
            return false;
        }

        if let [Some(from), Some(to)] = [leg.target(start.t), leg.target(end.t)] {
            if !self.cartesian_bounded([start, end], [from, to], rotary_delta) {
                return false;
            }
        }
        middle.arm.is_none_or(|(min, max, _)| {
            // Per radian of summed joint travel, a column's normalized
            // linear and angular components vary by at most 2 and 1.
            // The Frobenius perturbation bounds both extreme singular values.
            let drift = 30_f64.sqrt() * rotary_delta / 2.;
            condition_number(min - drift, max + drift)
                .is_some_and(|number| number <= self.condition_limit())
        })
    }

    fn cartesian_bounded(
        &self,
        endpoints: [&Sample; 2],
        targets: [RigidTransform; 2],
        rotary_delta: f64,
    ) -> bool {
        if targets[0].translation.distance(targets[1].translation) > self.options.max_tcp_step_mm {
            return false;
        }

        let lever = match &self.machine().profile {
            Profile::Articulated { .. } => self.machine().arm_scale(),
            Profile::Gantry { head, .. } => {
                self.machine().tool_in_flange.translation.length()
                    + head.as_ref().map_or(0., |head| head.tilt_origin.length())
            }
        };
        let position_error = endpoints
            .iter()
            .zip(targets)
            .map(|(sample, target)| sample.frame.tcp.translation.distance(target.translation))
            .fold(0., f64::max);
        let angular_error = endpoints
            .iter()
            .zip(targets)
            .map(|(sample, target)| rotation_delta(sample.frame.tcp, target).length())
            .fold(0., f64::max);
        let desired_turn = rotation_delta(targets[0], targets[1]).length();
        // Linear interpolation has error at most max |f''|/8 on [0,1].
        // Products of joint rotations have derivative bounds sum |dq|
        // and (sum |dq|)^2 in operator norm. Applied to offsets this gives
        // the TCP chord bound. Compare rotations in Frobenius norm, where
        // distance at angle a is 2 sqrt(2) sin(a/2).
        let chord = rotary_delta * rotary_delta / 8.;
        let angular_bound = 2. * SQRT_2 * (angular_error / 2.).sin()
            + 3_f64.sqrt() * (chord + desired_turn * desired_turn / 8.);
        let position_bound = position_error + lever * chord;
        position_bound <= self.options.pose.position_mm
            && angular_bound
                <= 2. * SQRT_2 * (self.options.pose.orientation_deg.to_radians() / 2.).sin()
    }

    fn rate_issue(
        &self,
        leg: &Leg<'_>,
        start: &Sample,
        end: &Sample,
        mid: &Sample,
    ) -> Option<Finding> {
        let seconds = leg.seconds? * (end.t - start.t);
        if seconds == 0.
            && start
                .axes
                .iter()
                .zip(&end.axes)
                .all(|(&a, &b)| (a - b).abs() <= 64. * f64::EPSILON * a.abs().max(b.abs()).max(1.))
        {
            return None;
        }
        for ((a, b), axis) in start
            .axes
            .iter()
            .zip(&end.axes)
            .zip(self.machine().limits())
        {
            let required = (b - a).abs() / seconds;
            if !required.is_finite() {
                return Some(
                    leg.unverified(mid.t, format!("{} has no usable timed interval", axis.name)),
                );
            }
            if required > axis.speed * (1. + 1e-9) {
                return Some(leg.finding(
                    mid.t,
                    mid.frame.tcp.translation,
                    FindingKind::PositionerMotionRate {
                        pass: leg.pass.key.clone(),
                        angle_deg: leg.index,
                        axis: axis.name.clone(),
                        required,
                        maximum: axis.speed,
                    },
                ));
            }
        }
        None
    }

    fn path(
        &mut self,
        leg: &Leg<'_>,
        start: Sample,
        end: Sample,
        trace: &mut Trace,
    ) -> Result<Option<Finding>, Cancelled> {
        trace.first = Some(start.recorded(leg.index));
        let mut unresolved = leg
            .seconds
            .is_none()
            .then(|| leg.unverified(0., "process-off timing is missing for the requested motion"));
        for sample in [&start, &end] {
            if !self.interval_budget()? {
                trace.witness = Some(sample.recorded(leg.index));
                return Ok(Some(
                    leg.unverified(sample.t, "motion interval budget exhausted"),
                ));
            }
            if let Some(detail) = self.clearance.sample(
                &leg.pass.key,
                leg.index,
                &sample.frame,
                [&sample.axes, &sample.axes],
                self.runner,
            )? {
                let finding = leg.finding(sample.t, sample.frame.tcp.translation, detail);
                if !finding.is_unverified() {
                    trace.witness = Some(sample.recorded(leg.index));
                    return Ok(Some(finding));
                }
                if unresolved.is_none() {
                    trace.witness = Some(sample.recorded(leg.index));
                }
                unresolved.get_or_insert(finding);
            } else {
                self.report.intervals_clear += 1;
            }
        }
        let same_branch = |a: &Sample, b: &Sample| {
            a.arm.map(|metrics| metrics.2) == b.arm.map(|metrics| metrics.2)
        };
        let mut pending = VecDeque::from([(start, end, 0)]);
        while let Some((a, b, depth)) = pending.pop_front() {
            if !same_branch(&a, &b) {
                trace.witness = Some(b.recorded(leg.index));
                return Ok(Some(
                    leg.unverified(b.t, "the pinned postures require a branch change"),
                ));
            }
            if !self.interval_budget()? {
                trace.witness = Some(a.recorded(leg.index));
                return Ok(Some(
                    leg.unverified(a.t, "motion interval budget exhausted"),
                ));
            }
            let mid_t = (a.t + b.t) * 0.5;
            let midpoint_axes = a
                .axes
                .iter()
                .zip(&b.axes)
                .map(|(x, y)| x * 0.5 + y * 0.5)
                .collect();
            let midpoint = self.verified(leg, mid_t, midpoint_axes);
            if let Ok(mid) = &midpoint {
                if same_branch(&a, mid) && self.bounded(leg, &a, &b, mid) {
                    if let Some(issue) = self.rate_issue(leg, &a, &b, mid) {
                        trace.witness = Some(mid.recorded(leg.index));
                        return Ok(Some(issue));
                    }
                    let contact = self.clearance.sample(
                        &leg.pass.key,
                        leg.index,
                        &mid.frame,
                        [&a.axes, &b.axes],
                        self.runner,
                    )?;
                    match contact {
                        None => {
                            self.report.intervals_clear += 1;
                            trace.retain_endpoint(&b, leg.index, &mut self.remaining_endpoints);
                            continue;
                        }
                        Some(detail) => {
                            let finding = leg.finding(mid.t, mid.frame.tcp.translation, detail);
                            if !finding.is_unverified() {
                                trace.witness = Some(mid.recorded(leg.index));
                                return Ok(Some(finding));
                            }
                            let machine_link = matches!(
                                finding.detail, FindingKind::MachineLinkClearanceUnverified { .. }
                            );
                            if depth == 12 || a.axes == b.axes || !self.clearance.can_refine(machine_link) {
                                if unresolved.is_none() {
                                    trace.witness = Some(mid.recorded(leg.index));
                                }
                                unresolved.get_or_insert(finding);
                                continue;
                            }
                        }
                    }
                }
            }
            if depth == 12 {
                trace.witness = midpoint.as_ref().ok().map(|mid| mid.recorded(leg.index));
                return Ok(Some(match midpoint {
                    Ok(_) => leg.unverified(
                        mid_t,
                        "continuous motion or arm condition bound exceeds tolerance",
                    ),
                    Err(error) => leg.error(mid_t, error),
                }));
            }
            // A setup boundary commands the joint interpolation itself. An
            // alternate IK solution would change the swept path.
            let midpoint = if leg.tcp_path.is_some() {
                midpoint.or_else(|_| self.solve(leg, mid_t, &a.axes))
            } else {
                midpoint
            };
            let mid = match midpoint {
                Ok(sample) => sample,
                Err(error) => {
                    trace.witness = None;
                    return Ok(Some(leg.error(mid_t, error)));
                }
            };
            pending.push_back((a, mid.clone(), depth + 1));
            pending.push_back((mid, b, depth + 1));
        }
        if !self.clearance.missing.is_empty() {
            unresolved.get_or_insert_with(|| leg.unverified(0., self.clearance.missing.join(". ")));
        }
        Ok(unresolved)
    }

    fn leg(
        &mut self,
        leg: &Leg<'_>,
        start: Result<Vec<f64>, Finding>,
        end: Result<Vec<f64>, Finding>,
        reviews: &mut Vec<PositionerOffLeg>,
    ) -> Result<bool, Cancelled> {
        let tested = self.report.intervals_tested;
        let clear = self.report.intervals_clear;
        let link_before = self.clearance.links.held_counts();
        let mut trace = Trace::default();
        let issue = match (start, end) {
            (Ok(start), Ok(end)) => {
                match (self.verified(leg, 0., start), self.verified(leg, 1., end)) {
                    (Ok(a), Ok(b)) => self.path(leg, a, b, &mut trace)?,
                    (Err(error), _) => Some(leg.error(0., error)),
                    (_, Err(error)) => Some(leg.error(1., error)),
                }
            }
            (Err(issue), _) | (_, Err(issue)) => Some(issue),
        };
        let status = match &issue {
            None => Status::Checked,
            Some(finding) if finding.is_unverified() => Status::Unverified,
            Some(_) => Status::Blocked,
        };
        let checked = status == Status::Checked;
        let link_blocked = issue.as_ref().is_some_and(|finding| matches!(
            finding.detail, FindingKind::MachineLinkClearanceBreach { .. }
        ));
        let link_clearance = self.clearance.links.held_report(link_before, &status, link_blocked);
        let finding_index = issue.as_ref().map(|_| self.report.findings.len());
        let (row_status, reason) = if checked && link_clearance.status != Status::Checked {
            (Status::Unverified, Some("Declared machine-link clearance coverage is incomplete".into()))
        } else {
            (status.clone(), None)
        };
        let poses = if let Some(finding) = &issue {
            trace.witness.or_else(|| {
                trace.first.filter(|pose| pose.fraction == finding.fraction)
            }).into_iter().collect()
        } else if trace.limited {
            trace.first.into_iter().collect()
        } else {
            trace.endpoints.sort_by(|a, b| a.fraction.total_cmp(&b.fraction));
            trace.first.into_iter().chain(trace.endpoints).collect()
        };
        self.timeline.push(PositionerMotionRow {
            pass: leg.pass.key.clone(),
            role: leg.source.role,
            from_weld: leg.source.from_weld.clone(),
            start_seconds: None,
            seconds: leg.seconds,
            start_deg: leg.index,
            end_deg: leg.index,
            status: row_status,
            finding_index,
            reason,
            sample_limit_reached: issue.is_none() && trace.limited,
            poses,
        });
        self.report.findings.extend(issue);
        reviews.push(PositionerOffLeg {
            role: leg.source.role,
            from_weld: leg.source.from_weld.clone(),
            index_deg: leg.index,
            end_deg: None,
            seconds: leg.seconds,
            status,
            intervals_tested: self.report.intervals_tested - tested,
            intervals_clear: self.report.intervals_clear - clear,
            machine_link_clearance: Some(link_clearance),
        });
        Ok(checked)
    }

    fn parked_turn(
        &mut self,
        leg: &Leg<'_>,
        end: f64,
        park: &[f64],
        at_park: bool,
        limits: [f64; 2],
        reviews: &mut Vec<PositionerOffLeg>,
    ) -> Result<bool, Cancelled> {
        let [min, max] = limits;
        let travel = end - leg.index;
        let tested = self.report.intervals_tested;
        let clear = self.report.intervals_clear;
        let parked = at_park.then(|| self.verified(leg, 0., park.to_vec())).transpose();
        let tip = parked.as_ref().ok().and_then(|pose| pose.as_ref()).map(|pose| pose.frame.tcp.translation);
        let motion_issue = self.check_parked_turn(leg, end, limits, tip);
        let mut links = None;
        let (sample, issue) = match (parked, motion_issue) {
            (parked, Some(issue)) => (parked.ok().flatten(), Some(issue)),
            (Err(error), None) => (None, Some(leg.error(0., error))),
            (Ok(None), None) => (None, Some(leg.unverified(
                0., "the move to the parked posture is unverified",
            ))),
            (Ok(Some(pose)), None) => {
                let budget = self.options.max_intervals.saturating_sub(tested);
                let measured = self.clearance.parked_turn(
                    &leg.pass.key, [leg.index, end], &pose.frame, budget, self.runner,
                )?;
                self.report.intervals_tested += measured.intervals.tested;
                self.report.intervals_clear += measured.intervals.clear;
                let mut first = None;
                for (fraction, detail) in measured.findings {
                    let finding = leg.finding(fraction, pose.frame.tcp.translation, detail);
                    let prefer = first.as_ref().is_none_or(|current: &Finding| {
                        (current.is_unverified() && !finding.is_unverified())
                            || current.is_unverified() == finding.is_unverified() && fraction < current.fraction
                    });
                    if prefer {
                        first = Some(finding);
                    }
                }
                let outcome = first
                    .or_else(|| (!self.clearance.missing.is_empty())
                        .then(|| leg.unverified(0., self.clearance.missing.join(". "))))
                    .or_else(|| (measured.links.status != Status::Checked).then(|| {
                        leg.unverified(0., "declared machine-link clearance coverage is incomplete")
                    }));
                links = Some(measured.links);
                (Some(pose), outcome)
            }
        };
        let status = match &issue {
            None => Status::Checked,
            Some(finding) if finding.is_unverified() => Status::Unverified,
            Some(_) => Status::Blocked,
        };
        let poses = sample.into_iter().flat_map(|mut pose| {
            let stations = match &issue {
                Some(finding) => [Some(finding.fraction), None],
                None => [Some(0.), Some(1.)],
            };
            stations.into_iter().flatten().filter_map(move |t| {
                let angle = if t == 1. { end } else { leg.index + travel * t };
                pose.t = t;
                ((0.0..=1.0).contains(&t) && (min..=max).contains(&angle)).then(|| pose.recorded(angle))
            })
        }).collect();
        self.timeline.push(PositionerMotionRow {
            pass: leg.pass.key.clone(),
            role: leg.source.role,
            from_weld: leg.source.from_weld.clone(),
            start_seconds: None,
            seconds: leg.seconds,
            start_deg: leg.index,
            end_deg: end,
            status,
            finding_index: issue.as_ref().map(|_| self.report.findings.len()),
            reason: None,
            sample_limit_reached: false,
            poses,
        });
        self.report.findings.extend(issue);
        reviews.push(PositionerOffLeg {
            role: leg.source.role,
            from_weld: leg.source.from_weld.clone(),
            index_deg: leg.index,
            end_deg: Some(end),
            seconds: leg.seconds,
            status,
            intervals_tested: self.report.intervals_tested - tested,
            intervals_clear: self.report.intervals_clear - clear,
            machine_link_clearance: links,
        });
        Ok(status == Status::Checked)
    }

    fn check_parked_turn(
        &self,
        leg: &Leg<'_>,
        end: f64,
        [min, max]: [f64; 2],
        tip: Option<Point3>,
    ) -> Option<Finding> {
        let finding = |fraction, detail| Finding {
            detail, source: Some(leg.source.clone()), fraction, tip_in_base: tip,
        };
        let axis = &self.machine().positioner.as_ref().expect("reviewed positioner").name;
        if let Some(fraction) = travel_limit(leg.index, end, min, max) {
            return Some(finding(fraction, FindingKind::PositionerTravel {
                axis: axis.clone(), pass: leg.pass.key.clone(),
                start_deg: leg.index, end_deg: end, min_deg: min, max_deg: max,
            }));
        }
        let Some(seconds) = leg.seconds else {
            return Some(leg.unverified(0., "enter a positive parked turn duration"));
        };
        let Some(maximum) = self.machine().positioner_speed_deg_sec else {
            return Some(leg.unverified(0., format!("declare {axis} speed before reviewing the parked turn")));
        };
        let Some(required) = timed_rotation_rate(leg.index, end, seconds) else {
            return Some(leg.unverified(0., "parked turn timing exceeds the numeric range"));
        };
        (required > maximum).then(|| finding(0., FindingKind::PositionerRate {
            axis: axis.clone(), pass: leg.pass.key.clone(), required_deg_sec: required,
            maximum_deg_sec: maximum,
        }))
    }

    fn parked_transfer(
        &mut self,
        pass: &PositionerPass,
        reviewed: &mut PositionerPassReview,
        spec: &ParkedUnwind,
        ordinal: usize,
        old_index: f64,
        previous: Option<PreviousMotion>,
        next: Option<&Vec<f64>>,
        limits: [f64; 2],
    ) -> Result<bool, Cancelled> {
        let mut park = Leg::boundary(pass, ordinal, Role::Park, old_index, None);
        park.source.from_weld = Some(spec.from_weld.clone());
        let old = previous.filter(|motion| motion.deposition == Status::Checked)
            .and_then(|motion| motion.axes);
        park.seconds = old.as_ref().and_then(|axes| joint_linear_seconds(self.machine(), axes, &spec.park_axes));
        let start = old.ok_or_else(|| park.unverified(0., "the preceding seam and its retract must be checked before parking"));
        let reached = self.leg(&park, start, Ok(spec.park_axes.clone()), &mut reviewed.process_off)?
            && self.timeline.last().is_some_and(|row| row.status == Status::Checked);

        let role = if crown_clock_change(old_index, reviewed.start_deg).abs() > CROWN_CLOCK_TOLERANCE_DEG {
            Role::Reindex
        } else {
            Role::Unwind
        };
        let mut turn = Leg::boundary(pass, ordinal, role, old_index, Some(spec.seconds));
        turn.source.from_weld = park.source.from_weld.clone();
        let turned = self.parked_turn(
            &turn, reviewed.start_deg, &spec.park_axes, reached, limits, &mut reviewed.process_off,
        )?;

        let mut unpark = Leg::boundary(pass, ordinal, Role::Unpark, reviewed.start_deg, None);
        unpark.source.from_weld = park.source.from_weld;
        unpark.seconds = next.and_then(|axes| joint_linear_seconds(self.machine(), &spec.park_axes, axes));
        let start = turned.then(|| spec.park_axes.clone())
            .ok_or_else(|| unpark.unverified(0., "the parked turn must be checked before leaving park"));
        let end = next.cloned().ok_or_else(|| unpark.unverified(1., "the next lead-in posture is unverified"));
        Ok(self.leg(&unpark, start, end, &mut reviewed.process_off)?
            && self.timeline.last().is_some_and(|row| row.status == Status::Checked))
    }

    fn boundary(
        &mut self,
        phase: &Phase,
        pass: &PositionerPass,
        reviewed: &mut PositionerPassReview,
        role: Role,
        anchor: Option<Vec<f64>>,
        limits: [f64; 2],
    ) -> Result<(), Cancelled> {
        let (ordinal, index, seconds) = match role {
            Role::Entry => (0, reviewed.start_deg, phase.entry_seconds),
            Role::Exit => (phase.positioner_passes.len() * 3, reviewed.end_deg, phase.exit_seconds),
            _ => unreachable!("only setup boundary roles use joint interpolation"),
        };
        let mut leg = Leg::boundary(pass, ordinal, role, index, seconds);
        let (start, end) = match role {
            Role::Entry => (
                Ok(phase.start.clone()),
                anchor.ok_or_else(|| leg.unverified(1., "first lead-in posture is unverified")),
            ),
            Role::Exit => (
                anchor.ok_or_else(|| leg.unverified(0., "last retract posture is unverified")),
                Ok(phase.end.clone()),
            ),
            _ => unreachable!("only setup boundary roles use joint interpolation"),
        };
        let [min, max] = limits;
        let start = if (min..=max).contains(&index) {
            start
        } else {
            Err(leg.unverified(0., "held index exceeds the positioner limits"))
        };
        if leg.seconds.is_none() && matches!((&start, &end), (Ok(a), Ok(b)) if a == b) {
            leg.seconds = Some(0.);
        }
        self.leg(&leg, start, end, &mut reviewed.process_off)?;
        Ok(())
    }

    fn missing_motion(&mut self, pass: &PositionerPass, role: Role, from_weld: Option<String>, index: f64, reason: &str) {
        self.timeline.push(PositionerMotionRow {
            pass: pass.key.clone(),
            role,
            from_weld,
            start_seconds: None,
            seconds: None,
            start_deg: index,
            end_deg: index,
            status: Status::Unverified,
            finding_index: None,
            reason: Some(reason.into()),
            sample_limit_reached: false,
            poses: Vec::new(),
        });
    }
}

pub(super) fn check(
    phase: &Phase,
    report: &mut PhaseReport,
    clearance: &mut HeldClearance<'_>,
    beads: &[super::DepositedBead<'_>],
    runner: &mut Runner<'_>,
) -> Result<(), Cancelled> {
    let Some(mut positioner) = report.positioner.take() else {
        return Ok(());
    };
    report.findings.retain(|finding| {
        !matches!(finding.detail, FindingKind::CoordinatedRotationUnverified)
    });
    let mut check = Check {
        options: report.limits,
        report,
        clearance,
        runner,
        timeline: Vec::new(),
        remaining_endpoints: MAX_TIMELINE_ENDPOINTS,
    };
    let limits = positioner.limits_deg;
    let count = positioner.passes.len();
    let mut previous = None;
    let mut previous_end = None;
    for (i, (pass, reviewed)) in phase.positioner_passes.iter().zip(&mut positioner.passes).enumerate() {
        check.clearance.station = i;
        let old_index = previous_end.replace(reviewed.end_deg);
        let from_weld = i.checked_sub(1).map(|index| &phase.positioner_passes[index].weld)
            .filter(|weld| *weld != &pass.weld).cloned();
        let Some(motion) = &pass.process_off else {
            if i == 0 {
                check.boundary(phase, pass, reviewed, Role::Entry, None, limits)?;
            } else {
                check.missing_motion(pass, Role::Transfer, from_weld, reviewed.start_deg, "No solved preceding transfer");
            }
            check.missing_motion(pass, Role::Approach, None, reviewed.start_deg, "Lead-in posture is unavailable");
            let row = deposition(check.machine(), reviewed, i, &check.report.findings);
            check.timeline.push(row);
            check.missing_motion(pass, Role::Retract, None, reviewed.end_deg, "Retract posture is unavailable");
            if i + 1 == count {
                check.boundary(phase, pass, reviewed, Role::Exit, None, limits)?;
            }
            previous = None;
            continue;
        };
        let [min, max] = limits;
        let axes = match &reviewed.crown_reach {
            Some(CrownReach::Reachable { axes, .. }) => Some(axes.clone()),
            _ => None,
        };
        let approach = Leg::new(
            pass,
            i * 3 + 1,
            Role::Approach,
            reviewed.start_deg,
            motion.lead_in,
            pass.crown,
            motion.rate_mm_sec,
        );
        let lead = match &axes {
            Some(axes) => check
                .solve(&approach, 0., axes)
                .map(|sample| sample.axes)
                .map_err(|error| approach.error(0., error)),
            None => Err(approach.unverified(1., "crown posture is unverified")),
        };
        if i == 0 {
            check.boundary(phase, pass, reviewed, Role::Entry, lead.as_ref().ok().cloned(), limits)?;
        }
        let crown = |leg: &Leg<'_>, t, angle| {
            if !(min..=max).contains(&angle) {
                return Err(leg.unverified(t, "held index exceeds the positioner limits"));
            }
            axes.clone()
                .ok_or_else(|| leg.unverified(t, "crown posture is unverified"))
        };
        let mut transfer_checked = true;
        if let Some(unwind) = &pass.unwind_before {
            transfer_checked = check.parked_transfer(
                pass, reviewed, unwind, i * 3, old_index.expect("a parked turn follows a reviewed seam"),
                previous.take(), lead.as_ref().ok(), limits,
            )?;
        } else if let Some(last) = previous.take() {
            let mut link = Leg::new(
                pass,
                i * 3,
                Role::Transfer,
                reviewed.start_deg,
                last.pose,
                motion.lead_in,
                motion.rate_mm_sec,
            );
            link.source.from_weld = from_weld;
            let start = match last.axes {
                _ if !motion.has_preceding_link => {
                    Err(link.unverified(0., "solved preceding transfer is missing"))
                }
                _ if last.index != reviewed.start_deg => {
                    Err(link.unverified(0., "positioner index changes across the transfer"))
                }
                _ if link.source.from_weld.is_some() && last.deposition == Status::Blocked => {
                    Err(link.unverified(0., "preceding weld deposition is blocked"))
                }
                None => Err(link.unverified(0., "preceding approach or retract is unverified")),
                Some(axes) => Ok(axes),
            };
            let end = lead
                .clone()
                .map_err(|_| link.unverified(1., "next lead-in posture is unverified"));
            check.leg(&link, start, end, &mut reviewed.process_off)?;
        } else if i > 0 {
            check.missing_motion(pass, Role::Transfer, from_weld, reviewed.start_deg, "Previous retract posture is unavailable");
        }
        let lead = if transfer_checked { lead } else {
            Err(approach.unverified(0., "the preceding parked transfer is unverified"))
        };
        let approach_checked = check.leg(
            &approach,
            lead,
            crown(&approach, 1., reviewed.start_deg),
            &mut reviewed.process_off,
        )?;
        let mut row = deposition(check.machine(), reviewed, i, &check.report.findings);
        if !transfer_checked && row.status == Status::Checked {
            row.status = Status::Unverified;
            row.poses.clear();
            row.reason = Some("the preceding parked transfer is unverified".into());
        }
        let deposition = row.status;
        check.timeline.push(row);
        check.clearance.station = i + 1;
        let retract = Leg::new(
            pass,
            i * 3 + 2,
            Role::Retract,
            reviewed.end_deg,
            pass.crown,
            motion.retract,
            motion.rate_mm_sec,
        );
        let start = if transfer_checked {
            crown(&retract, 0., reviewed.end_deg)
        } else {
            Err(retract.unverified(0., "the preceding parked transfer is unverified"))
        };
        let end = match &start {
            Ok(axes) => check
                .solve(&retract, 1., axes)
                .map(|sample| sample.axes)
                .map_err(|error| retract.error(1., error)),
            Err(issue) => Err(issue.clone()),
        };
        let retract_checked = check.leg(&retract, start, end.clone(), &mut reviewed.process_off)?;
        let end = end.ok();
        if i + 1 == count {
            check.boundary(phase, pass, reviewed, Role::Exit, end.clone(), limits)?;
        }
        let outgoing = end.filter(|_| transfer_checked && approach_checked && retract_checked);
        previous = Some(PreviousMotion { pose: motion.retract, index: reviewed.end_deg, axes: outgoing, deposition });
    }
    mark_deposit_coverage(phase, check.report, &mut check.timeline, beads);
    set_elapsed(&mut check.timeline);
    positioner.motion_timeline = check.timeline;
    check.report.positioner = Some(positioner);
    check.report.declaration.push_str(
        " Held-index entry and exit use joint-linear motion. Approaches, retracts and transfers follow the solved TCP path. Each leg checks bounded motion and declared torch and link clearance.",
    );
    if phase.positioner_passes.iter().any(|pass| pass.unwind_before.is_some()) {
        check.report.declaration.push_str(
            " Park legs use joint-linear motion timed by the slowest declared axis. A parked rotary move holds the machine axes and checks the signed turn against exact declared stock, fixture and machine solids with the rotary interval allowance.",
        );
    }
    Ok(())
}

fn mark_deposit_coverage(
    phase: &Phase,
    report: &mut PhaseReport,
    timeline: &mut [PositionerMotionRow],
    beads: &[super::DepositedBead<'_>],
) {
    let mut station = 0;
    let mut first_reported = std::collections::BTreeMap::new();
    for row in timeline {
        let pass_index = station.min(phase.positioner_passes.len() - 1);
        let pass = &phase.positioner_passes[pass_index];
        if row.role == Role::Retract {
            station += 1;
        }
        for (i, bead) in beads.iter().enumerate() {
            let revisits = row.role == Role::Deposit && bead.revisits_at == Some(station)
                && (bead.motion.is_none() || report.deposited_beads[i].reason.is_some());
            let reason = if revisits {
                Some(super::deposited::OWN_BEAD_UNKNOWN)
            } else if bead.active.contains(&station) {
                report.deposited_beads[i].reason.as_deref()
            } else {
                None
            };
            let Some(reason) = reason else { continue };
            let finding_index = *first_reported.entry((i, revisits)).or_insert_with(|| {
                let index = report.findings.len();
                report.findings.push(Finding {
                    detail: FindingKind::DepositedBeadUnverified {
                        pass: bead.pass.into(), name: bead.name.map(str::to_owned), reason: reason.into(),
                    },
                    source: Some(MotionSource {
                        weld: pass.weld.clone(), role: row.role, leg: pass_index,
                        from_weld: row.from_weld.clone(),
                    }),
                    fraction: 0.,
                    tip_in_base: None,
                });
                index
            });
            if row.status == Status::Checked {
                row.status = Status::Unverified;
                row.finding_index = Some(finding_index);
                row.reason = Some(reason.into());
            }
        }
    }
}

