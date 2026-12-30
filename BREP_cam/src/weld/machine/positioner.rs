//! Check the continuous external axis independently of the torch axes.
use super::{CheckOptions, CrownClearance, CrownReach, Finding, FindingKind, MotionSource, Phase, PhaseReport, PoseTolerance, Role, Status, WeldMachine};
use crate::cancel::Cancelled;
use crate::model::{RigidTransform, RotaryAxis};
use crate::weld::sequence::{crown_clock_change, PipeRotation, CROWN_CLOCK_TOLERANCE_DEG};
use crate::Runner;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug)]
pub struct PositionerPass {
    pub weld: String,
    pub key: String,
    /// The solved rotation, with its axis and centre registered in machine base.
    pub rotation: PipeRotation,
    /// Commanded stationary deposition TCP in machine-base coordinates.
    pub crown: RigidTransform,
    pub process_off: Option<PositionerOffMotion>,
    pub unwind_before: Option<ParkedUnwind>,
}

/// A process-off move to the receiving crown in the calibrated axis frame.
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct ParkedUnwind {
    pub from_weld: String,
    pub to_weld: String,
    /// Whole turns added to the shortest clock change, from -1 to 1.
    pub turns: i8,
    pub park_axes: Vec<f64>,
    pub seconds: f64,
}

#[derive(Clone, Debug)]
pub struct PositionerOffMotion {
    pub lead_in: RigidTransform,
    pub retract: RigidTransform,
    pub has_preceding_link: bool,
    pub rate_mm_sec: Option<f64>,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct PositionerOffLeg {
    pub role: Role,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub from_weld: Option<String>,
    pub index_deg: f64,
    /// The ending index of a rotary move. Held-index legs use only `index_deg`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub end_deg: Option<f64>,
    pub seconds: Option<f64>,
    pub status: Status,
    pub intervals_tested: usize,
    pub intervals_clear: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub machine_link_clearance: Option<MachineLinkClearance>,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct MachineLinkClearance {
    pub status: Status,
    pub intervals_tested: usize,
    pub intervals_clear: usize,
    pub exact_checks: usize,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct MachineLinkCoverage {
    pub links: Vec<String>,
    pub missing: Vec<String>,
    pub self_pairs: usize,
    pub tessellation_deviation_mm: f64,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum MachineLinkObstacle {
    FixedFixture,
    CarriedFixture,
    Stock,
    DepositedBead,
    MachineLink,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct FixtureClearance {
    pub status: Status,
    pub fixed: Vec<String>,
    pub carried: Vec<String>,
    pub pairs: usize,
    pub intervals_tested: usize,
    pub intervals_clear: usize,
    pub exact_checks: usize,
    pub exact_check_budget: usize,
    /// Requested chord deviation, added to the interval clearance margin.
    pub tessellation_deviation_mm: f64,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct PositionerPassReview {
    pub weld: String,
    pub key: String,
    pub start_deg: f64,
    pub end_deg: f64,
    pub rate_deg_sec: f64,
    pub axis_angle_deg: f64,
    pub radial_error_mm: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub crown_reach: Option<CrownReach>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub crown_clearance: Option<CrownClearance>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub fixture_clearance: Option<FixtureClearance>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub machine_link_clearance: Option<MachineLinkClearance>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub process_off: Vec<PositionerOffLeg>,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct PositionerReview {
    pub axis: String,
    pub limits_deg: [f64; 2],
    pub max_rate_deg_sec: Option<f64>,
    pub range_deg: [f64; 2],
    #[serde(skip_serializing_if = "Option::is_none")]
    pub machine_link_coverage: Option<MachineLinkCoverage>,
    pub passes: Vec<PositionerPassReview>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub motion_timeline: Vec<super::PositionerMotionRow>,
}

impl PositionerReview {
    pub(super) fn fully_checked(&self) -> bool {
        let has_role = |pass: &PositionerPassReview, role| {
            pass.process_off.iter().any(|leg| leg.role == role)
        };
        self.passes.first().is_some_and(|first| has_role(first, Role::Entry))
            && self.passes.last().is_some_and(|last| has_role(last, Role::Exit))
            && self.passes.iter().all(|pass| {
                matches!(pass.crown_reach, Some(CrownReach::Reachable { .. }))
                    && pass.crown_clearance.as_ref().is_some_and(|item| item.status == Status::Checked)
                    && pass.fixture_clearance.as_ref().is_none_or(|item| item.status == Status::Checked)
                    && pass.machine_link_clearance.as_ref().is_some_and(|item| item.status == Status::Checked)
                    && has_role(pass, Role::Approach)
                    && has_role(pass, Role::Retract)
                    && pass.process_off.iter().all(|leg| {
                        leg.status == Status::Checked
                            && leg.machine_link_clearance.as_ref().is_some_and(|item| item.status == Status::Checked)
                    })
            })
            && self.motion_timeline.iter().filter(|row| matches!(row.role, Role::Park | Role::Reindex | Role::Unwind | Role::Unpark))
                .all(|row| row.status == Status::Checked)
    }
}

pub(super) fn check(
    machine: &WeldMachine,
    phase: &Phase,
    report: &mut PhaseReport,
    runner: &mut Runner<'_>,
) -> Result<(), Cancelled> {
    report.declaration = format!(
        "Offline positioner axis and crown clearance review against declared stock tessellation and torch solids. Fixture coverage requires declared fixtures. {}",
        super::reach::REACH_DECLARATION,
    );
    let first = &phase.positioner_passes[0];
    let (axis, [min, max], start_deg) = match initial(machine, phase, report.limits) {
        Ok(inputs) => inputs,
        Err(reason) => {
            invalid(report, first, 0, reason);
            return Ok(());
        }
    };
    let mut review = PositionerReview {
        axis: axis.name.clone(),
        limits_deg: [min, max],
        max_rate_deg_sec: machine.positioner_speed_deg_sec,
        range_deg: [start_deg, start_deg],
        machine_link_coverage: None,
        passes: Vec::with_capacity(phase.positioner_passes.len()),
        motion_timeline: Vec::new(),
    };
    push(
        report,
        first,
        0,
        0.,
        FindingKind::CoordinatedRotationUnverified,
    );
    if review.max_rate_deg_sec.is_none() {
        push(
            report,
            first,
            0,
            0.,
            FindingKind::PositionerSpeedMissing {
                axis: axis.name.clone(),
            },
        );
    }
    let mut machine_index = start_deg;
    let mut previous_model_index: Option<(&str, f64)> = None;
    for (i, pass) in phase.positioner_passes.iter().enumerate() {
        runner.work(
            1,
            "weld-machine-positioner",
            i as u64,
            phase.positioner_passes.len() as u64,
        )?;
        let angles = match pass_angles(axis, start_deg, previous_model_index, pass, report.limits.pose) {
            Ok(angles) => angles,
            Err(reason) => {
                invalid(report, pass, i, reason);
                return Ok(());
            }
        };
        let prior = previous_model_index.map(|(weld, _)| weld);
        let turn = match parked_delta(pass, prior, angles.clock_change, false) {
            Ok(turn) => turn,
            Err(reason) => {
                invalid(report, pass, i, reason);
                return Ok(());
            }
        };
        let Some(start) = advance_index(machine_index, turn) else {
            invalid(report, pass, i, "the parked turn exceeds the numeric angle range".into());
            return Ok(());
        };
        machine_index = start;
        let Some(end) = advance_index(machine_index, angles.sweep) else {
            invalid(report, pass, i, "the positioner angle exceeds the numeric range".into());
            return Ok(());
        };
        let rate = angles.rate;
        if let Some(fraction) = travel_limit(machine_index, end, min, max) {
            push(
                report,
                pass,
                i,
                fraction,
                FindingKind::PositionerTravel {
                    axis: axis.name.clone(),
                    pass: pass.key.clone(),
                    start_deg: machine_index,
                    end_deg: end,
                    min_deg: min,
                    max_deg: max,
                },
            );
        }
        if let Some(maximum) = review
            .max_rate_deg_sec
            .filter(|&maximum| rate.abs() > maximum)
        {
            push(
                report,
                pass,
                i,
                0.,
                FindingKind::PositionerRate {
                    axis: axis.name.clone(),
                    pass: pass.key.clone(),
                    required_deg_sec: rate.abs(),
                    maximum_deg_sec: maximum,
                },
            );
        }
        review.range_deg[0] = review.range_deg[0].min(machine_index).min(end);
        review.range_deg[1] = review.range_deg[1].max(machine_index).max(end);
        review.passes.push(PositionerPassReview {
            weld: pass.weld.clone(),
            key: pass.key.clone(),
            start_deg: machine_index,
            end_deg: end,
            rate_deg_sec: rate,
            axis_angle_deg: angles.axis_angle,
            radial_error_mm: angles.radial_error,
            crown_reach: None,
            crown_clearance: None,
            fixture_clearance: None,
            machine_link_clearance: None,
            process_off: Vec::new(),
        });
        machine_index = end;
        previous_model_index = Some((&pass.weld, angles.model_end));
    }
    report.positioner = Some(review);
    Ok(())
}

pub(super) fn initial<'a>(
    machine: &'a WeldMachine,
    phase: &Phase,
    limits: CheckOptions,
) -> Result<(&'a RotaryAxis, [f64; 2], f64), String> {
    machine.validate().and_then(|_| limits.validate())?;
    let axis = machine.positioner.as_ref()
        .ok_or("assign a declared positioner for the rotating pipe")?;
    let start = phase.index_deg.filter(|value| value.is_finite())
        .ok_or_else(|| format!("{} needs the starting index in degrees", axis.name))?;
    Ok((axis, axis.limits_deg.expect("validated positioner limits"), start))
}

pub(super) struct PassAngles {
    pub model_end: f64,
    pub sweep: f64,
    pub rate: f64,
    pub clock_change: f64,
    axis_angle: f64,
    radial_error: f64,
}

pub(super) fn pass_angles(
    axis: &RotaryAxis,
    start: f64,
    previous: Option<(&str, f64)>,
    pass: &PositionerPass,
    tolerance: PoseTolerance,
) -> Result<PassAngles, String> {
    let direction = axis.direction.normalized().expect("validated positioner");
    let rotation = pass.rotation;
    let pipe_axis = rotation.axis.normalized().ok_or("the solved pipe direction is invalid")?;
    let dot = pipe_axis.dot(direction);
    let sign = if dot < 0. { -1. } else { 1. };
    let axis_angle = pipe_axis.cross(direction).length().atan2(dot.abs()).to_degrees();
    let radial_error = rotation.centre.sub(axis.origin).cross(direction).length();
    if !(axis_angle <= tolerance.orientation_deg && radial_error <= tolerance.position_mm) {
        return Err(format!(
            "{} and the solved pipe axis differ by {axis_angle:.6}° and {radial_error:.6} mm at the seam centre",
            axis.name,
        ));
    }
    let model_index = sign * rotation.index_deg;
    let sweep = sign * rotation.sweep_deg;
    let rate = sign * rotation.rate_deg_sec;
    if !model_index.is_finite() || !sweep.is_finite() || (sweep.abs() - 360.).abs() > 1e-8
        || !rate.is_finite() || rate == 0. || rate.signum() != sweep.signum()
    {
        return Err("the solved signed rotary motion is invalid".into());
    }
    let clock_change = match previous {
        Some((weld, expected)) if weld == pass.weld => {
            if (model_index - expected).abs() > CROWN_CLOCK_TOLERANCE_DEG {
                return Err("the pipe index must hold between passes".into());
            }
            0.
        }
        Some((_, expected)) => {
            let change = crown_clock_change(expected, model_index);
            if change.abs() <= CROWN_CLOCK_TOLERANCE_DEG { 0. } else { change }
        }
        None => {
            if crown_clock_change(start, model_index).abs() > tolerance.orientation_deg {
                return Err(format!(
                    "{} starting index {start}° does not match the solved {model_index}° modulo one turn",
                    axis.name,
                ));
            }
            0.
        }
    };
    Ok(PassAngles { model_end: model_index + sweep, sweep, rate, clock_change, axis_angle, radial_error })
}

pub(super) fn parked_delta(
    pass: &PositionerPass,
    previous: Option<&str>,
    clock_change: f64,
    may_remove: bool,
) -> Result<f64, String> {
    let Some(turn) = &pass.unwind_before else {
        if clock_change != 0. {
            return Err(format!(
                "the transfer from {} changes the positioner crown clock for {} by {clock_change:+.3}° and requires a parked reindex",
                previous.unwrap_or_default(), pass.weld,
            ));
        }
        return Ok(0.);
    };
    let delta = turn_delta(clock_change, turn.turns);
    if previous != Some(turn.from_weld.as_str()) || turn.from_weld == pass.weld
        || turn.to_weld != pass.weld || !(-1..=1).contains(&turn.turns)
        || delta == 0. && !may_remove || pass.process_off.is_none()
    {
        return Err(format!(
            "{} to {}: a parked turn needs a clock change or one whole turn between consecutive seams",
            turn.from_weld, turn.to_weld,
        ));
    }
    Ok(delta)
}

pub(super) fn turn_delta(clock_change: f64, extra_turns: i8) -> f64 {
    clock_change + f64::from(extra_turns) * 360.
}

pub(super) fn advance_index(start: f64, change: f64) -> Option<f64> {
    let end = start + change;
    (end.is_finite() && ((end - start) - change).abs() <= CROWN_CLOCK_TOLERANCE_DEG).then_some(end)
}

pub(super) fn timed_rotation_rate(start: f64, end: f64, seconds: f64) -> Option<f64> {
    let rate = (end - start).abs() / seconds;
    (seconds.is_finite() && seconds > 0. && rate.is_finite()).then_some(rate)
}

pub(super) fn travel_limit(start: f64, end: f64, min: f64, max: f64) -> Option<f64> {
    if !(min..=max).contains(&start) {
        Some(0.)
    } else if end < min {
        Some((min - start) / (end - start))
    } else if end > max {
        Some((max - start) / (end - start))
    } else {
        None
    }
}

fn invalid(report: &mut PhaseReport, pass: &PositionerPass, index: usize, reason: String) {
    push(
        report,
        pass,
        index,
        0.,
        FindingKind::InvalidInput {
            reason: format!("{}: {reason}", pass.key),
        },
    );
}

fn push(
    report: &mut PhaseReport,
    pass: &PositionerPass,
    index: usize,
    fraction: f64,
    detail: FindingKind,
) {
    report.findings.push(Finding {
        detail,
        source: Some(MotionSource {
            weld: pass.weld.clone(),
            leg: index,
            role: Role::Deposit,
            from_weld: None,
        }),
        fraction,
        tip_in_base: None,
    });
}
