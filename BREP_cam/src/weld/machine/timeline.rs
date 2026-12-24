//! Read-only samples from the rotary machine check.
use super::{Role, Status};
use crate::model::RigidTransform;
use serde::{Deserialize, Serialize};

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct PositionerMotionPose {
    pub fraction: f64,
    pub index_deg: f64,
    pub axes: Vec<f64>,
    pub tcp_in_base: RigidTransform,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct PositionerMotionRow {
    pub pass: String,
    pub role: Role,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub from_weld: Option<String>,
    pub start_seconds: Option<f64>,
    pub seconds: Option<f64>,
    pub start_deg: f64,
    pub end_deg: f64,
    pub status: Status,
    /// Index in this phase's findings.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub finding_index: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    /// True when only a representative pose is retained.
    pub sample_limit_reached: bool,
    pub poses: Vec<PositionerMotionPose>,
}

#[cfg(feature = "kernel")]
pub(super) fn set_elapsed(rows: &mut [PositionerMotionRow]) {
    let mut time = Some(0.);
    for row in rows {
        row.start_seconds = time;
        time = elapsed_after(time, row.seconds);
    }
}

pub(super) fn elapsed_after(time: Option<f64>, seconds: Option<f64>) -> Option<f64> {
    time.zip(seconds).and_then(|(start, seconds)| {
        let end = start + seconds;
        (end.is_finite() && (seconds == 0. || end > start)).then_some(end)
    })
}

#[cfg(feature = "kernel")]
pub(super) fn deposition(
    machine: &super::WeldMachine,
    pass: &super::PositionerPassReview,
    pass_index: usize,
    findings: &[super::Finding],
) -> PositionerMotionRow {
    let mut matching = findings.iter().enumerate().filter(|(_, finding)| {
        finding
            .source
            .as_ref()
            .is_some_and(|source| source.role == Role::Deposit && source.leg == pass_index)
    });
    let first = matching.next();
    let issue = first
        .filter(|(_, finding)| !finding.is_unverified())
        .or_else(|| matching.find(|(_, finding)| !finding.is_unverified()))
        .or(first);

    let crown_clear = pass
        .crown_clearance
        .as_ref()
        .is_some_and(|c| c.status == Status::Checked);
    let fixtures_clear = pass
        .fixture_clearance
        .as_ref()
        .is_none_or(|c| c.status == Status::Checked);
    let links_clear = pass
        .machine_link_clearance
        .as_ref()
        .is_some_and(|c| c.status == Status::Checked);
    let crown = match &pass.crown_reach {
        Some(super::CrownReach::Reachable { axes, .. }) => machine
            .forward_checked(axes)
            .ok()
            .map(|frame| (axes, frame.tcp)),
        _ => None,
    };
    let travel = pass.end_deg - pass.start_deg;
    let seconds = travel / pass.rate_deg_sec;
    let seconds = (seconds.is_finite() && seconds > 0.).then_some(seconds);
    let (status, reason) = if let Some((_, finding)) = issue {
        (
            if finding.is_unverified() {
                Status::Unverified
            } else {
                Status::Blocked
            },
            None,
        )
    } else if seconds.is_none() {
        (Status::Unverified, Some("Deposition timing is unavailable"))
    } else if crown.is_none() {
        (Status::Unverified, Some("Crown posture is unavailable"))
    } else if !(crown_clear && fixtures_clear && links_clear) {
        (
            Status::Unverified,
            Some("Declared clearance coverage is incomplete"),
        )
    } else {
        (Status::Checked, None)
    };
    let mut poses = Vec::new();
    if let (Some((axes, tcp_in_base)), Some([min, max])) = (
        crown,
        machine.positioner.as_ref().and_then(|axis| axis.limits_deg),
    ) {
        let pose = |fraction| {
            let index_deg = if fraction == 1. {
                pass.end_deg
            } else {
                pass.start_deg + travel * fraction
            };
            (min..=max)
                .contains(&index_deg)
                .then(|| PositionerMotionPose {
                    fraction,
                    index_deg,
                    axes: axes.clone(),
                    tcp_in_base,
                })
        };
        if let Some((_, finding)) = issue {
            if (0.0..=1.0).contains(&finding.fraction) {
                poses.extend(pose(finding.fraction));
            }
        } else {
            poses.extend([0., 1.].into_iter().filter_map(pose));
        }
    }
    PositionerMotionRow {
        pass: pass.key.clone(),
        role: Role::Deposit,
        from_weld: None,
        start_seconds: None,
        seconds,
        start_deg: pass.start_deg,
        end_deg: pass.end_deg,
        status,
        finding_index: issue.map(|(index, _)| index),
        reason: reason.map(str::to_owned),
        sample_limit_reached: false,
        poses,
    }
}
