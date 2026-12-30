//! Review samples for fixed-stock and held-index machine phases.
use super::{Event, Finding, FindingKind, MotionSource, Phase, Role, Status};
use crate::model::RigidTransform;
use serde::{Deserialize, Serialize};

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct FixedMotionPose {
    pub fraction: f64,
    pub axes: Vec<f64>,
    pub tcp_in_base: RigidTransform,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct FixedMotionRow {
    pub source: MotionSource,
    pub process_on: bool,
    pub start_seconds: Option<f64>,
    pub seconds: Option<f64>,
    pub status: Status,
    /// Index in this phase's findings.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub finding_index: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    /// First and last checked samples are kept even after the capture budget.
    pub sample_limit_reached: bool,
    pub poses: Vec<FixedMotionPose>,
    /// The measured machine posture at the finding, when the checker had one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub finding_pose: Option<FixedMotionPose>,
}

const EXTRA_POSES: usize = 2_048;

pub(super) struct FixedTrace {
    rows: Vec<FixedMotionRow>,
    visited: usize,
    extra_poses: usize,
    missing_geometry: Option<String>,
}

impl FixedTrace {
    pub(super) fn new(phase: &Phase, missing_geometry: Option<String>) -> Self {
        let mut moves = phase.events.iter().filter_map(|event| match event {
            Event::Move(leg) => Some(leg),
            _ => None,
        });
        let first = moves.next().expect("validated phase has a first move");
        let mut last = first;
        let mut rows = vec![row(
            boundary(&first.source.weld, Role::Entry, 0),
            phase.entry_seconds,
        )];
        for leg in moves {
            rows.push(row(leg.source.clone(), leg.seconds));
            last = leg;
        }
        rows.push(row(
            boundary(&last.source.weld, Role::Exit, phase.events.len()),
            phase.exit_seconds,
        ));
        Self {
            rows,
            visited: 0,
            extra_poses: EXTRA_POSES,
            missing_geometry,
        }
    }

    pub(super) fn begin(&mut self) -> &MotionSource {
        let row = &mut self.rows[self.visited];
        self.visited += 1;
        (row.status, row.reason) = if let Some(reason) = &self.missing_geometry {
            (
                Status::Unverified,
                Some(reason.clone()),
            )
        } else {
            (Status::Checked, None)
        };
        &row.source
    }

    pub(super) fn still(&mut self) {
        self.rows[self.visited - 1].seconds = Some(0.);
    }

    #[cfg(feature = "kernel")]
    pub(super) fn missing_bead(&mut self, reason: String) {
        let row = &mut self.rows[self.visited - 1];
        if row.status == Status::Checked {
            row.status = Status::Unverified;
            row.reason = Some(reason);
        }
    }

    pub(super) fn checked(&mut self, fraction: f64, axes: &[f64], tcp_in_base: RigidTransform) {
        let row = &mut self.rows[self.visited - 1];
        if row
            .poses
            .last()
            .is_some_and(|pose| pose.fraction == fraction)
        {
            return;
        }
        let pose = FixedMotionPose {
            fraction,
            axes: axes.to_vec(),
            tcp_in_base,
        };
        if row.poses.len() < 2 {
            row.poses.push(pose);
        } else if self.extra_poses > 0 {
            self.extra_poses -= 1;
            row.poses.push(pose);
        } else {
            row.sample_limit_reached = true;
            *row.poses.last_mut().expect("the row has samples") = pose;
        }
    }

    pub(super) fn finding(&mut self, findings: &[Finding], pose: Option<FixedMotionPose>) {
        let index = findings.len() - 1;
        let finding = &findings[index];
        let row = &mut self.rows[self.visited - 1];
        if row
            .finding_index
            .is_none_or(|old| priority(finding) > priority(&findings[old]))
        {
            row.status = if finding.is_unverified() {
                Status::Unverified
            } else {
                Status::Blocked
            };
            row.reason = None;
            row.finding_index = Some(index);
            row.finding_pose = pose;
        }
    }

    pub(super) fn finish(mut self) -> Vec<FixedMotionRow> {
        let mut time = Some(0.);
        for row in &mut self.rows {
            row.start_seconds = time;
            time = super::timeline::elapsed_after(time, row.seconds);
        }
        self.rows
    }
}

fn priority(finding: &Finding) -> u8 {
    match finding.detail {
        FindingKind::MissingTiming | FindingKind::BudgetExceeded => 0,
        FindingKind::ClearanceUnverified { .. } => 1,
        _ if finding.is_unverified() => 2,
        _ => 3,
    }
}

fn row(source: MotionSource, seconds: Option<f64>) -> FixedMotionRow {
    FixedMotionRow {
        process_on: source.role == Role::Deposit,
        source,
        start_seconds: None,
        seconds: super::check::checked_duration(seconds),
        status: Status::Unverified,
        finding_index: None,
        reason: Some("Earlier motion stopped the check".into()),
        sample_limit_reached: false,
        poses: Vec::new(),
        finding_pose: None,
    }
}

fn boundary(weld: &str, role: Role, leg: usize) -> MotionSource {
    MotionSource {
        weld: weld.to_owned(),
        leg,
        role,
        from_weld: None,
    }
}
