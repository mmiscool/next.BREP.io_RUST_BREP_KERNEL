//! Controller-neutral offline kinematics and geometric review for weld jobs.
mod check;
mod clearance;
mod crown;
mod deposited;
pub use deposited::DepositedBeadReport;
#[cfg(feature = "kernel")]
pub use deposited::{DepositMotion, DepositedBead};
#[cfg(feature = "kernel")]
mod own_deposit;
#[cfg(feature = "kernel")]
mod fixed_clearance;
mod fixed_timeline;
#[cfg(feature = "kernel")]
mod workholding;
#[cfg(feature = "kernel")]
mod held;
#[cfg(feature = "kernel")]
mod links;
#[cfg(feature = "kernel")]
pub use workholding::{check_positioner_fixtures, FixtureBody, PositionerGeometry};
pub use check::{
    check_phase, CheckOptions, Event, Finding, FindingKind, FixedClearanceReport, Leg, MotionSource, Phase, PhaseGeometry, PhaseReport,
    Resolved, Role, Status, NOTICE,
};
mod kinematics;
pub use kinematics::{Frame, KinematicError, PoseTolerance};
mod positioner;
mod reach;
#[cfg(feature = "kernel")]
mod solid_pairs;
mod timeline;
mod travel;
pub use crown::CrownClearance;
#[cfg(feature = "kernel")]
pub use fixed_clearance::FixedObstacle;
pub use fixed_timeline::{FixedMotionPose, FixedMotionRow};
pub use positioner::{
    FixtureClearance, MachineLinkClearance, MachineLinkCoverage, MachineLinkObstacle, ParkedUnwind,
    PositionerOffLeg, PositionerOffMotion, PositionerPass, PositionerPassReview, PositionerReview,
};
pub use reach::{CrownBranch, CrownReach, CrownReachError};
pub use timeline::{PositionerMotionPose, PositionerMotionRow};
pub use travel::{plan_positioner_travel, TravelPass, TravelPlan, TravelPlanStatus, TravelStop, TravelTurn};

use crate::model::{Point3, RigidTransform, RotaryAxis};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

pub const VERSION: u32 = 1;
pub const CHECKER_VERSION: u32 = 17;

/// Lengths use mm, rotary angles use degrees, and speeds use units per second.
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct AxisLimits {
    pub name: String,
    pub min: f64,
    pub max: f64,
    pub speed: f64,
}

impl AxisLimits {
    fn validate(&self) -> Result<(), String> {
        if self.name.trim().is_empty()
            || !self.min.is_finite()
            || !self.max.is_finite()
            || !(self.min < self.max)
            || !self.speed.is_finite()
            || self.speed <= 0.0
        {
            return Err(format!(
                "axis {:?} requires a name, ordered limits and positive speed",
                self.name
            ));
        }
        Ok(())
    }

    fn contains(&self, value: f64) -> bool {
        value.is_finite() && value >= self.min && value <= self.max
    }
}

/// The fixed transform from the joint's zero frame to its parent link,
/// followed by rotation about the axis through the joint's own origin.
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct ArmJoint {
    pub joint_in_parent: RigidTransform,
    pub direction: Point3,
    pub limits: AxisLimits,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct GantryHead {
    /// +Z of the XYZ carriage. The tilt pivot rides on the swivel.
    pub swivel_origin: Point3,
    pub swivel: AxisLimits,
    /// +Y in the zero-swivel frame, with origin measured from the swivel pivot.
    pub tilt_origin: Point3,
    pub tilt: AxisLimits,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(
    tag = "kind",
    deny_unknown_fields,
    rename_all = "camelCase",
    rename_all_fields = "camelCase"
)]
pub enum Profile {
    Articulated {
        joints: Box<[ArmJoint; 6]>,
    },
    Gantry {
        linear: [AxisLimits; 3],
        head: Option<GantryHead>,
    },
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct WeldMachine {
    pub version: u32,
    pub profile: Profile,
    /// The calibrated TCP frame relative to the flange at zero mount offset.
    pub tool_in_flange: RigidTransform,
    /// Optional workpiece rotary axis in machine-base coordinates.
    pub positioner: Option<RotaryAxis>,
    /// Required for continuous rotation. A fixed index does not need a speed.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub positioner_speed_deg_sec: Option<f64>,
    pub clearance_mm: f64,
}

impl WeldMachine {
    pub fn limits(&self) -> Vec<&AxisLimits> {
        match &self.profile {
            Profile::Articulated { joints } => joints.iter().map(|joint| &joint.limits).collect(),
            Profile::Gantry { linear, head } => {
                let mut axes: Vec<_> = linear.iter().collect();
                if let Some(head) = head {
                    axes.extend([&head.swivel, &head.tilt]);
                }
                axes
            }
        }
    }

    pub fn is_rotary(&self, axis: usize) -> bool {
        matches!(self.profile, Profile::Articulated { .. }) || axis >= 3
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.version != VERSION {
            return Err(format!(
                "unsupported weld machine revision {}",
                self.version
            ));
        }
        self.tool_in_flange
            .validate()
            .map_err(|error| format!("torch TCP: {error}"))?;
        finite_scale(self.tool_in_flange.translation, "torch TCP")?;
        if !self.clearance_mm.is_finite() || self.clearance_mm < 0.0 {
            return Err("torch clearance needs a finite, nonnegative distance".into());
        }
        let mut names = BTreeSet::new();
        for axis in self.limits() {
            axis.validate()?;
            if !names.insert(axis.name.as_str()) {
                return Err(format!("duplicate machine axis {}", axis.name));
            }
        }
        match &self.profile {
            Profile::Articulated { joints } => {
                for joint in joints.iter() {
                    joint
                        .joint_in_parent
                        .validate()
                        .map_err(|error| format!("{}: {error}", joint.limits.name))?;
                    finite_scale(joint.joint_in_parent.translation, &joint.limits.name)?;
                    if joint.direction.normalized().is_none() {
                        return Err(format!(
                            "{}: needs a finite joint direction",
                            joint.limits.name
                        ));
                    }
                }
            }
            Profile::Gantry {
                head: Some(head), ..
            } => {
                finite_scale(head.swivel_origin, &head.swivel.name)?;
                finite_scale(head.tilt_origin, &head.tilt.name)?;
            }
            Profile::Gantry { head: None, .. } => {}
        }
        if let Some(axis) = &self.positioner {
            axis.validate()?;
            finite_scale(axis.origin, &axis.name)?;
            if !names.insert(&axis.name) {
                return Err(format!("duplicate positioner axis {}", axis.name));
            }
            if axis.limits_deg.is_none() {
                return Err(format!(
                    "positioner {} requires declared angle limits",
                    axis.name
                ));
            }
        }
        if self.positioner_speed_deg_sec.is_some_and(|speed| {
            self.positioner.is_none() || !speed.is_finite() || speed <= 0.0
        }) {
            return Err("positioner speed requires a declared axis and a positive finite limit".into());
        }
        Ok(())
    }

    /// Transform a part at its declared index from its zero-index placement.
    pub fn indexed_part(&self, angle_deg: Option<f64>) -> Result<RigidTransform, String> {
        match (&self.positioner, angle_deg) {
            (None, None) => Ok(RigidTransform::identity()),
            (None, Some(_)) => {
                Err("setup specifies an index but the machine has no positioner".into())
            }
            (Some(axis), None) => Err(format!(
                "setup requires a fixed angle for positioner {}",
                axis.name
            )),
            (Some(axis), Some(angle)) => {
                let [min, max] = axis
                    .limits_deg
                    .ok_or_else(|| format!("positioner {} needs limits", axis.name))?;
                if !angle.is_finite() || angle < min || angle > max {
                    return Err(format!(
                        "positioner {} index is outside {min}–{max} degrees",
                        axis.name
                    ));
                }
                positioner_pose(axis, angle)
            }
        }
    }
}

fn positioner_pose(axis: &RotaryAxis, angle_deg: f64) -> Result<RigidTransform, String> {
    let mut pose = RigidTransform::axis_angle(axis.direction, angle_deg.to_radians(), Point3::ZERO)
        .map_err(|error| error.to_string())?;
    pose.translation = axis.origin.sub(pose.apply_vector(axis.origin));
    Ok(pose)
}

fn finite_scale(point: Point3, label: &str) -> Result<(), String> {
    if point.length_squared().is_finite() {
        Ok(())
    } else {
        Err(format!("{label}: coordinates exceed the numeric range"))
    }
}

