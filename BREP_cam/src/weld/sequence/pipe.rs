use super::{P, quarter_turn_events};
use crate::model::RigidTransform;
use crate::post::weld::{Event, Review};
use crate::weld::Pose;
use serde::{Deserialize, Serialize};

pub const CROWN_CLOCK_TOLERANCE_DEG: f64 = 1e-7;

/// Short signed move between two clocks expressed about the same axis.
/// At exactly half a turn choose the positive direction.
pub fn crown_clock_change(from_deg: f64, to_deg: f64) -> f64 {
    let delta = (to_deg.rem_euclid(360.) - from_deg.rem_euclid(360.)).rem_euclid(360.);
    if delta > 180. { delta - 360. } else { delta }
}

/// Analytic workpiece motion about the solved seam axis, in setup space.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize, Serialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct PipeRotation {
    pub centre: P,
    pub axis: P,
    pub index_deg: f64,
    pub sweep_deg: f64,
    pub rate_deg_sec: f64,
}

impl PipeRotation {
    /// Short clock change about this pipe's axis. The caller verifies coaxiality.
    pub fn clock_change_to(self, next: Self) -> f64 {
        let clock = if self.axis.dot(next.axis) < 0. { -next.index_deg } else { next.index_deg };
        crown_clock_change(self.index_deg, clock)
    }

    pub(super) fn from_review(review: &Review, down: P) -> Result<Self, String> {
        let bad = "rotated pipe needs a complete circular run with a verified root radius";
        let (centre, axis, sweep) = review.arc.ok_or(bad)?;
        let Some(Event::Approach(start)) = review.events.get(1) else { return Err(bad.into()); };
        let vertical = axis.dot(down);
        let inclination = vertical.abs().min(1.0).asin().to_degrees();
        if inclination > 10.0 + 1e-10 {
            return Err(format!("Rotated pipe needs an axis within 10° of horizontal. The solved axis is inclined {inclination:.2}°."));
        }
        let radial = start.root.sub(centre);
        let radial = radial.sub(axis.scale(radial.dot(axis)));
        let crown = axis.scale(vertical).sub(down).normalized().ok_or(bad)?;
        let start_radial = radial.normalized().ok_or(bad)?;
        let sine = axis.dot(start_radial.cross(crown));
        let cosine = start_radial.dot(crown);
        // The same underside index can be described by either half-turn.
        let index_deg = if sine.abs() <= 1e-14 && cosine < 0.0 { 180.0 } else { sine.atan2(cosine).to_degrees() };
        let sweep_deg = -sweep.to_degrees();
        let rate_deg_sec = (-sweep.signum() * (review.speed / radial.length())).to_degrees();
        if !rate_deg_sec.is_finite() || rate_deg_sec == 0.0 {
            return Err("Rotated pipe speed is outside the review range".into());
        }
        let rotation = Self { centre, axis, index_deg, sweep_deg, rate_deg_sec };
        rotation.check_stationary(review)?;
        Ok(rotation)
    }

    pub(crate) fn angle_at(self, fraction: f64) -> f64 {
        self.index_deg + self.sweep_deg * fraction
    }

    pub(crate) fn pose_at(self, pose: Pose, angle_deg: f64) -> Result<Pose, String> {
        let rotation = RigidTransform::axis_angle(self.axis, angle_deg.rem_euclid(360.0).to_radians(), P::ZERO)
            .map_err(|_| "invalid pipe rotation")?;
        let point = |value: P| self.centre.add(rotation.apply_vector(value.sub(self.centre)));
        let output = Pose {
            root: point(pose.root), centroid: point(pose.centroid), tip: point(pose.tip),
            x: rotation.apply_vector(pose.x), z: rotation.apply_vector(pose.z),
        };
        if !output.root.is_finite() || !output.centroid.is_finite() || !output.tip.is_finite() {
            return Err("non-finite torch pose during pipe rotation".into());
        }
        Ok(output)
    }

    pub(crate) fn events(self, review: &Review) -> Result<Vec<Event>, String> {
        if quarter_turn_events(review).is_none() { return Err("rotated pipe needs one complete circular pass".into()); }
        let samples = review.events.len() - 5;
        review.events.iter().enumerate().map(|(index, event)| {
            let fraction = index.saturating_sub(2).min(samples) as f64 / samples as f64;
            let at = |pose| self.pose_at(pose, self.angle_at(fraction));
            Ok(match *event {
                Event::Approach(pose) => Event::Approach(at(pose)?),
                Event::Deposit(pose) => Event::Deposit(at(pose)?),
                Event::Retract(pose) => Event::Retract(at(pose)?),
                Event::On => Event::On,
                Event::Off => Event::Off,
            })
        }).collect()
    }

    fn check_stationary(self, review: &Review) -> Result<(), String> {
        let events = self.events(review)?;
        let [_, Event::Approach(start), Event::On, deposition @ .., Event::Off, _] = events.as_slice() else {
            return Err("rotated pipe needs one complete circular pass".into());
        };
        let scale = start.root.distance(self.centre).max(start.tip.distance(start.root)).max(1.0);
        let coord = self.centre.x.abs().max(self.centre.y.abs()).max(self.centre.z.abs());
        let tolerance = scale * 1e-8 + coord * (8.0 * f64::EPSILON);
        for event in deposition {
            let Event::Deposit(pose) = event else { return Err("rotated pipe deposition event is missing".into()); };
            if pose.root.distance(start.root) > tolerance || pose.centroid.distance(start.centroid) > tolerance
                || pose.tip.distance(start.tip) > tolerance || pose.x.distance(start.x) > 1e-8 || pose.z.distance(start.z) > 1e-8
            {
                return Err("planned pipe rotation does not keep the full torch pose stationary".into());
            }
        }
        Ok(())
    }
}
