//! Geometric qualification positions and setup-relative refixture access.
use crate::panels::weld_qualification::{InclinedPosition, PositionReview, WeldPosition};
use brep_cam::model::Point3;
use brep_cam::post::weld::Event;
use brep_cam::weld::layers::PipeLayers;
use brep_cam::weld::sequence::Sequence;
use std::collections::BTreeMap;

/// A direction within ten degrees of an axis belongs to that geometric band.
const BAND_DEG: f64 = 10.0;
const ANGLE_EPSILON_DEG: f64 = 1.0e-9;

pub(super) fn upward(deg: f64) -> bool {
    deg > BAND_DEG + ANGLE_EPSILON_DEG
}

#[derive(Debug)]
pub(super) struct WeldDirections {
    pub approach_deg: Option<f64>,
    pub travel_deg: Option<f64>,
    pub torch_deg: Option<f64>,
    pub position: PositionReview,
}

fn elevation(z: f64) -> f64 {
    z.clamp(-1.0, 1.0).asin().to_degrees()
}

fn accumulate(highest: &mut Option<f64>, value: f64) {
    *highest = Some(highest.map_or(value, |old| old.max(value)));
}

fn level_position(torch: f64) -> WeldPosition {
    if upward(torch) {
        WeldPosition::Overhead
    } else if upward(-torch) {
        WeldPosition::Flat
    } else {
        WeldPosition::Horizontal
    }
}

fn vertical_position(travel: f64) -> WeldPosition {
    if travel > 0.0 { WeldPosition::VerticalUp } else { WeldPosition::VerticalDown }
}

pub(super) fn review(sequence: &Sequence, mut rotated: Option<&[Event]>, pipe_layers: Option<&PipeLayers>) -> Result<WeldDirections, String> {
    let mut result = WeldDirections {
        approach_deg: None, travel_deg: None, torch_deg: None,
        position: PositionReview { unknown: sequence.segments.is_empty(), ..PositionReview::default() },
    };
    let qualification_up = pipe_layers.map(|pipe| pipe.gravity_direction)
        .or_else(|| sequence.workpiece.map(|workpiece| workpiece.gravity_direction))
        .map_or(Point3::Z, |gravity| gravity.scale(-1.0));
    let mut inclines = BTreeMap::<(WeldPosition, bool), InclinedPosition>::new();
    for (index, segment) in sequence.segments.iter().enumerate() {
        let (events, directed_material_travel) = if let Some(remaining) = rotated {
            let (events, rest) = remaining.split_at_checked(segment.review.events.len())
                .ok_or_else(|| format!("{}: missing rotated pass poses", segment.key))?;
            rotated = Some(rest);
            let rotation = pipe_layers.and_then(|pipe| pipe.passes.get(index)).and_then(|pass| pass.rotation)
                .or_else(|| sequence.workpiece.and_then(|workpiece| workpiece.rotation))
                .ok_or_else(|| format!("{}: missing rotation for qualification", segment.key))?;
            let Some(Event::Approach(start)) = events.get(1) else {
                return Err(format!("{}: missing crown start for qualification", segment.key));
            };
            let tangent = rotation.axis.cross(start.root.sub(rotation.centre)).normalized()
                .ok_or_else(|| format!("{}: missing material direction at the crown", segment.key))?;
            (events, Some(tangent.scale(-rotation.sweep_deg.signum())))
        } else {
            (segment.review.events.as_slice(), None)
        };
        let mut previous: Option<&brep_cam::weld::Pose> = None;
        let mut measured = false;
        for event in events {
            let pose = match event {
                Event::Approach(pose) => {
                    // The actual entry motion is along negative torch Z.
                    accumulate(&mut result.approach_deg, elevation(-pose.z.z));
                    pose
                }
                Event::Deposit(pose) => pose,
                _ => continue,
            };
            if let Some((prior, direction)) = previous.and_then(|prior| {
                directed_material_travel.or_else(|| pose.root.sub(prior.root).normalized()).map(|direction| (prior, direction))
            }) {
                accumulate(&mut result.travel_deg, elevation(direction.z));
                let travel = elevation(direction.dot(qualification_up));
                measured = true;
                for torch_axis in [prior.z, pose.z] {
                    accumulate(&mut result.torch_deg, elevation(-torch_axis.z));
                    let torch = elevation(-torch_axis.dot(qualification_up));
                    let slope = travel.abs();
                    if !upward(slope) {
                        result.position.positions.insert(level_position(torch));
                    } else if !upward(90.0 - slope) {
                        result.position.positions.insert(vertical_position(travel));
                    } else {
                        let nearest = if slope >= 45.0 - ANGLE_EPSILON_DEG { vertical_position(travel) } else { level_position(torch) };
                        let sample = InclinedPosition {
                            nearest, travel_inclination_deg: travel, torch_rotation_deg: torch,
                        };
                        let strongest = inclines.entry((nearest, travel.is_sign_positive())).or_insert_with(|| sample.clone());
                        if (slope, torch.abs()) > (strongest.travel_inclination_deg.abs(), strongest.torch_rotation_deg.abs()) {
                            *strongest = sample;
                        }
                    }
                }
            }
            previous = Some(pose);
        }
        result.position.unknown |= !measured;
    }
    if rotated.is_some_and(|events| !events.is_empty()) {
        return Err("Rotated pass poses exceed the reviewed runs".into());
    }
    result.position.inclined = inclines.into_values().collect();
    Ok(result)
}
