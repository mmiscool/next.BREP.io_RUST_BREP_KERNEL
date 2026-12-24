use super::{LayerReview, Technique, Weave};
use crate::post::weld::Event;
use crate::weld::sequence::{
    GravityStation, Ordering, PipeRotation, Sequence, Source, WorkpieceMotion, WorkpieceReview,
    fingerprint, plan_sequence,
};
use crate::weld::{Angles, P, RigidTransform, Run};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct PipeLayers {
    pub motion: WorkpieceMotion,
    pub root_radius_mm: f64,
    pub outside_radius_mm: f64,
    pub gravity_direction: P,
    pub passes: Vec<PipePass>,
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct PipePass {
    pub run: String,
    pub radius_mm: f64,
    pub height_mm: f64,
    pub length_mm: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rotation: Option<PipeRotation>,
    pub stations: [GravityStation; 4],
}

fn projected(vector: P, axis: P) -> P {
    vector.sub(axis.scale(vector.dot(axis)))
}

fn tolerance(centre: P, radius: f64) -> f64 {
    1e-9_f64.max(16.0 * f64::EPSILON * centre.length().max(radius))
}

fn layer_pitch(t: Technique, root: f64, outside: f64) -> Result<f64, String> {
    t.validate()?;
    if t.weave != Weave::Straight || t.width != 0.0 || t.hz != 0.0 || t.dwell != 0.0 {
        return Err(
            "Circumferential layers require straight stringers without weave settings".into(),
        );
    }
    if !(2..=128).contains(&t.layers) {
        return Err("Review 2 to 128 circumferential layers".into());
    }
    if !(root.is_finite() && outside.is_finite() && root > 0.0 && outside > root) {
        return Err("Circumferential layers require a verified radial V section".into());
    }
    let pitch = (outside - root) / f64::from(t.layers);
    if t.height.abs() >= pitch * 0.5 {
        return Err("Keep the height offset inside each circumferential layer".into());
    }
    Ok(pitch)
}

fn layer_height(index: usize, pitch: f64, offset: f64) -> f64 {
    (index as f64 + 0.5) * pitch + offset
}

/// Plan complete stringer circles from the radial/axial meridian of a solved V.
pub fn plan_pipe_layers(
    setup: &str,
    source: &Source,
    procedure: &str,
    angles: Angles,
    speed: f64,
    clearance: f64,
    gravity: P,
    motion: WorkpieceMotion,
    t: Technique,
) -> Result<LayerReview, String> {
    let Run::Arc {
        centre,
        axis,
        radians,
    } = source.joint.run
    else {
        return Err("Circumferential layers require a complete circular V".into());
    };
    let from_axis = source.joint.root.sub(centre);
    let root_radius = projected(from_axis, axis).length();
    let tol = tolerance(centre, root_radius);
    if radians != TAU || (axis.length() - 1.0).abs() > 1e-8 || from_axis.dot(axis).abs() > tol {
        return Err("Circumferential layers require an in-plane circular V root".into());
    }
    let radial = projected(from_axis, axis)
        .normalized()
        .ok_or("Missing radial V root")?;
    let offsets = source.joint.toes.map(|toe| toe.sub(source.joint.root));
    let depths = offsets.map(|offset| offset.dot(radial));
    let mut limits = offsets.map(|offset| offset.dot(axis));
    limits.sort_by(f64::total_cmp);
    if !((depths[0] - depths[1]).abs() <= tol
        && limits[0] < 0.0
        && limits[1] > 0.0
        && offsets
            .iter()
            .all(|offset| offset.dot(axis.cross(radial)).abs() <= tol))
    {
        return Err("Circumferential layers require two V toes at the same outside radius".into());
    }
    let outside = root_radius + (depths[0] + depths[1]) * 0.5;
    let pitch = layer_pitch(t, root_radius, outside)?;
    let shifted_centre = centre.add(axis.scale(t.lateral));
    let mut layers = Vec::with_capacity(t.layers as usize);
    for index in 0..t.layers as usize {
        let height = layer_height(index, pitch, t.height);
        let [left, right] = limits.map(|limit| limit * (height / (outside - root_radius)));
        let mut layer = source.clone();
        layer.pass = index as u32 + 1;
        if !(t.lateral >= left - tol && t.lateral <= right + tol) {
            return Err(format!(
                "{}: axial offset leaves the verified V flanks",
                layer.key()
            ));
        }
        let radius = root_radius + height;
        let centred_root = centre.add(radial.scale(radius));
        layer.joint.root = shifted_centre.add(radial.scale(radius));
        layer.joint.toes = [left, right].map(|side| centred_root.add(axis.scale(side)));
        layer.joint.run = Run::Arc {
            centre: shifted_centre,
            axis,
            radians,
        };
        layer.stations = [0.0, radius * TAU];
        layers.push(layer);
    }

    // The axial offset is built into the circles, preserving CTWD and the
    // direction to each actual target even with work and travel angles.
    let mut sequence = plan_sequence(
        setup,
        &layers,
        &Ordering::default(),
        procedure,
        angles,
        speed,
        clearance,
    )?;
    let pipe_layers = PipeLayers::checked(
        &sequence,
        t,
        angles.ctwd,
        root_radius,
        outside,
        gravity,
        motion,
    )?;
    let bytes = serde_json::to_vec(&(&sequence.fingerprint, source, t, gravity, motion))
        .map_err(|error| error.to_string())?;
    sequence.fingerprint = fingerprint(&bytes);
    Ok(LayerReview {
        sequence,
        technique: t,
        ctwd: angles.ctwd,
        pipe_layers: Some(pipe_layers),
    })
}

impl PipeLayers {
    pub(crate) fn checked(
        sequence: &Sequence,
        technique: Technique,
        ctwd: f64,
        root: f64,
        outside: f64,
        gravity: P,
        motion: WorkpieceMotion,
    ) -> Result<Self, String> {
        let pitch = layer_pitch(technique, root, outside)?;
        let segments = &sequence.segments;
        if sequence.workpiece.is_some() || segments.len() != technique.layers as usize {
            return Err("Wrong number or workpiece mode for circumferential layers".into());
        }
        let first = &segments[0];
        let Some((centre, axis, sweep)) = first.review.arc else {
            return Err("Missing first layer circle".into());
        };
        let tol = tolerance(centre, outside);
        let mut start_direction = None::<P>;
        let mut passes: Vec<PipePass> = Vec::with_capacity(segments.len());
        let mut previous_retract = None;
        for (index, segment) in segments.iter().enumerate() {
            let height = layer_height(index, pitch, technique.height);
            let radius = root + height;
            let bad = || {
                format!(
                    "{}: invalid circumferential layer circle or order",
                    segment.key
                )
            };
            if segment.key != format!("{}:N:{}:1", first.bead, index + 1)
                || segment.bead != first.bead
                || segment.review.source != first.bead
                || segment.review.arc != first.review.arc
                || segment.reverse != first.reverse
                || sweep != if segment.reverse { -TAU } else { TAU }
            {
                return Err(bad());
            }
            let [
                Event::Approach(raised),
                Event::Approach(start),
                Event::On,
                deposits @ ..,
                Event::Off,
                Event::Retract(retract),
            ] = segment.review.events.as_slice()
            else {
                return Err(bad());
            };
            let start_vector = start.root.sub(centre);
            let direction =
                *start_direction.get_or_insert(start_vector.normalized().ok_or_else(bad)?);
            if start_vector.distance(direction.scale(radius)) > tol
                || start_vector.dot(axis).abs() > tol
                || start.tip.sub(start.root).distance(start.z.scale(ctwd)) > tol
            {
                return Err(bad());
            }
            for (station, event) in deposits.iter().enumerate() {
                let Event::Deposit(pose) = event else {
                    return Err(bad());
                };
                let rotation = RigidTransform::axis_angle(
                    axis,
                    sweep * ((station + 1) as f64 / deposits.len() as f64),
                    P::ZERO,
                )
                .map_err(|_| bad())?;
                if rotation
                    .apply_vector(start_vector)
                    .distance(pose.root.sub(centre))
                    > 2.0 * tol
                    || pose.tip.sub(pose.root).distance(pose.z.scale(ctwd)) > tol
                {
                    return Err(bad());
                }
            }
            let workpiece = WorkpieceReview::pipe(segment, motion, gravity, index)
                .map_err(|reason| format!("{}: {reason}", segment.key))?;
            if let Some(previous) = passes.last() {
                let link = format!("{} → {}", previous.run, segment.key);
                let transfer = segment
                    .transfer
                    .ok_or_else(|| format!("{link}: missing process-off transfer"))?;
                let transfer =
                    if let (Some(from), Some(to)) = (previous.rotation, workpiece.rotation) {
                        let held_angle = from.angle_at(1.0);
                        if (held_angle - to.index_deg).abs() > 1e-8 {
                            return Err(format!(
                                "{link}: pipe index changes during the process-off transfer"
                            ));
                        }
                        let retract = previous_retract
                            .ok_or_else(|| format!("{link}: missing raised retract pose"))?;
                        [
                            from.pose_at(retract, held_angle)?.tip,
                            to.pose_at(*raised, to.index_deg)?.tip,
                        ]
                    } else {
                        transfer
                    };
                let [a, b] = transfer.map(|point| projected(point.sub(centre), axis));
                let delta = b.sub(a);
                let fraction = if delta.length_squared() > 0.0 {
                    (-a.dot(delta) / delta.length_squared()).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let nearest = a.add(delta.scale(fraction)).length();
                if !nearest.is_finite() || nearest <= outside + tol {
                    return Err(format!(
                        "{link}: raise the process-off transfer above the pipe OD"
                    ));
                }
            }
            previous_retract = Some(*retract);
            passes.push(PipePass {
                run: segment.key.clone(),
                radius_mm: radius,
                height_mm: height,
                length_mm: radius * TAU,
                rotation: workpiece.rotation,
                stations: workpiece.stations,
            });
        }
        Ok(Self {
            motion,
            root_radius_mm: root,
            outside_radius_mm: outside,
            gravity_direction: gravity,
            passes,
        })
    }
}

