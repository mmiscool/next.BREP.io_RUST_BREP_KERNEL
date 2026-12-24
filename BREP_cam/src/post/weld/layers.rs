//! Review envelope for sampled work-plane motion. No machine semantics.
use super::parse_sequence;
use crate::weld::{layers::{LayerReview,PipeLayers,Technique},sequence::{WorkpieceMotion,fingerprint}};

const VERSION:&str = "WELD-REVIEW/3 OFFLINE UNVERIFIED MM MM/S";

fn pipe_mode(motion: WorkpieceMotion) -> &'static str {
    match motion {
        WorkpieceMotion::FixedPipe => "FIXED_PIPE_TORCH_TRAVELS",
        WorkpieceMotion::RotatedPipe => "ROTATED_PIPE_TORCH_STATIONARY",
    }
}

impl LayerReview {
    pub fn text(&self) -> String {
        let section = serde_json::to_string(&self.technique).expect("numeric technique");
        let mut body = format!("{VERSION}\nCTWD {}\nTECHNIQUE {section}\n",self.ctwd);
        if let Some(pipe) = &self.pipe_layers {
            let description = serde_json::to_string(pipe).expect("numeric pipe layers");
            body.push_str(&format!("PIPE_LAYERS {} {description}\n", pipe_mode(pipe.motion)));
        }
        body.push_str(&self.sequence.text());
        format!("{body}ENDLAYERS {}\n",fingerprint(body.as_bytes()))
    }
}

pub fn parse_layers(text:&str) -> Result<LayerReview,String> {
    let bad = "invalid layer review";
    let (body,digest) = text.rsplit_once("ENDLAYERS ").ok_or(bad)?;
    if digest.strip_suffix('\n')!=Some(fingerprint(body.as_bytes()).as_str()) { return Err(bad.into()); }
    let mut parts = body.splitn(4,'\n');
    if parts.next()!=Some(VERSION) { return Err(bad.into()); }
    let ctwd:f64 = parts.next().and_then(|s|s.strip_prefix("CTWD ")).ok_or(bad)?.parse().map_err(|_|bad)?;
    if !ctwd.is_finite() || ctwd<=0. { return Err(bad.into()); }
    let technique:Technique = serde_json::from_str(parts.next().and_then(|s|s.strip_prefix("TECHNIQUE ")).ok_or(bad)?)
        .map_err(|_|bad)?;
    technique.validate()?;
    let tail = parts.next().ok_or(bad)?;
    let (pipe_layers, runs) = if let Some(pipe) = tail.strip_prefix("PIPE_LAYERS ") {
        let (header, runs) = pipe.split_once('\n').ok_or(bad)?;
        let (mode, data) = header.split_once(' ').ok_or(bad)?;
        let pipe = serde_json::from_str::<PipeLayers>(data).map_err(|_|bad)?;
        if mode != pipe_mode(pipe.motion) { return Err("Circumferential layer motion disagrees with the header".into()); }
        (Some(pipe), runs)
    } else {
        (None, tail)
    };
    let sequence = parse_sequence(runs)?;
    if let Some(pipe) = &pipe_layers {
        if PipeLayers::checked(&sequence, technique, ctwd, pipe.root_radius_mm, pipe.outside_radius_mm, pipe.gravity_direction, pipe.motion)? != *pipe {
            return Err("Circumferential layer description disagrees with the run geometry".into());
        }
    } else if sequence.segments.iter().any(|segment| segment.review.arc.is_some_and(|(_, _, sweep)| {
        sweep.abs() == std::f64::consts::TAU
    })) && technique.layers > 1 {
        return Err("Missing circumferential layer description".into());
    }
    let review = LayerReview {sequence,technique,ctwd,pipe_layers};
    if !review.tip_distance().is_finite() { return Err(bad.into()); }
    Ok(review)
}

