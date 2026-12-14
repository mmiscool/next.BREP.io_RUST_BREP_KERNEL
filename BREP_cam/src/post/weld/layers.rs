//! Review envelope for sampled work-plane motion. No machine semantics.
use super::parse_sequence;
use crate::weld::{layers::{LayerReview,Technique},sequence::fingerprint};

const VERSION:&str = "WELD-REVIEW/3 OFFLINE UNVERIFIED MM MM/S";

impl LayerReview {
    pub fn text(&self) -> String {
        let section = serde_json::to_string(&self.technique).expect("numeric technique");
        let body = format!("{VERSION}\nCTWD {}\nTECHNIQUE {section}\n{}",self.ctwd,self.sequence.text());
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
    let sequence = parse_sequence(parts.next().ok_or(bad)?)?;
    let review = LayerReview {sequence,technique,ctwd};
    if !review.tip_distance().is_finite() { return Err(bad.into()); }
    Ok(review)
}

