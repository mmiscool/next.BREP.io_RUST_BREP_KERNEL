//! Non-executable, setup-space weld review interchange. Each pose includes the
//! root, centroid, contact tip, local X and Z, in that order.
mod series;
mod layers;
pub use layers::parse_layers;
pub use series::parse_sequence;
use crate::model::Point3 as P;
use crate::weld::{Angles,Joint,Pose,Run};

#[derive(Clone, Debug, PartialEq)]
pub enum Event {
    Approach(Pose),
    On,
    Deposit(Pose),
    Off,
    Retract(Pose),
}

#[derive(Clone, Debug, PartialEq)]
pub struct Review {
    pub setup: String,
    pub source: String,
    pub speed: f64,
    pub arc: Option<(P,P,f64)>,
    pub events: Vec<Event>,
}

fn valid_id(id: &str) -> bool { !id.is_empty() && !id.chars().any(char::is_whitespace) && !id.chars().any(char::is_control) }

pub fn plan(setup: &str, joint: &Joint, angles: Angles, speed: f64, clearance: f64) -> Result<Review,String> {
    if !valid_id(setup) || !valid_id(&joint.id) || !speed.is_finite() || speed <= 0.
        || !clearance.is_finite() || clearance <= 0. {
        return Err("review needs setup and weld IDs, positive mm/s and clearance".into());
    }
    let mut events = Vec::new();
    let mut approach = joint.pose(angles,0.)?;
    approach.tip = approach.tip.add(approach.z.scale(clearance));
    events.push(Event::Approach(approach));
    let mut retract = joint.pose(angles,1.)?;
    retract.tip = retract.tip.add(retract.z.scale(clearance));
    if !approach.tip.is_finite() || !retract.tip.is_finite() { return Err("invalid clearance".into()); }
    let (arc,steps) = match joint.run {
        Run::Line(_) => (None,1),
        Run::Arc { centre,axis,radians } => {
            let sweep = if angles.reverse { -radians } else { radians };
            let steps = if radians == std::f64::consts::TAU { 120 } else { (radians.to_degrees()/3.).ceil().max(2.) as usize };
            (Some((centre,axis,sweep)),steps)
        }
    };
    // Enter at the first pose with the process off, then follow the analytic run.
    events.push(Event::Approach(joint.pose(angles,0.)?));
    events.push(Event::On);
    for i in 1..=steps {
        events.push(Event::Deposit(joint.pose(angles,i as f64/steps as f64)?));
    }
    events.push(Event::Off);
    events.push(Event::Retract(retract));
    Ok(Review { setup:setup.into(),source:joint.id.clone(),speed,arc,events })
}

fn xyz(p:P) -> String { format!("{} {} {}",p.x,p.y,p.z) }

impl Review {
    pub fn text(&self) -> String {
        let mut out = format!("WELD-REVIEW/1 OFFLINE UNVERIFIED MM MM/S\nSETUP {} WELD {} F {}\n",self.setup,self.source,self.speed);
        match self.arc {
            Some((c,a,s)) => out.push_str(&format!("ARC {} {} {s}\n",xyz(c),xyz(a))),
            None => out.push_str("LINE\n"),
        }
        for event in &self.events {
            let (code,p) = match event {
                Event::On => { out.push_str("ON\n"); continue; }
                Event::Off => { out.push_str("OFF\n"); continue; }
                Event::Approach(p) => ("APPROACH",p),
                Event::Deposit(p) => ("WELD",p),
                Event::Retract(p) => ("RETRACT",p),
            };
            out.push_str(&format!("{code} {} {} {} {} {}\n",xyz(p.root),xyz(p.centroid),xyz(p.tip),xyz(p.x),xyz(p.z)));
        }
        out
    }
}

/// Independent reader for review round trips. No machine execution semantics.
pub fn parse(text:&str) -> Result<Review,String> {
    let mut lines = text.lines();
    let bad = "malformed or incomplete weld review";
    if lines.next()!=Some("WELD-REVIEW/1 OFFLINE UNVERIFIED MM MM/S") { return Err(bad.into()); }
    let header:Vec<_> = lines.next().ok_or(bad)?.split_whitespace().collect();
    let ["SETUP",setup,"WELD",source,"F",feed] = header.as_slice() else { return Err(bad.into()) };
    let speed = feed.parse::<f64>().map_err(|_| bad)?;
    if !valid_id(setup) || !valid_id(source) || !speed.is_finite() || speed<=0. { return Err(bad.into()); }
    let values = |s:&str,n:usize| -> Result<Vec<f64>,String> {
        let v:Vec<f64> = s.split_whitespace().map(str::parse).collect::<Result<_,_>>().map_err(|_| bad)?;
        if v.len()!=n || !v.iter().all(|x| x.is_finite()) { return Err(bad.into()); }
        Ok(v)
    };
    let p = |v:&[f64],i| P::new(v[i],v[i+1],v[i+2]);
    let geometry = lines.next().ok_or(bad)?;
    let arc = if geometry=="LINE" { None } else {
        let v = values(geometry.strip_prefix("ARC ").ok_or(bad)?,7)?;
        if (p(&v,3).length()-1.).abs()>1e-8 || v[6]==0. || v[6].abs()>std::f64::consts::TAU+1e-10 { return Err(bad.into()); }
        Some((p(&v,0),p(&v,3),v[6]))
    };
    let mut events = Vec::new();
    for line in lines {
        match line {
            "ON" => events.push(Event::On),
            "OFF" => events.push(Event::Off),
            _ => {
                let (kind,s) = line.split_once(' ').ok_or(bad)?;
                let v = values(s,15)?;
                let pose = Pose { root:p(&v,0),centroid:p(&v,3),tip:p(&v,6),x:p(&v,9),z:p(&v,12) };
                if (pose.x.length()-1.).abs()>1e-8 || (pose.z.length()-1.).abs()>1e-8 || pose.x.dot(pose.z).abs()>1e-8 {
                    return Err("invalid review frame".into());
                }
                events.push(match kind {
                    "APPROACH" => Event::Approach(pose),
                    "WELD" => Event::Deposit(pose),
                    "RETRACT" => Event::Retract(pose),
                    _ => return Err(bad.into()),
                });
            }
        }
    }
    let [Event::Approach(_),Event::Approach(_),Event::On,runs @ ..,Event::Off,Event::Retract(_)] = events.as_slice()
        else { return Err(bad.into()) };
    if runs.is_empty() || !runs.iter().all(|r| matches!(r,Event::Deposit(_))) { return Err(bad.into()); }
    Ok(Review { setup:setup.to_string(), source:source.to_string(), speed, arc, events })
}

