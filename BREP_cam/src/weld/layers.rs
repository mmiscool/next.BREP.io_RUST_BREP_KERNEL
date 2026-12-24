//! Work-plane review. The original root and section centroid remain available
//! for comparison. The actual contact target is tip minus CTWD along local Z.
use super::{Angles,Joint,Run,P};
use super::sequence::{Source,Ordering,Sequence,WorkpieceMotion,plan_sequence};
use crate::post::weld::Event;
use serde::{Deserialize,Serialize};
use std::collections::BTreeMap;

mod pipe;
pub use pipe::{PipeLayers, PipePass, plan_pipe_layers};

#[derive(Clone,Copy,Debug,Default,PartialEq,Eq,Serialize,Deserialize)]
#[cfg_attr(feature="schema",derive(schemars::JsonSchema))]
pub enum Weave { #[default] Straight, Triangle, Zigzag, Circle }

/// Width is peak to peak. Dwell holds the lateral extreme as forward travel continues.
#[derive(Clone,Copy,Debug,Default,PartialEq,Serialize,Deserialize)]
#[cfg_attr(feature="schema",derive(schemars::JsonSchema))]
#[serde(rename_all="camelCase",deny_unknown_fields,default)]
pub struct Technique {
    pub weave: Weave,
    pub width: f64,
    pub hz: f64,
    pub dwell: f64,
    pub height: f64,
    pub lateral: f64,
    /// Zero selects a single pass. Multiple layers require a supported groove.
    pub layers: u32,
}

#[derive(Clone,Debug)]
pub struct Guide {
    pub source:Source,
    /// Lateral interval relative to the root at the requested work height.
    limits:[f64;2],
    rise:f64,
}

fn basis(j:&Joint,f:f64) -> Result<(P,P),String> {
    let p = j.pose(Angles{reverse:false,ctwd:1.,work_deg:0.,travel_deg:0.},f)?;
    Ok((p.z.cross(p.x),p.z))
}

impl Guide {
    /// Intersect the exact triangular bead section with a constant work height.
    pub fn fillet(source:Source,t:Technique) -> Result<Self,String> {
        if t.layers>1 { return Err("Multiple layers require a verified groove fill".into()); }
        let j = &source.joint;
        let (y,z) = basis(j,0.)?;
        let mut limits = [0.;2];
        for (i,toe) in j.toes.iter().enumerate() {
            let v = toe.sub(j.root);
            let reach = v.dot(z);
            if !(reach>0. && t.height>=0. && t.height<=reach) {
                return Err(format!("{}: layer height leaves the supported legs",source.key()));
            }
            limits[i]=v.dot(y)*t.height/reach;
        }
        limits.sort_by(f64::total_cmp);
        Ok(Self {source,limits,rise:t.height})
    }
}

#[cfg(feature="kernel")]
pub fn groove(fill:&brep_kernel::feature_pipeline::GrooveFill,setup:&super::RigidTransform,t:Technique) -> Result<Vec<Guide>,String> {
    setup.validate().map_err(|_|"invalid groove setup")?;
    let map = |p:brep_kernel::Vec3| P::new(p.x,p.y,p.z);
    let origin = setup.apply_point(map(fill.origin));
    let vector = |v|setup.apply_vector(map(v));
    let (x,y,z) = (vector(fill.direction),vector(fill.across),vector(fill.opening));
    let bottom = fill.bands.first().ok_or("missing groove fill")?.bottom[0];
    let top = fill.bands.last().ok_or("missing groove fill")?.top[0];
    let n = t.layers.max(1);
    if n>128 { return Err("review up to 128 layers".into()); }
    let pitch = (top-bottom)/f64::from(n);
    if !pitch.is_finite() || !(t.height.abs()<pitch*0.5) { return Err("Keep the height offset inside each groove layer".into()); }
    let mut guides = Vec::new();
    for pass in 1..=n {
        let h = bottom+(f64::from(pass)-0.5)*pitch+t.height;
        let [left,right] = fill.bands.iter().find_map(|b| b.interval_at(h)).ok_or("Layer misses the fill")?;
        let width = right-left;
        if !width.is_finite() || width<=1e-9 { return Err("Groove has no width at this layer".into()); }
        let root = origin.add(z.scale(h)).add(y.scale((left+right)*0.5));
        // The opening and across directions define an orthogonal work frame.
        // These two symmetric guide vectors encode it for pose evaluation.
        let joint = Joint {id:fill.id.clone(),root,run:Run::Line(x.scale(fill.length)),
            toes:[root.sub(y.scale(width*0.5)),root.add(y.scale(width*0.5))],
            normals:[z.add(y),z.sub(y)]};
        let source = Source {joint,bead:fill.id.clone(),faces:fill.faces.clone(),far:false,
            pass,interval:1,tack:false,stations:[0.,fill.length]};
        guides.push(Guide {source,limits:[-width*0.5,width*0.5],rise:0.});
    }
    Ok(guides)
}

impl Technique {
    pub(crate) fn validate(self) -> Result<(),String> {
        if ![self.width,self.hz,self.dwell,self.height,self.lateral].iter().all(|v|v.is_finite()) {
            return Err("Non-finite weld technique".into());
        }
        if self.weave!=Weave::Straight && !(self.width>0. && self.hz>0. && self.dwell>=0. && self.hz*self.dwell<0.5) {
            return Err("Use positive width and frequency with two dwells shorter than a cycle".into());
        }
        if self.weave==Weave::Circle && self.dwell!=0. { return Err("Circle does not support dwell".into()); }
        Ok(())
    }
    fn radius(self) -> f64 { if self.weave==Weave::Straight {0.} else {self.width*0.5} }

    // One full cycle starts at centre for Triangle and on the negative edge
    // for Zigzag. Hold each turning point for the requested time.
    fn offset(self,phase:f64) -> (f64,f64) {
        let r = self.radius();
        match self.weave {
            Weave::Straight => (0.,self.lateral),
            Weave::Circle => {
                let (s,c) = (phase*std::f64::consts::TAU).sin_cos();
                (r*(1.-c),self.lateral+r*s)
            }
            Weave::Triangle|Weave::Zigzag => {
                let moving = 0.5-self.hz*self.dwell;
                let p = (phase+if self.weave==Weave::Triangle {moving*0.5} else {0.}).rem_euclid(1.);
                let f = if p<0.5 { (p/moving).min(1.) } else { 1.-((p-0.5)/moving).min(1.) };
                (0.,self.lateral+r*(2.*f-1.))
            }
        }
    }
}

fn stations(t:Technique,cycles:f64,arc_steps:usize,remaining:usize) -> Result<Vec<f64>,String> {
    let mut out = vec![0.,1.];
    let steps = if t.weave==Weave::Circle {128} else {4};
    if !cycles.is_finite() || cycles.ceil()*steps as f64+arc_steps as f64>remaining as f64 {
        return Err("Too many review stations. Reduce the frequency or run length".into());
    }
    for i in 1..arc_steps { out.push(i as f64/arc_steps as f64); }
    if cycles>0. {
        let moving = 0.5-t.hz*t.dwell;
        let shift = if t.weave==Weave::Triangle {moving*0.5} else {0.};
        for k in 0..=cycles.ceil() as usize {
            let mut add = |p:f64| {
                let f = (k as f64+p-shift)/cycles;
                if f>0. && f<1. {out.push(f);}
            };
            if t.weave==Weave::Circle {
                for i in 0..steps {add(i as f64/steps as f64);}
            } else {
                for p in [0.,moving,0.5,0.5+moving] {add(p);}
            }
        }
    }
    out.sort_by(f64::total_cmp);
    out.dedup_by(|a,b| (*a-*b).abs()<1e-13);
    Ok(out)
}

#[derive(Clone,Debug,PartialEq)]
pub struct LayerReview {
    pub sequence:Sequence,
    pub technique:Technique,
    pub ctwd:f64,
    pub pipe_layers: Option<PipeLayers>,
}

impl LayerReview {
    /// Process-on tip travel in setup space. Rotating layers hold the torch
    /// stationary during deposition. Air is measured separately.
    pub fn tip_distance(&self) -> f64 {
        if self.pipe_layers.as_ref().is_some_and(|pipe| pipe.motion == WorkpieceMotion::RotatedPipe) {
            return 0.0;
        }
        let mut total = 0.;
        for s in &self.sequence.segments {
            let mut previous = None::<P>;
            for event in &s.review.events {
                match *event {
                    Event::Approach(p) => previous=Some(p.tip),
                    Event::Deposit(p) => {
                        if let Some(a) = previous {total+=p.tip.distance(a);}
                        previous=Some(p.tip);
                    }
                    _ => {}
                }
            }
        }
        total
    }

    pub fn rotated_pipe_events(&self) -> Result<Option<Vec<Event>>, String> {
        let Some(pipe) = self.pipe_layers.as_ref().filter(|pipe| pipe.motion == WorkpieceMotion::RotatedPipe) else {
            return Ok(None);
        };
        if pipe.passes.len() != self.sequence.segments.len() {
            return Err("Rotated pipe layers disagree with the reviewed runs".into());
        }
        let mut events = Vec::new();
        for (pass, segment) in pipe.passes.iter().zip(&self.sequence.segments) {
            let rotation = pass.rotation.ok_or_else(|| format!("{}: missing pipe rotation", pass.run))?;
            events.extend(rotation.events(&segment.review)?);
        }
        Ok(Some(events))
    }
}

pub fn plan_layers(setup:&str,guides:&[Guide],order:&Ordering,procedure:&str,angles:Angles,
    speed:f64,clearance:f64,t:Technique) -> Result<LayerReview,String> {
    t.validate()?;
    let sources:Vec<_> = guides.iter().map(|g|g.source.clone()).collect();
    let mut sequence = plan_sequence(setup,&sources,order,procedure,angles,speed,clearance)?;
    let by_id:BTreeMap<_,_> = guides.iter().map(|g|(g.source.key(),g)).collect();
    let mut previous = None;
    let mut remaining = 200_000usize;
    for segment in &mut sequence.segments {
        let g = by_id[&segment.key];
        let j = &g.source.joint;
        if t.lateral-t.radius()<g.limits[0]-1e-9 || t.lateral+t.radius()>g.limits[1]+1e-9 {
            return Err(format!("{}: lateral offset or width leaves the verified section",segment.key));
        }
        let length = g.source.stations[1]-g.source.stations[0];
        let cycles = if t.weave==Weave::Straight {0.} else {length/speed*t.hz};
        let arc_steps = match j.run {
            Run::Line(_) => 1,
            Run::Arc {radians,..} => (radians.to_degrees()*2.).ceil().max(2.) as usize,
        };
        let fractions = stations(t,cycles,arc_steps,remaining)?;
        remaining = remaining.checked_sub(fractions.len()).ok_or("too many review stations")?;
        let angles = Angles {reverse:segment.reverse,..angles};
        let at = |f:f64| {
            let (advance,side) = t.offset(f*cycles);
            // Evaluate along the analytic root even on an arc. Clip the
            // longitudinal excursion to the run, never bridge a gap.
            let u = (f+advance/length).clamp(0.,1.);
            let mut pose = j.pose(angles,u)?;
            if u!=f { pose.root = j.pose(angles,f)?.root; }
            let (y,z) = basis(j,if angles.reverse {1.-u} else {u})?;
            pose.tip=pose.tip.add(z.scale(g.rise)).add(y.scale(side));
            if !pose.tip.is_finite() { return Err("invalid tip offset".to_string()); }
            Ok(pose)
        };
        let first = at(0.)?;
        let mut approach = first;
        approach.tip=first.tip.add(first.z.scale(clearance));
        let mut events = vec![Event::Approach(approach),Event::Approach(first),Event::On];
        for &f in &fractions[1..] { events.push(Event::Deposit(at(f)?)); }
        let mut last = at(1.)?;
        last.tip=last.tip.add(last.z.scale(clearance));
        events.extend([Event::Off,Event::Retract(last)]);
        segment.review.events=events;
        segment.transfer=previous.map(|p|[p,approach.tip]);
        previous=Some(last.tip);
    }
    let review = LayerReview {sequence,technique:t,ctwd:angles.ctwd,pipe_layers:None};
    if !review.tip_distance().is_finite() {return Err("invalid tip travel".into());}
    Ok(review)
}

