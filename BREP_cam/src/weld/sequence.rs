//! Ordered analogue of the phase-one plan. Source order is stable across
//! suggestions. A transfer joins raised poses with the process off.
use super::{Angles,Joint,Run,P};
use crate::post::weld::{plan,Event,Review};
use serde::{Serialize,Deserialize};
use std::collections::{BTreeMap,BTreeSet};

#[derive(Clone,Copy,Debug,Default,PartialEq,Eq,Serialize,Deserialize)]
#[cfg_attr(feature="schema",derive(schemars::JsonSchema))]
pub enum Strategy { #[default] Natural, Skip, Backstep, TackFirst }

#[derive(Clone,Debug,Serialize)]
pub struct Source {
    pub joint: Joint,
    pub bead: String,
    pub faces: [String;2],
    pub far: bool,
    pub pass: u32,
    pub interval: u32,
    pub tack: bool,
    pub stations: [f64;2],
}

impl Source {
    #[cfg(feature="kernel")]
    pub fn fitted(run:&brep_kernel::feature_pipeline::FilletRun,setup:&super::RigidTransform) -> Result<Self,String> {
        use brep_kernel::feature_pipeline::FilletSide;
        Ok(Self {
            joint:Joint::from_fillet(&run.joint,setup)?,bead:run.bead.clone(),
            faces:run.joint.faces.clone(),far:run.side==FilletSide::Far,pass:run.pass,
            interval:run.interval,tack:false,stations:run.stations,
        })
    }

    pub fn key(&self) -> String {
        format!("{}:{}:{}:{}",self.joint.id,if self.far {"F"} else {"N"},self.pass,self.interval)
    }
}

#[derive(Clone,Debug,Default)]
pub struct Ordering {
    pub strategy: Strategy,
    /// Signed one-based source indices. Negative toggles travel direction.
    /// An empty list uses input order. An explicit list must be complete.
    pub manual: Vec<i32>,
    /// One-based positions to leave untouched when proposing a new order.
    pub locked: Vec<usize>,
}

#[derive(Clone,Debug,PartialEq)]
pub struct Segment {
    pub key: String,
    pub bead: String,
    pub reverse: bool,
    pub review: Review,
    pub transfer: Option<[P;2]>,
}

#[derive(Clone,Debug,PartialEq)]
pub struct Sequence {
    pub procedure: String,
    pub fingerprint: String,
    pub segments: Vec<Segment>,
}

/// Stable change detector for authored inputs, never a security signature.
pub(crate) fn fingerprint(bytes:&[u8]) -> String {
    let hash = bytes.iter().fold(0xcbf29ce484222325_u64,|h,b| (h ^ u64::from(*b)).wrapping_mul(0x100000001b3));
    format!("{hash:016x}")
}

fn token(s:&str) -> bool {
    !s.is_empty() && !s.chars().any(|c| c.is_control() || c.is_whitespace())
}

impl Ordering {
    fn resolve(&self,sources:&[Source]) -> Result<Vec<(usize,bool)>,String> {
        let n = sources.len();
        let mut items = if self.manual.is_empty() {
            (0..n).map(|i|(i,false)).collect::<Vec<_>>()
        } else {
            let mut used = BTreeSet::new();
            if self.manual.len()!=n || self.manual.iter().any(|x| {
                let i = x.unsigned_abs() as usize;
                i==0 || i>n || !used.insert(i)
            }) { return Err("list each source once in run order".into()); }
            self.manual.iter().map(|x|(x.unsigned_abs() as usize-1,*x<0)).collect()
        };
        let locked:BTreeSet<_> = self.locked.iter().copied().collect();
        if locked.len()!=self.locked.len() || locked.iter().any(|i| *i==0 || *i>n) {
            return Err("invalid locked run position".into());
        }
        let free:Vec<_> = (0..n).filter(|i| !locked.contains(&(i+1))).collect();
        let mut next:Vec<_> = free.iter().map(|&i| items[i]).collect();
        match self.strategy {
            Strategy::Natural => {}
            Strategy::Skip => {
                next = next.iter().step_by(2).chain(next.iter().skip(1).step_by(2)).copied().collect();
            }
            Strategy::Backstep => for (_,reverse) in &mut next { *reverse = !*reverse; },
            Strategy::TackFirst => next.sort_by_key(|&(i,_)| !sources[i].tack),
        }
        for (i,value) in free.into_iter().zip(next) { items[i] = value; }
        let mut passes = BTreeMap::new();
        for &(i,_) in &items {
            let s = &sources[i];
            let pass = passes.entry((&s.joint.id,s.far,s.interval)).or_insert(0u32);
            if pass.checked_add(1)!=Some(s.pass) { return Err("missing or out-of-order weld pass".into()); }
            *pass = s.pass;
        }
        Ok(items)
    }
}

pub fn plan_sequence(setup:&str, sources:&[Source], order:&Ordering, procedure:&str,
    angles:Angles, speed:f64, clearance:f64) -> Result<Sequence,String> {
    if sources.is_empty() || !token(procedure) { return Err("select runs and a procedure identifier".into()); }
    let mut previous = None;
    let mut segments = Vec::new();
    for (i,flip) in order.resolve(sources)? {
        let source = &sources[i];
        let [lo,hi] = source.stations;
        let joint = &source.joint;
        let length = match joint.run {
            Run::Line(v) => v.length(),
            Run::Arc { centre,axis,radians } => {
                if (axis.length()-1.).abs()>1e-8 { return Err("invalid axis".into()); }
                axis.cross(joint.root.sub(centre)).length()*radians
            }
        };
        if !token(&source.bead) || source.interval==0 || !(0.<=lo && lo<hi && hi.is_finite())
            || !length.is_finite() || (length-(hi-lo)).abs()>1e-7*length.max(1.) {
            return Err("invalid run identity or seam interval".into());
        }
        let reverse = angles.reverse ^ flip;
        let review = plan(setup,joint,Angles { reverse,..angles },speed,clearance)?;
        let (Some(Event::Approach(start)),Some(Event::Retract(end))) = (review.events.first(),review.events.last())
            else { return Err("missing transfer pose".into()) };
        let transfer = previous.map(|p| [p,start.tip]);
        previous = Some(end.tip);
        segments.push(Segment { key:source.key(),bead:source.bead.clone(),reverse,review,transfer });
    }
    let bytes = serde_json::to_vec(&(setup,sources)).map_err(|e|e.to_string())?;
    Ok(Sequence { procedure:procedure.into(),fingerprint:fingerprint(&bytes),segments })
}

impl Sequence {
    /// Analytic root distance and contact-tip travel with the process off.
    pub fn distances(&self) -> (f64,f64) {
        let (mut root,mut air) = (0.,0.);
        for s in &self.segments {
            if let Some([a,b]) = s.transfer { air += a.distance(b); }
            if let (Some((c,a,sweep)),Some(Event::Approach(start))) = (s.review.arc,s.review.events.get(1)) {
                root += a.cross(start.root.sub(c)).length()*sweep.abs();
            }
            let mut last = None::<super::Pose>;
            for event in &s.review.events {
                match *event {
                    Event::Approach(p)|Event::Retract(p) => {
                        if let Some(q) = last { air += q.tip.distance(p.tip); }
                        last = Some(p);
                    }
                    Event::Deposit(p) => {
                        if let Some(q) = last.filter(|_|s.review.arc.is_none()) { root += q.root.distance(p.root); }
                        last = Some(p);
                    }
                    Event::On|Event::Off => {}
                }
            }
        }
        (root,air)
    }
}

