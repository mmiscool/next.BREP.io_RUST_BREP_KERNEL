//! Ordered analogue of the phase-one plan. Source order is stable across
//! suggestions. A transfer joins raised poses with the process off.
use super::{Angles,Joint,Run,P};
use crate::post::weld::{plan,Event,Review};
use serde::{Serialize,Deserialize};
use std::collections::{BTreeMap,BTreeSet};

mod pipe;
pub use pipe::{crown_clock_change, PipeRotation, CROWN_CLOCK_TOLERANCE_DEG};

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

    #[cfg(feature = "kernel")]
    pub fn circumferential(
        groove: &brep_kernel::feature_pipeline::CircumferentialGroove,
        frame: &super::RigidTransform,
    ) -> Result<Self, String> {
        use std::f64::consts::TAU;

        frame.validate().map_err(|_| "invalid groove setup")?;
        let point = |p: brep_kernel::Vec3| frame.apply_point(P::new(p.x, p.y, p.z));
        let vector = |v: brep_kernel::Vec3| frame.apply_vector(P::new(v.x, v.y, v.z));
        Ok(Self {
            joint: Joint {
                id: groove.id.clone(),
                root: point(groove.root),
                toes: groove.toes.map(point),
                normals: groove.normals.map(vector),
                run: Run::Arc { centre: point(groove.centre), axis: vector(groove.axis), radians: TAU },
            },
            bead: groove.id.clone(),
            faces: groove.faces.clone(),
            far: false,
            pass: 1,
            interval: 1,
            tack: false,
            stations: [0.0, TAU * groove.root.sub(groove.centre).length()],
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
    pub workpiece: Option<WorkpieceReview>,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Deserialize, Serialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub enum WorkpieceMotion {
    #[default]
    FixedPipe,
    RotatedPipe,
}

#[derive(Clone, Copy, Debug, PartialEq, Deserialize, Serialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct GravityStation {
    pub travel_deg: u16,
    pub torch_to_gravity_deg: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub workpiece_deg: Option<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct WorkpieceReview {
    pub motion: WorkpieceMotion,
    pub gravity_direction: P,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rotation: Option<PipeRotation>,
    pub stations: [GravityStation; 4],
}

impl WorkpieceReview {
    pub(crate) const QUARTER_TURNS: [u16; 4] = [0, 90, 180, 270];

    pub(crate) fn pipe(segment: &Segment, motion: WorkpieceMotion, gravity_direction: P, completed_turns: usize) -> Result<Self, String> {
        let bad = "pipe review needs one complete circular pass and a unit gravity direction";
        let review = &segment.review;
        let indices = quarter_turn_events(review).ok_or(bad)?;
        if !gravity_direction.is_finite() || (gravity_direction.length() - 1.0).abs() > 1e-8 {
            return Err(bad.into());
        }
        let rotation = match motion {
            WorkpieceMotion::FixedPipe => None,
            WorkpieceMotion::RotatedPipe => {
                let mut rotation = PipeRotation::from_review(review, gravity_direction)?;
                rotation.index_deg += completed_turns as f64 * rotation.sweep_deg;
                Some(rotation)
            }
        };
        let mut stations = Self::QUARTER_TURNS.map(|travel_deg| GravityStation {
            travel_deg, torch_to_gravity_deg: 0.0, workpiece_deg: None,
        });
        for (station, index) in stations.iter_mut().zip(indices) {
            let (Event::Approach(pose) | Event::Deposit(pose)) = &review.events[index] else { return Err(bad.into()); };
            let mut pose = *pose;
            if let Some(rotation) = rotation {
                let angle = rotation.angle_at(f64::from(station.travel_deg) / 360.0);
                pose = rotation.pose_at(pose, angle)?;
                station.workpiece_deg = Some(angle);
            }
            // The torch points from its contact tip toward the root, along -Z.
            let torch = pose.z.scale(-1.0);
            station.torch_to_gravity_deg = torch.cross(gravity_direction).length()
                .atan2(torch.dot(gravity_direction)).to_degrees();
        }
        Ok(Self { motion, gravity_direction, rotation, stations })
    }
}

fn quarter_turn_events(review: &Review) -> Option<[usize; 4]> {
    let (_, _, sweep) = review.arc?;
    let [Event::Approach(_), Event::Approach(_), Event::On, deposit @ .., Event::Off, Event::Retract(_)] = review.events.as_slice()
        else { return None; };
    if sweep.abs() != std::f64::consts::TAU || deposit.is_empty() || deposit.len() % 4 != 0 {
        return None;
    }
    let quarter = deposit.len() / 4;
    Some([1, 2 + quarter, 2 + 2 * quarter, 2 + 3 * quarter])
}

impl Segment {
    pub fn pipe_station_events(&self) -> Option<[usize; 4]> {
        quarter_turn_events(&self.review)
    }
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
    Ok(Sequence { procedure:procedure.into(),fingerprint:fingerprint(&bytes),segments,workpiece:None })
}

pub fn plan_pipe(
    setup: &str,
    source: &Source,
    procedure: &str,
    angles: Angles,
    speed: f64,
    clearance: f64,
    gravity_direction: P,
    motion: WorkpieceMotion,
) -> Result<Sequence, String> {
    let mut sequence = plan_sequence(setup, std::slice::from_ref(source), &Ordering::default(),
        procedure, angles, speed, clearance)?;
    sequence.describe_pipe(motion, gravity_direction)?;
    // The same local circle can be presented to gravity at a different angle.
    let bytes = serde_json::to_vec(&(&sequence.fingerprint, motion, gravity_direction))
        .map_err(|error| error.to_string())?;
    sequence.fingerprint = fingerprint(&bytes);
    Ok(sequence)
}

impl Sequence {
    pub(crate) fn describe_pipe(&mut self, motion: WorkpieceMotion, gravity_direction: P) -> Result<(), String> {
        let [segment] = self.segments.as_slice() else {
            return Err("pipe review needs one complete circular pass".into());
        };
        self.workpiece = Some(WorkpieceReview::pipe(segment, motion, gravity_direction, 0)?);
        Ok(())
    }

    /// The material-frame run is retained for the seam and distances. This
    /// view follows the actual torch in setup space while the pipe rotates.
    pub fn rotated_pipe_events(&self) -> Result<Option<Vec<Event>>, String> {
        let Some(rotation) = self.workpiece.and_then(|workpiece| workpiece.rotation) else { return Ok(None); };
        let [segment] = self.segments.as_slice() else { return Err("rotated pipe needs one run".into()); };
        rotation.events(&segment.review).map(Some)
    }

    pub fn workpiece_station_events(&self) -> Option<[usize; 4]> {
        self.workpiece?;
        quarter_turn_events(&self.segments.first()?.review)
    }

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

