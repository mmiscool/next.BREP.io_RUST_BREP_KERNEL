//! Exact clearance of declared solids along fixed-stock machine motion.
use super::clearance::{motion_bound, shape_radius};
use super::solid_pairs::{
    arm_self_pair, sample_pair, Margin, PairResult, SolidAt, MAX_EXACT_CHECKS_PER_PHASE,
};
use super::{DepositMotion, DepositedBead, DepositedBeadReport, FindingKind, Frame, MachineLinkCoverage, MachineLinkObstacle, Profile, WeldMachine};
use crate::cancel::Cancelled;
use crate::kernel_adapter::solid_clearance;
use crate::model::{Bounds3, Link, LinkSolid, Point3, RigidTransform};
use crate::{Runner, Tolerance};
use brep_kernel::BrepSolid;
use std::ops::Range;

pub struct FixedObstacle {
    pub name: String,
    pub solid: Option<BrepSolid>,
    pub in_base: RigidTransform,
    pub kind: MachineLinkObstacle,
}

struct Body {
    name: String,
    solid: BrepSolid,
    bounds: Bounds3,
}

impl Body {
    fn new(name: String, solid: BrepSolid) -> Result<Self, String> {
        // The enclosing positive-weight control hull is independent of display
        // tessellation and bounds the solid's boundary even between mesh nodes.
        let (bounds, _) = solid_clearance::control_envelope(&solid, Point3::ZERO, Point3::Z)?;
        Ok(Self {
            name,
            solid,
            bounds,
        })
    }

    fn at(&self, pose: RigidTransform) -> SolidAt<'_> {
        SolidAt {
            solid: &self.solid,
            bounds: self.bounds,
            pose: Some(pose),
        }
    }
}

struct Envelope {
    body: Body,
    link: Link,
    radius: f64,
}

impl Envelope {
    fn pose(&self, frame: &Frame) -> RigidTransform {
        match self.link {
            Link::Base => RigidTransform::identity(),
            Link::Joint { index } => frame.links[index],
            Link::Tool => frame.tcp,
            Link::Part => unreachable!("part envelopes are registered obstacles"),
        }
    }
}

struct Obstacle {
    body: Body,
    pose: RigidTransform,
    kind: MachineLinkObstacle,
    active: Range<usize>,
    motion: Option<DepositMotion>,
}

pub(super) struct FixedClearance {
    envelopes: Vec<Envelope>,
    obstacles: Vec<Obstacle>,
    self_pairs: Vec<(usize, usize)>,
    pub missing: Vec<String>,
    pub available_obstacles: Vec<String>,
    pub pairs_tested: usize,
    pub exact_budget: usize,
    pub exact_remaining: usize,
    station: usize,
}

impl FixedClearance {
    pub(super) fn new(
        machine: &WeldMachine,
        solids: &[LinkSolid],
        obstacles: &[FixedObstacle],
        part_in_base: RigidTransform,
        interval_limit: usize,
        runner: &mut Runner<'_>,
    ) -> Result<Self, Cancelled> {
        let mut envelopes = Vec::new();
        let mut bodies = Vec::new();
        let mut missing = Vec::new();
        let mut available_obstacles = Vec::new();
        for named in obstacles {
            runner.work(1, "weld-machine-exact-obstacles", 0, obstacles.len() as u64)?;
            match prepare(named) {
                Ok(body) => {
                    available_obstacles.push(named.name.clone());
                    bodies.push(Obstacle {
                        body,
                        pose: named.in_base,
                        kind: named.kind,
                        active: 0..usize::MAX,
                        motion: None,
                    });
                }
                Err(error) => missing.push(format!("{}: {error}", named.name)),
            }
        }
        for solid in solids {
            runner.token().check()?;
            let body = solid_clearance::link_shape(&solid.shape)
                .and_then(|exact| Body::new(solid.name.clone(), exact));
            match body {
                Ok(body) if solid.link == Link::Part => {
                    available_obstacles.push(solid.name.clone());
                    bodies.push(Obstacle {
                        body,
                        pose: part_in_base,
                        kind: MachineLinkObstacle::Stock,
                        active: 0..usize::MAX,
                        motion: None,
                    });
                }
                Ok(body) => envelopes.push(Envelope {
                    body,
                    link: solid.link,
                    radius: shape_radius(&solid.shape),
                }),
                Err(error) => missing.push(format!("{}: {error}", solid.name)),
            }
        }
        let mut self_pairs = Vec::new();
        if matches!(machine.profile, Profile::Articulated { .. }) {
            let joint_count = machine.limits().len();
            for (i, a) in envelopes.iter().enumerate() {
                for (j, b) in envelopes.iter().enumerate().skip(i + 1) {
                    if arm_self_pair(a.link, b.link, joint_count) {
                        self_pairs.push((i, j));
                    }
                }
            }
        }
        let exact_budget = interval_limit.min(MAX_EXACT_CHECKS_PER_PHASE);
        Ok(Self {
            envelopes,
            obstacles: bodies,
            self_pairs,
            missing,
            available_obstacles,
            pairs_tested: 0,
            exact_budget,
            exact_remaining: exact_budget,
            station: 0,
        })
    }

    pub(super) fn add_bead(&mut self, bead: &DepositedBead<'_>, pose: RigidTransform) -> DepositedBeadReport {
        let prepared = bead.solid.map_err(str::to_owned).and_then(|solid| {
            prepare_solid(bead.name.unwrap_or(bead.pass), solid, pose)
        });
        match prepared {
            Ok(body) => {
                let size = body.bounds.max.sub(body.bounds.min);
                self.obstacles.push(Obstacle {
                    body, pose, kind: MachineLinkObstacle::DepositedBead, active: bead.active.clone(),
                    motion: bead.motion.cloned(),
                });
                bead.coverage(Ok(size))
            }
            Err(reason) => bead.coverage(Err(reason)),
        }
    }

    pub(super) fn advance(&mut self, station: usize) -> bool {
        let activated = self.obstacles.iter().any(|body| {
            body.kind == MachineLinkObstacle::DepositedBead
                && body.active.contains(&station) && !body.active.contains(&self.station)
        });
        self.station = station;
        activated
    }

    pub(super) fn is_depositing(&self) -> bool {
        self.obstacles.iter().any(|obstacle| {
            obstacle.motion.as_ref().is_some_and(|motion| {
                motion.progress(self.station, [0., 1.]).is_some()
            })
        })
    }

    pub(super) fn coverage(&self, missing: Vec<String>) -> MachineLinkCoverage {
        MachineLinkCoverage {
            links: self
                .envelopes
                .iter()
                .map(|envelope| envelope.body.name.clone())
                .collect(),
            missing,
            self_pairs: self.self_pairs.len(),
            tessellation_deviation_mm: 0.,
        }
    }

    pub(super) fn sample(
        &mut self,
        machine: &WeldMachine,
        frame: &Frame,
        axes: [&[f64]; 2],
        fractions: [f64; 2],
        runner: &mut Runner<'_>,
    ) -> Result<Vec<FindingKind>, Cancelled> {
        let placed: Vec<_> = self.envelopes.iter().map(|envelope| {
            let pose = envelope.pose(frame);
            let travel = motion_bound(machine, envelope.link, envelope.radius, axes[0], axes[1]);
            (envelope, pose, travel)
        }).collect();
        let obstacles = &self.obstacles;
        let station = self.station;
        let external = placed.iter()
            .filter(|(envelope, _, _)| envelope.link != Link::Base)
            .flat_map(move |&(envelope, pose, travel)| {
                obstacles.iter().filter_map(move |obstacle| {
                    let progress = obstacle.motion.as_ref().and_then(|motion| {
                        motion.progress(station, fractions).map(|progress| (motion, progress))
                    });
                    (obstacle.active.contains(&station) || progress.is_some()).then_some((
                        &envelope.body, pose, &obstacle.body, obstacle.pose, obstacle.kind, travel, progress,
                    ))
                })
            });
        let internal = self.self_pairs.iter().map(|&(i, j)| {
            let (a, a_pose, a_travel) = placed[i];
            let (b, b_pose, b_travel) = placed[j];
            (&a.body, a_pose, &b.body, b_pose, MachineLinkObstacle::MachineLink, a_travel + b_travel, None)
        });
        let mut unresolved = Vec::new();
        for (a, a_pose, b, b_pose, kind, travel, deposit) in external.chain(internal) {
            runner.token().check()?;
            runner.work(1, "weld-machine-solid-pairs", 0, 0)?;
            self.pairs_tested += 1;
            let pair = [a.at(a_pose), b.at(b_pose)];
            let margin = Margin {
                clearance: machine.clearance_mm,
                numerical: Tolerance::default().distance_eps,
                tessellation: 0.,
            };
            let result = match deposit {
                Some((motion, progress)) => super::own_deposit::sample(
                    motion, progress, pair, travel, margin, &mut self.exact_remaining,
                ),
                None => sample_pair(pair, travel, margin, &mut self.exact_remaining),
            };
            if let Some(detail) = finding(result, &a.name, &b.name, kind) {
                if matches!(detail, FindingKind::ClearanceBreach { .. }) {
                    return Ok(vec![detail]);
                }
                unresolved.push(detail);
            }
        }
        Ok(unresolved)
    }
}

fn prepare(named: &FixedObstacle) -> Result<Body, String> {
    let solid = named
        .solid
        .as_ref()
        .ok_or("exact model solid unavailable")?;
    prepare_solid(&named.name, solid, named.in_base)
}

fn prepare_solid(name: &str, solid: &BrepSolid, pose: RigidTransform) -> Result<Body, String> {
    pose.validate().map_err(|error| error.to_string())?;
    super::deposited::validate_solid(solid)?;
    Body::new(name.into(), solid.clone())
}

fn finding(
    result: PairResult,
    link: &str,
    obstacle: &str,
    obstacle_kind: MachineLinkObstacle,
) -> Option<FindingKind> {
    let unverified = |reason| FindingKind::ClearanceUnverified {
        link: link.into(),
        obstacle: obstacle.into(),
        obstacle_kind,
        reason,
    };
    Some(match result {
        PairResult::Separate => return None,
        PairResult::Possible(reason) => unverified(reason),
        PairResult::ExactBudgetExceeded => unverified("exact solid query budget exhausted".into()),
        PairResult::IntervalBudgetExceeded => {
            unverified("clearance interval budget exhausted".into())
        }
        PairResult::Breach {
            gap,
            volume,
            witness,
        } => FindingKind::ClearanceBreach {
            link: link.into(),
            obstacle: obstacle.into(),
            obstacle_kind,
            gap_mm: gap,
            overlap_mm3: volume,
            point_in_base: witness,
        },
    })
}
