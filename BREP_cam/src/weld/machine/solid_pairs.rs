//! Shared solid measurements and conservative interval separation.
use crate::kernel_adapter::solid_clearance;
use crate::model::{Bounds3, Point3, RigidTransform};
use brep_kernel::BrepSolid;

pub(super) const MAX_EXACT_CHECKS_PER_PHASE: usize = 256;

#[derive(Clone, Copy)]
pub(super) struct SolidAt<'a> {
    pub solid: &'a BrepSolid,
    pub bounds: Bounds3,
    pub pose: Option<RigidTransform>,
}

impl SolidAt<'_> {
    pub(super) fn placed_bounds(&self) -> Bounds3 {
        self.pose
            .map_or(self.bounds, |pose| pose.apply_bounds(&self.bounds))
    }
}

#[derive(Clone, Copy)]
pub(super) struct Margin {
    pub clearance: f64,
    pub numerical: f64,
    pub tessellation: f64,
}

pub(super) enum PairResult {
    Separate,
    Possible(String),
    ExactBudgetExceeded,
    IntervalBudgetExceeded,
    Breach {
        gap: f64,
        volume: f64,
        witness: Option<Point3>,
    },
}

pub(super) fn sample_pair(
    [a, b]: [SolidAt<'_>; 2],
    growth: f64,
    margin: Margin,
    remaining_exact: &mut usize,
) -> PairResult {
    if !growth.is_finite() {
        return PairResult::Possible("motion exceeds the numeric range".into());
    }
    let ab = a.placed_bounds();
    let bb = b.placed_bounds();
    if !ab.is_finite() || !bb.is_finite() {
        return PairResult::Possible("placed solid bounds exceed the numeric range".into());
    }
    let clearance_bound = margin.clearance + margin.numerical + margin.tessellation;
    if !ab.expanded(clearance_bound + growth).intersects(&bb) {
        return PairResult::Separate;
    }
    if !ab.expanded(clearance_bound).intersects(&bb) {
        return PairResult::Possible(
            "motion interval still intersects the clearance envelope".into(),
        );
    }
    if *remaining_exact == 0 {
        return PairResult::ExactBudgetExceeded;
    }
    *remaining_exact -= 1;
    match solid_clearance::measure(
        (a.solid, a.pose),
        (b.solid, b.pose),
        margin.clearance,
        margin.numerical,
    ) {
        Ok(measured)
            if measured.volume > 0. || measured.gap <= margin.clearance + margin.numerical =>
        {
            PairResult::Breach {
                gap: measured.gap,
                volume: measured.volume,
                witness: measured.point_on_second,
            }
        }
        // A sampled gap does not prove separation over the entire interval.
        Ok(measured) => PairResult::Possible(format!(
            "exact midpoint gap {:.6} mm, separation of the full interval is unresolved",
            measured.gap
        )),
        Err(reason) => PairResult::Possible(reason),
    }
}

fn link_rank(link: crate::model::Link, joint_count: usize) -> Option<usize> {
    use crate::model::Link;
    match link {
        Link::Base => Some(0),
        Link::Joint { index } => Some(index + 1),
        Link::Tool => Some(joint_count + 1),
        Link::Part => None,
    }
}

pub(super) fn arm_self_pair(a: crate::model::Link, b: crate::model::Link, joints: usize) -> bool {
    link_rank(a, joints)
        .zip(link_rank(b, joints))
        .is_some_and(|(a, b)| a.abs_diff(b) > 1)
}
