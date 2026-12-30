//! Clearance against the portion of a separately modelled bead already laid.
use super::solid_pairs::{sample_pair, Margin, PairResult, SolidAt};
use crate::kernel_adapter::solid_clearance;
use crate::model::{Bounds3, Point3, RigidTransform};
use crate::post::weld::{Event, Review};
use brep_kernel::{solid_piece_by_plane, BrepSolid, Vec3};
use std::f64::consts::{PI, TAU};

#[derive(Clone)]
pub struct DepositMotion {
    path: Path,
    first: usize,
    stations: Vec<f64>,
}

#[derive(Clone, Copy)]
enum Path {
    Line {
        start: Point3,
        end: Point3,
        direction: Point3,
    },
    Arc {
        centre: Point3,
        radial: Point3,
        tangent: Point3,
        sweep: f64,
    },
}

impl DepositMotion {
    pub fn from_review(
        review: &Review,
        event_offset: usize,
        model_from_setup: RigidTransform,
    ) -> Option<Self> {
        let on = review
            .events
            .iter()
            .position(|event| matches!(event, Event::On))?;
        let Event::Approach(start) = review.events.get(on.checked_sub(1)?)? else {
            return None;
        };
        let start = start.root;
        let roots: Vec<_> = review.events[on + 1..]
            .iter()
            .map_while(|event| match event {
                Event::Deposit(pose) => Some(pose.root),
                _ => None,
            })
            .collect();
        let end = *roots.last()?;
        let tolerance = crate::Tolerance::default().distance_eps;
        let (path, mut stations) = if let Some((centre, axis, sweep)) = review.arc {
            if !sweep.is_finite() || sweep == 0. || sweep.abs() > TAU + 1e-10 {
                return None;
            }
            let axis = axis.normalized()?;
            let displacement = start.sub(centre);
            let centre = centre.add(axis.scale(displacement.dot(axis)));
            let radius = start.distance(centre);
            let radial = start.sub(centre).normalized()?;
            let sense = sweep.signum();
            let tangent = axis.cross(radial).scale(sense);
            let sweep = sweep.abs();
            let mut angle = 0.;
            let mut previous = radial;
            let mut stations = vec![0.];
            for root in roots {
                let v = root.sub(centre);
                if v.dot(axis).abs() > tolerance || (v.length() - radius).abs() > tolerance {
                    return None;
                }
                let next = v.normalized()?;
                let increment = (previous.cross(next).dot(axis) * sense).atan2(previous.dot(next));
                if !increment.is_finite() || increment <= 0. || increment >= PI {
                    return None;
                }
                angle += increment;
                stations.push(angle / sweep);
                previous = next;
            }
            if (angle - sweep).abs() * radius > tolerance {
                return None;
            }
            (
                Path::Arc {
                    centre,
                    radial,
                    tangent,
                    sweep,
                },
                stations,
            )
        } else {
            let direction = end.sub(start).normalized()?;
            let length = end.distance(start);
            let mut stations = vec![0.];
            for root in roots {
                let along = root.sub(start).dot(direction);
                if !(0. ..=length + tolerance).contains(&along)
                    || root.distance(start.add(direction.scale(along))) > tolerance
                    || along / length < *stations.last()?
                {
                    return None;
                }
                stations.push(along / length);
            }
            (
                Path::Line {
                    start,
                    end,
                    direction,
                },
                stations,
            )
        };
        *stations.last_mut()? = 1.;
        if stations.windows(2).any(|pair| pair[0] >= pair[1]) {
            return None;
        }
        let motion = Self {
            path,
            first: event_offset + on + 1,
            stations,
        };
        Some(motion.transformed(model_from_setup))
    }

    pub(super) fn transformed(&self, pose: RigidTransform) -> Self {
        Self {
            path: match self.path {
                Path::Line {
                    start,
                    end,
                    direction,
                } => Path::Line {
                    start: pose.apply_point(start),
                    end: pose.apply_point(end),
                    direction: pose.apply_vector(direction),
                },
                Path::Arc {
                    centre,
                    radial,
                    tangent,
                    sweep,
                } => Path::Arc {
                    centre: pose.apply_point(centre),
                    radial: pose.apply_vector(radial),
                    tangent: pose.apply_vector(tangent),
                    sweep,
                },
            },
            first: self.first,
            stations: self.stations.clone(),
        }
    }

    pub(super) fn progress(&self, station: usize, fractions: [f64; 2]) -> Option<[f64; 2]> {
        let index = station.checked_sub(self.first)?;
        let start = *self.stations.get(index)?;
        let end = *self.stations.get(index + 1)?;
        Some(fractions.map(|fraction| start + (end - start) * fraction))
    }
}

#[derive(Clone, Copy)]
struct Plane {
    origin: Point3,
    inward: Point3,
}

impl Path {
    /// The deposition front is a cross section normal to the solved run.
    /// An arc uses two half spaces, or their union beyond a half turn.
    fn prefix(self, fraction: f64, allowance: f64) -> Vec<Vec<Plane>> {
        if fraction <= 0. {
            return Vec::new();
        }
        if fraction >= 1. {
            return vec![Vec::new()];
        }
        let half_space = |origin: Point3, inward: Point3| Plane {
            origin: origin.sub(inward.scale(allowance)),
            inward,
        };
        match self {
            Self::Line {
                start,
                end,
                direction,
            } => {
                vec![vec![half_space(
                    start.lerp(end, fraction),
                    direction.scale(-1.),
                )]]
            }
            Self::Arc {
                centre,
                radial,
                tangent,
                sweep,
            } => {
                let angle = sweep * fraction;
                let (sin, cos) = angle.sin_cos();
                let end = radial.scale(sin).sub(tangent.scale(cos));
                let start = half_space(centre, tangent);
                let end = half_space(centre, end);
                if angle <= PI {
                    vec![vec![start, end]]
                } else {
                    vec![vec![start], vec![end]]
                }
            }
        }
    }
}

fn side(bounds: Bounds3, plane: Plane) -> (f64, f64) {
    let mut low = Point3::ZERO;
    let mut high = Point3::ZERO;
    for (axis, normal) in [plane.inward.x, plane.inward.y, plane.inward.z]
        .into_iter()
        .enumerate()
    {
        let a = bounds.min.axis(axis);
        let b = bounds.max.axis(axis);
        let (a, b) = if normal >= 0. { (a, b) } else { (b, a) };
        let basis = [Point3::X, Point3::Y, Point3::Z][axis];
        low = low.add(basis.scale(a));
        high = high.add(basis.scale(b));
    }
    (
        low.sub(plane.origin).dot(plane.inward),
        high.sub(plane.origin).dot(plane.inward),
    )
}

fn vec3(point: Point3) -> Vec3 {
    Vec3::new(point.x, point.y, point.z)
}

fn prefix_pair(
    a: SolidAt<'_>,
    b: SolidAt<'_>,
    planes: &[Plane],
    growth: f64,
    margin: Margin,
    remaining: &mut usize,
    prove: bool,
) -> PairResult {
    let search = margin.clearance + margin.numerical + margin.tessellation + growth;
    if !search.is_finite() {
        return PairResult::Possible("motion exceeds the numeric range".into());
    }
    let mut tool = a.placed_bounds();
    if let Some(pose) = b.pose {
        tool = pose.inverse().apply_bounds(&tool);
    }
    if planes.iter().any(|&plane| side(tool, plane).1 < -search) {
        return PairResult::Separate;
    }
    let mut clipped = None::<BrepSolid>;
    let mut bounds = b.bounds;
    for &plane in planes {
        let (low, high) = side(bounds, plane);
        if high < 0. {
            return PairResult::Separate;
        }
        if low >= 0. {
            continue;
        }
        if *remaining == 0 {
            return PairResult::ExactBudgetExceeded;
        }
        *remaining -= 1;
        let solid = clipped.as_ref().unwrap_or(b.solid);
        match solid_piece_by_plane(solid, vec3(plane.origin), vec3(plane.inward), true, 2.) {
            Ok(Some(piece)) => {
                if let Err(reason) = super::deposited::validate_solid(&piece) {
                    return PairResult::Possible(format!(
                        "Could not bound the deposited bead: {reason}"
                    ));
                }
                match solid_clearance::control_envelope(&piece, Point3::ZERO, Point3::Z) {
                    Ok((envelope, _)) => bounds = envelope,
                    Err(reason) => return PairResult::Possible(reason),
                }
                clipped = Some(piece);
            }
            Ok(None) if prove => {
                return PairResult::Possible("The clipped bead has no verified envelope".into())
            }
            Ok(None) => return PairResult::Separate,
            Err(reason) => {
                return PairResult::Possible(format!(
                    "Could not bound the deposited bead: {reason}"
                ))
            }
        }
    }
    let b = SolidAt {
        solid: clipped.as_ref().unwrap_or(b.solid),
        bounds,
        pose: b.pose,
    };
    if prove
        && a.placed_bounds()
            .expanded(search)
            .intersects(&b.placed_bounds())
    {
        if *remaining == 0 {
            return PairResult::ExactBudgetExceeded;
        }
        *remaining -= 1;
        if solid_clearance::separated(
            (a.solid, a.pose),
            (b.solid, b.pose),
            search,
            margin.numerical,
        ) == Some(true)
        {
            return PairResult::Separate;
        }
        return PairResult::Possible(
            "The interval could not be separated from the deposited bead".into(),
        );
    }
    sample_pair([a, b], growth, margin, remaining)
}

pub(super) fn sample(
    motion: &DepositMotion,
    progress: [f64; 2],
    [a, b]: [SolidAt<'_>; 2],
    growth: f64,
    margin: Margin,
    remaining: &mut usize,
) -> PairResult {
    if progress[1] <= 0. {
        return PairResult::Separate;
    }
    let search = margin.clearance + margin.numerical + margin.tessellation + growth;
    if growth.is_finite()
        && a.placed_bounds().is_finite()
        && b.placed_bounds().is_finite()
        && !a
            .placed_bounds()
            .expanded(search)
            .intersects(&b.placed_bounds())
    {
        return PairResult::Separate;
    }
    // An upper prefix can prove that the whole interval clears. Only the
    // material present at the sampled pose, inset at the cut planes, can
    // confirm a breach. A hit on future material alone proves neither.
    let mut possible = None;
    let upper = motion.path.prefix(progress[1], margin.numerical);
    for planes in &upper {
        match prefix_pair(a, b, planes, growth, margin, remaining, true) {
            PairResult::Separate => {}
            PairResult::ExactBudgetExceeded => return PairResult::ExactBudgetExceeded,
            result => {
                possible = Some(result);
            }
        }
    }
    let Some(possible) = possible else {
        return PairResult::Separate;
    };
    let midway = (progress[0] + progress[1]) * 0.5;
    for planes in motion.path.prefix(midway, -margin.numerical) {
        match prefix_pair(a, b, &planes, 0., margin, remaining, false) {
            result @ (PairResult::Breach { .. } | PairResult::ExactBudgetExceeded) => {
                return result
            }
            _ => {}
        }
    }
    match possible {
        PairResult::Possible(reason) => PairResult::Possible(reason),
        _ => PairResult::Possible("The moving torch and deposited bead could not be separated over the interval. Increase clearance along the torch path and recheck.".into()),
    }
}

