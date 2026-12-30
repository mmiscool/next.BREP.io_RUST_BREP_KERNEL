//! Where, seen along an axis, no given curve stands.
//!
//! All by enclosure. A Bézier piece of positive weights lies in the hull of its
//! control points; where these are seen from the axis within less than half a
//! turn, so is the piece. And where they go round one way only, so does it: a
//! half plane from the axis meets a curve no oftener than its control polygon.
//! Such a piece reaches from the azimuth of its first point to that of its
//! last, exactly.
use crate::analytic_surface::RevolutionFrame;
use crate::{NurbsCurve, Vec3, Vec4};
use std::f64::consts::TAU;

/// What turns back is halved down to this, radians: how far from the truth the
/// end of a range may be, always on the wide side.
pub const FINE: f64 = 1e-9;
/// How far rounding may move an azimuth, radians: [`holds`] admits no place where it could more.
pub const ROUNDING: f64 = 1e-8;
/// What a point may be off where it is read, in units of the largest coordinate times the machine
/// epsilon. The axis is the one given, not one found from points, so its direction is off by the
/// last place alone and no distance along it counts more than once.
///
/// Once: the quotient, the origin taken off, the products with the frame's directions, the angle.
const PLACES_READ: f64 = 32.0;
/// For each blend of two controls with a share that is itself rounded. A control of degree `p` goes
/// through `p` for either end of the trim, `p` where an end is evaluated, and `p(p-1)/2` while the
/// spans are cut out one after the other, each from controls the one before has blended.
const PLACES_BLENDED: f64 = 10.0;
/// For each degree and halving: a sum halved, and its weight.
const PLACES_HALVED: f64 = 2.0;
/// Under half a turn, for the rounding of the angles.
const WIDEST: f64 = 3.0;
/// How wide a piece may be for its distance from the axis to be told.
const NEAR: f64 = 0.5;
/// Half a turn is down to less than [`FINE`] after 32.
const HALVINGS: usize = 40;
const BUDGET: usize = 1 << 16;

/// A closed chain of curves, each running on from the one before.
pub struct Chain {
    pieces: Vec<Piece>,
}

#[derive(Clone)]
struct Piece {
    controls: Vec<Vec4>,
    /// The step between two ends that count as one point.
    one_point: bool,
}

enum Told {
    Done,
    Halve,
}

impl Chain {
    /// Each curve must begin where the one before ended, the first where the last did. Ends up to
    /// `most` apart, or `same`, at which they count as one point, are joined by the straight line
    /// between them, which is part of the chain. `None` where they are farther apart.
    pub fn new(curves: &[NurbsCurve], same: f64, most: f64) -> Option<Self> {
        let zero = Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };
        let blend = |p: Vec4, q: Vec4, alpha: f64| p.scale(alpha).add(q.scale(1.0 - alpha));
        let mut ends = Vec::with_capacity(curves.len());
        for curve in curves {
            let [start, end] = curve.domain().ok()?;
            ends.push([curve.evaluate(start).ok()?, curve.evaluate(end).ok()?]);
        }
        let mut pieces = Vec::new();
        for (index, curve) in curves.iter().enumerate() {
            let own = crate::curve::bezier_decompose_raw(&curve.knots, &curve.control_points, curve.degree, zero, blend)?;
            pieces.extend(own.into_iter().map(|controls| Piece { controls, one_point: false }));
            let (from, to) = (ends[index][1], ends[(index + 1) % ends.len()][0]);
            let gap = to.sub(from).length();
            if !(gap <= most.max(same)) {
                return None;
            }
            if gap > 0.0 {
                pieces.push(Piece { controls: vec![Vec4::from_point(from, 1.0), Vec4::from_point(to, 1.0)], one_point: gap <= same });
            }
        }
        (!pieces.is_empty()).then_some(Self { pieces })
    }

    /// Hands `told` the azimuths of each piece's control points and the least of their distances
    /// from the axis, and whether it is but a step in one point, halving a piece until they can be
    /// told and `told` is content. `None` where that has no end.
    fn walk(&self, frame: &RevolutionFrame, mut told: impl FnMut(&[f64], f64, bool) -> Told) -> Option<()> {
        let mut budget = BUDGET;
        for piece in &self.pieces {
            let mut stack = vec![(piece.controls.clone(), 0)];
            while let Some((controls, depth)) = stack.pop() {
                if let Some((seen, nearest)) = azimuths(frame, &controls)? {
                    if matches!(told(&seen, nearest, piece.one_point), Told::Done) {
                        continue;
                    }
                }
                if depth == HALVINGS || budget == 0 {
                    return None;
                }
                budget -= 1;
                let (first, second) = halve(&controls);
                stack.push((second, depth + 1));
                stack.push((first, depth + 1));
            }
        }
        Some(())
    }

    /// How often the chain goes round the axis. `None` where it meets the axis.
    pub fn turns(&self, frame: &RevolutionFrame) -> Option<i32> {
        let mut angle = 0.0;
        self.walk(frame, |seen, _, _| {
            angle += seen[seen.len() - 1] - seen[0];
            Told::Done
        })?;
        // It closes in space, so but for rounding this is whole.
        let turns = (angle / TAU).round();
        ((angle / TAU - turns).abs() < 1e-6).then_some(turns as i32)
    }

    /// Ranges of azimuth that hold the whole chain, and a distance from the axis it does not come within.
    pub fn covered(&self, frame: &RevolutionFrame) -> Option<(Vec<[f64; 2]>, f64)> {
        let (mut ranges, mut within) = (Vec::new(), f64::INFINITY);
        self.walk(frame, |seen, nearest, _| {
            let [low, high] = range(seen);
            if high - low > NEAR || (high - low > FINE && !runs(seen, 1.0) && !runs(seen, -1.0)) {
                return Told::Halve;
            }
            // A chord between two control points comes nearer than they, by this at most.
            within = within.min(nearest * (0.5 * NEAR).cos());
            ranges.push([low, high]);
            Told::Done
        })?;
        Some((ranges, within))
    }

    /// Ranges outside of which a chain that goes round once, the way of `sense`, is met exactly
    /// once at each azimuth: they hold every piece not shown to run that way. But for a step in one
    /// point that goes back by less than [`FINE`]: files write their corners so. It is left to the
    /// proof in space, which allows a corner more. With a distance from the axis, as [`Self::covered`].
    pub fn turned_back(&self, frame: &RevolutionFrame, sense: f64) -> Option<(Vec<[f64; 2]>, f64)> {
        let (mut ranges, mut within) = (Vec::new(), f64::INFINITY);
        self.walk(frame, |seen, nearest, one_point| {
            let [low, high] = range(seen);
            if high - low > NEAR {
                return Told::Halve;
            }
            within = within.min(nearest * (0.5 * NEAR).cos());
            if high - low <= FINE {
                if one_point {
                    return Told::Done;
                }
            } else {
                if runs(seen, sense) {
                    return Told::Done;
                }
                if !runs(seen, -sense) {
                    return Told::Halve;
                }
            }
            ranges.push([low, high]);
            Told::Done
        })?;
        Some((ranges, within))
    }

    /// The highest degree of its pieces.
    pub fn degree(&self) -> usize {
        self.pieces.iter().map(|piece| piece.controls.len() - 1).max().unwrap_or(0)
    }

    /// Is every point of the chain within `within` of the circle of `radius` round the axis at
    /// `height`? By the Bernstein coefficients of height and squared radius, which bound them.
    pub fn is_ring(&self, frame: &RevolutionFrame, radius: f64, height: f64, within: f64) -> bool {
        // Each of the two may take its half; together they are then within the whole.
        let half = 0.5 * within;
        self.pieces.iter().map(|piece| &piece.controls).all(|piece| {
            if piece.iter().any(|control| !(control.w > 0.0)) {
                return false;
            }
            let least = piece.iter().map(|control| control.w).fold(f64::INFINITY, f64::min);
            // Homogeneous, in the frame.
            let seen: Vec<[f64; 4]> = piece
                .iter()
                .map(|control| {
                    let d = Vec3::new(control.x, control.y, control.z).sub(frame.origin.scale(control.w));
                    [d.dot(frame.x_axis), d.dot(frame.y_axis), d.dot(frame.axis), control.w]
                })
                .collect();
            if !seen.iter().all(|[_, _, z, w]| (z / w - height).abs() <= half) {
                return false;
            }
            let degree = seen.len() - 1;
            let product = |[a, b, _, u]: [f64; 4], [c, d, _, v]: [f64; 4]| a * c + b * d - radius * radius * u * v;
            // |ρ² - R²| <= half * R gives |ρ - R| <= half.
            let most = half * radius * least * least;
            (0..=2 * degree).all(|k| {
                let sum: f64 = (k.saturating_sub(degree)..=k.min(degree))
                    .map(|i| choose(degree, i) * choose(degree, k - i) * product(seen[i], seen[k - i]))
                    .sum();
                (sum / choose(2 * degree, k)).abs() <= most
            })
        })
    }
}

/// Can azimuths be read to [`ROUNDING`] of curves up to `degree` that come as near the axis as
/// `nearest`, the control points they are cut from and the axis' origin with no coordinate larger
/// than `largest`?
pub fn holds(largest: f64, nearest: f64, degree: usize) -> bool {
    let p = degree as f64;
    let blends = 3.0 * p + 0.5 * p * (p - 1.0).max(0.0);
    let places = PLACES_READ + PLACES_BLENDED * blends + PLACES_HALVED * p * HALVINGS as f64;
    places * f64::EPSILON * largest <= ROUNDING * nearest
}

fn choose(n: usize, k: usize) -> f64 {
    (0..k).fold(1.0, |c, i| c * (n - i) as f64 / (i + 1) as f64)
}

/// Do the azimuths go the way of `sense`, never back?
fn runs(seen: &[f64], sense: f64) -> bool {
    seen.windows(2).all(|pair| sense * (pair[1] - pair[0]) >= 0.0)
}

/// `None`: a weight that is not positive. `Some(None)`: too wide to tell, or the axis within.
#[allow(clippy::option_option)]
fn azimuths(frame: &RevolutionFrame, piece: &[Vec4]) -> Option<Option<(Vec<f64>, f64)>> {
    let mut seen: Vec<f64> = Vec::with_capacity(piece.len());
    let mut from = [0.0; 2];
    let mut nearest = f64::INFINITY;
    for control in piece {
        if !(control.w > 0.0) {
            return None;
        }
        let d = control.point().ok()?.sub(frame.origin);
        let [x, y] = [d.dot(frame.x_axis), d.dot(frame.y_axis)];
        if !(x.hypot(y) > 1e-12 * (1.0 + d.length())) {
            return Some(None);
        }
        nearest = nearest.min(x.hypot(y));
        if seen.is_empty() {
            from = [x, y];
            seen.push(y.atan2(x));
        } else {
            seen.push(seen[0] + (from[0] * y - from[1] * x).atan2(from[0] * x + from[1] * y));
        }
    }
    let [low, high] = range(&seen);
    Some((high - low < WIDEST).then_some((seen, nearest)))
}

fn range(seen: &[f64]) -> [f64; 2] {
    seen.iter().fold([f64::INFINITY, f64::NEG_INFINITY], |[low, high], &a| [low.min(a), high.max(a)])
}

fn halve(piece: &[Vec4]) -> (Vec<Vec4>, Vec<Vec4>) {
    let mut rest = piece.to_vec();
    let (mut first, mut second) = (Vec::with_capacity(piece.len()), Vec::with_capacity(piece.len()));
    while let (Some(&start), Some(&end)) = (rest.first(), rest.last()) {
        first.push(start);
        second.push(end);
        rest = rest.windows(2).map(|pair| pair[0].add(pair[1]).scale(0.5)).collect();
    }
    second.reverse();
    (first, second)
}

/// Does `azimuth` stand farther than `margin` from every range?
pub fn is_free(taken: &[[f64; 2]], azimuth: f64, margin: f64) -> bool {
    taken.iter().all(|&[low, high]| {
        // From the low end once round to the azimuth.
        let on = (azimuth - low).rem_euclid(TAU);
        on > high - low + margin && TAU - on > margin
    })
}

/// The middle of the widest range left free with `margin` to either side. Equal but for rounding,
/// the first counted from `zero` round the axis of `frame`: a direction, so that the choice does
/// not hang on where the frame's own azimuths begin. `None` where nothing is free, or nothing is
/// taken.
///
/// Equal is one fixed bound, more than rounding makes of two equal gaps where [`holds`]. The same
/// ranges always give the same middle. Two gaps whose widths differ by just about the bound may count
/// as equal here and as unequal in a copy of the part elsewhere, which then has its seam in the
/// other of the two; both are free.
pub fn widest_free_middle(taken: &[[f64; 2]], margin: f64, frame: &RevolutionFrame, zero: Vec3) -> Option<f64> {
    // Two gaps have four ends.
    let rounding = 4.0 * (FINE + ROUNDING);
    let zero = zero.dot(frame.y_axis).atan2(zero.dot(frame.x_axis));
    let mut taken: Vec<[f64; 2]> = taken
        .iter()
        .map(|&[low, high]| {
            let from = (low - margin).rem_euclid(TAU);
            [from, from + (high - low) + 2.0 * margin]
        })
        .collect();
    taken.sort_by(|p, q| p[0].total_cmp(&q[0]));
    let start = taken.first()?[0];
    // What runs past the start from behind covers the beginning too.
    let mut reach = taken.iter().fold(start, |reach, range| reach.max(range[1] - TAU));
    let mut free: Vec<[f64; 2]> = Vec::new();
    for [low, high] in taken.into_iter().chain([[start + TAU; 2]]) {
        if low - reach > rounding {
            free.push([reach, low]);
        }
        reach = reach.max(high);
    }
    let widest = free.iter().map(|[low, high]| high - low).fold(0.0, f64::max);
    let from_zero = |middle: f64| {
        let on = (middle - zero).rem_euclid(TAU);
        if TAU - on < rounding { 0.0 } else { on }
    };
    free.iter()
        .filter(|[low, high]| high - low >= widest - rounding)
        .map(|[low, high]| 0.5 * (low + high))
        .min_by(|p, q| from_zero(*p).total_cmp(&from_zero(*q)))
        .map(|middle| middle.rem_euclid(TAU))
}

