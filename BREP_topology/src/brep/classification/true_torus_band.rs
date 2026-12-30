//! Classify a full-winding band on a periodic covering chart.
use crate::curve::bezier_decompose_raw;
use crate::{FaceRecord, LoopRecord, Vec2};

use super::PolygonClass;

type Pole = [f64; 3];

/// Keep the raw chart and its homogeneous shifts on a comparable scale.
const MAX_STORED_PERIODS: f64 = 1024.0;
/// A single point query shares this budget across both rails and seam images.
const MAX_CROSSING_NODES: usize = 512;

pub(super) struct TrueTorusBand {
    p_is_u: bool,
    origin: Vec2,
    p_period: f64,
    q_period: f64,
    rims: [Rim; 2],
    complement: bool,
}

struct Rim {
    spans: Vec<Span>,
    q: [f64; 2],
    forward: bool,
    pad: f64,
}

struct Span {
    poles: Vec<Pole>,
    bounds: Bounds,
    closure_gap: f64,
}

struct Bounds {
    p: [f64; 2],
    q: [f64; 2],
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Crossing {
    Even,
    Odd,
    Boundary,
    Unresolved,
}

impl Crossing {
    fn sum(self, other: Self) -> Self {
        match (self, other) {
            (Self::Boundary, _) | (_, Self::Boundary) => Self::Boundary,
            (Self::Unresolved, _) | (_, Self::Unresolved) => Self::Unresolved,
            (Self::Odd, Self::Even) | (Self::Even, Self::Odd) => Self::Odd,
            _ => Self::Even,
        }
    }
}

impl Bounds {
    fn hull(poles: &[Pole]) -> Option<Self> {
        let mut bounds = Self {
            p: [f64::INFINITY, f64::NEG_INFINITY],
            q: [f64::INFINITY, f64::NEG_INFINITY],
        };
        for &[p, q, w] in poles {
            if !(w.is_finite() && w > 0.0) {
                return None;
            }
            for (coordinate, range) in [(p / w, &mut bounds.p), (q / w, &mut bounds.q)] {
                if !coordinate.is_finite() {
                    return None;
                }
                range[0] = range[0].min(coordinate);
                range[1] = range[1].max(coordinate);
            }
        }
        (!poles.is_empty()).then_some(bounds)
    }
}

impl TrueTorusBand {
    pub(super) fn prepare(
        face: &FaceRecord,
        retained: [usize; 2],
        origin: Vec2,
        periods: Vec2,
        p_is_u: bool,
    ) -> Option<Self> {
        let ([p0, q0], [p_period, q_period]) = if p_is_u {
            ([origin.x, origin.y], [periods.x, periods.y])
        } else {
            ([origin.y, origin.x], [periods.y, periods.x])
        };
        if !(p_period.is_finite() && q_period.is_finite() && p_period > 0.0 && q_period > 0.0) {
            return None;
        }
        let [first, second] = retained;
        let mut a = Rim::prepare(&face.loops[first], p_is_u, [p0, q0], [p_period, q_period])?;
        let mut b = Rim::prepare(&face.loops[second], p_is_u, [p0, q0], [p_period, q_period])?;
        if b.q[1] < a.q[0] {
            std::mem::swap(&mut a, &mut b);
        }
        // Disjoint cross-coordinate hulls certify which rail is lower, even
        // for two wavy rails and in the presence of local backward travel.
        let separation = a.pad + b.pad;
        if a.q[1] + separation >= b.q[0]
            || b.q[1] + separation >= a.q[0] + q_period
            || a.forward == b.forward
        {
            return None;
        }
        let between_is_ccw_uv = a.forward == p_is_u;
        Some(Self {
            p_is_u,
            origin: Vec2 { x: p0, y: q0 },
            p_period,
            q_period,
            rims: [a, b],
            complement: between_is_ccw_uv != face.same_sense,
        })
    }

    pub(super) fn classify(&self, point: Vec2, tolerance: f64) -> Option<PolygonClass> {
        let mut at = if self.p_is_u {
            point.sub(self.origin)
        } else {
            Vec2 {
                x: point.y,
                y: point.x,
            }
            .sub(self.origin)
        };
        at.x = at.x.rem_euclid(self.p_period);
        at.y = at.y.rem_euclid(self.q_period);
        let mut crossings = Crossing::Even;
        let mut budget = MAX_CROSSING_NODES;
        for rim in &self.rims {
            let crossing = rim.crossings(at, self.p_period, tolerance, &mut budget);
            if crossing == Crossing::Unresolved {
                return None;
            }
            crossings = crossings.sum(crossing);
            // At the other side of the cross seam only the boundary verdict
            // matters. The parity is counted once in the native cross domain.
            let margin = tolerance + rim.pad;
            if at.y <= margin || self.q_period - at.y <= margin {
                let other = Vec2 {
                    x: at.x,
                    y: at.y
                        + if at.y <= margin {
                            self.q_period
                        } else {
                            -self.q_period
                        },
                };
                match rim.crossings(other, self.p_period, tolerance, &mut budget) {
                    Crossing::Boundary => return Some(PolygonClass::Boundary),
                    Crossing::Unresolved => return None,
                    _ => {}
                }
            }
        }
        match crossings {
            Crossing::Boundary => Some(PolygonClass::Boundary),
            Crossing::Unresolved => None,
            Crossing::Even if self.complement => Some(PolygonClass::Inside),
            Crossing::Odd if !self.complement => Some(PolygonClass::Inside),
            _ => Some(PolygonClass::Outside),
        }
    }
}

impl Rim {
    fn prepare(
        loop_record: &LoopRecord,
        p_is_u: bool,
        origin: [f64; 2],
        period: [f64; 2],
    ) -> Option<Self> {
        let [p_period, q_period] = period;
        let mut spans = Vec::new();
        let mut q = [f64::INFINITY, f64::NEG_INFINITY];
        let mut first = None;
        let mut last: Option<Vec2> = None;
        let mut pad = 128.0 * f64::EPSILON * p_period.max(q_period);
        let closure_budget = 1e-7 * p_period.min(q_period);
        let stored_bound = |coordinate: f64, index: usize| {
            let reach = MAX_STORED_PERIODS * period[index];
            coordinate.abs() <= reach && (coordinate - origin[index]).abs() <= reach
        };
        if !stored_bound(origin[0], 0) || !stored_bound(origin[1], 1) {
            return None;
        }
        for coedge in &loop_record.coedges {
            let curve = &coedge.pcurve;
            let mut poles = Vec::with_capacity(curve.control_points.len());
            for control in &curve.control_points {
                let [p, q] = if p_is_u {
                    [control.x, control.y]
                } else {
                    [control.y, control.x]
                };
                if ![p, q, control.w].into_iter().all(f64::is_finite)
                    || control.w <= 0.0
                    || !stored_bound(p / control.w, 0)
                    || !stored_bound(q / control.w, 1)
                {
                    return None;
                }
                poles.push([
                    p - origin[0] * control.w,
                    q - origin[1] * control.w,
                    control.w,
                ]);
            }
            let start = euclidean(*poles.first()?);
            let target = last.map_or(start.x.rem_euclid(p_period), |p| p.x);
            let shift = ((target - start.x) / p_period).round() * p_period;
            for pole in &mut poles {
                pole[0] += shift * pole[2];
            }
            let hull = Bounds::hull(&poles)?;
            // One stored spline span must live in a bounded covering window.
            // A malformed trim must not cause an unbounded query-image walk.
            if hull.p[0] < -3.0 * p_period || hull.p[1] > 4.0 * p_period {
                return None;
            }
            // Include the original chart and the largest permitted lift
            // in the arithmetic allowance, even when they cancel.
            pad = pad.max(
                64.0 * f64::EPSILON
                    * (shift.abs()
                        + origin[0].abs()
                        + origin[1].abs()
                        + hull.p[0].abs().max(hull.p[1].abs())),
            );
            let coefficient_scale = hull.p[0]
                .abs()
                .max(hull.p[1].abs())
                .max(hull.q[0].abs())
                .max(hull.q[1].abs())
                .max(origin[0].abs())
                .max(origin[1].abs());
            pad = pad.max(
                128.0
                    * f64::EPSILON
                    * coefficient_scale
                    * (curve.knots.len() + curve.degree.pow(2)) as f64,
            );
            let start = euclidean(*poles.first()?);
            if let Some(previous) = last {
                append_join(&mut spans, previous, start, closure_budget)?;
            }
            let pieces = bezier_decompose_raw(&curve.knots, &poles, curve.degree, [0.; 3], blend)?;
            for poles in pieces {
                let bounds = Bounds::hull(&poles)?;
                q = [q[0].min(bounds.q[0]), q[1].max(bounds.q[1])];
                spans.push(Span {
                    poles,
                    bounds,
                    closure_gap: 0.0,
                });
            }
            first.get_or_insert(start);
            last = Some(euclidean(*poles.last()?));
        }
        let (first, last) = (first?, last?);
        let winding = ((last.x - first.x) / p_period).round();
        if winding.abs() != 1.0 || q[0] < -pad || q[1] > q_period + pad {
            return None;
        }
        append_join(
            &mut spans,
            last,
            Vec2 {
                x: first.x + winding * p_period,
                y: first.y,
            },
            closure_budget,
        )?;
        let forward = winding > 0.0;
        let mut upright = true;
        for span in &spans {
            if span.closure_gap > 0.0 {
                let start = euclidean(span.poles[0]).x;
                let end = euclidean(span.poles[1]).x;
                if (end - start) * winding < -pad {
                    return None;
                }
                continue;
            }
            // Ordered Euclidean p controls with positive rational weights
            // give a monotone Bernstein quotient. A strictly advancing span
            // rules out a vertical or self-crossing part of the rail. The
            // only undecidable meridians are the recorded numerical joins.
            let [a, b] = [span.poles.first()?, span.poles.last()?];
            if (euclidean(*b).x - euclidean(*a).x) * winding <= 0.0
                || span
                    .poles
                    .windows(2)
                    .any(|pair| !ordered_p(pair[0], pair[1], forward))
            {
                upright = false;
            }
        }
        if !upright && !advances_in_a_slanted_coordinate(&spans, winding, period, pad) {
            return None;
        }
        Some(Self {
            spans,
            q,
            forward,
            pad,
        })
    }

    fn crossings(&self, at: Vec2, period: f64, tolerance: f64, budget: &mut usize) -> Crossing {
        let tolerance = tolerance.max(0.0) + self.pad;
        if at.y < self.q[0] - tolerance {
            return Crossing::Even;
        }
        if at.y > self.q[1] + tolerance {
            return Crossing::Odd;
        }
        let mut result = Crossing::Even;
        for span in &self.spans {
            let first = ((span.bounds.p[0] - tolerance - at.x) / period).ceil() as i32;
            let last = ((span.bounds.p[1] + tolerance - at.x) / period).floor() as i32;
            for shift in first.max(-4)..=last.min(5) {
                let lifted = Vec2 {
                    x: at.x + shift as f64 * period,
                    y: at.y,
                };
                if span.closure_gap > 0.0
                    && (span.bounds.p[0] - tolerance..=span.bounds.p[1] + tolerance)
                        .contains(&lifted.x)
                {
                    // The tiny closing connector is not a known piece of
                    // the curve. Its meridian remains a declined query.
                    result = result.sum(Crossing::Unresolved);
                } else {
                    result = result.sum(span_crossings(
                        &span.poles,
                        &span.bounds,
                        lifted,
                        tolerance,
                        0,
                        budget,
                    ));
                }
                if matches!(result, Crossing::Boundary | Crossing::Unresolved) {
                    return result;
                }
            }
        }
        result
    }
}

fn euclidean([p, q, w]: Pole) -> Vec2 {
    Vec2 { x: p / w, y: q / w }
}

fn blend(upper: Pole, lower: Pole, t: f64) -> Pole {
    std::array::from_fn(|i| crate::curve::upper_first(upper[i], lower[i], t))
}

fn ordered_p(a: Pole, b: Pole, forward: bool) -> bool {
    let first = euclidean(a).x;
    let second = euclidean(b).x;
    if first == second {
        // Rounded equal quotients alone do not certify their exact order.
        if a[0] == b[0] && (a[2] == b[2] || a[0] == 0.0) {
            return true;
        }
        let left = a[0] * b[2];
        let right = b[0] * a[2];
        // Equal rounded products need equal residuals too. Restrict the
        // residual test to comfortably normal products.
        return left == right
            && (1e-200..=1e200).contains(&left.abs())
            && a[0].mul_add(b[2], -left) == b[0].mul_add(a[2], -right);
    }
    (second > first) == forward
}

/// Whether a rail that runs backward in p for a stretch still goes round once without meeting itself: whether
/// `s = p/P + k·q/Q` strictly advances over every control of every span for one slope `k`. The rail closes in q,
/// so `s` gains exactly one period on the turn; no two of its points, on this turn or another, then share an `s`.
/// `k` is the middle of the slopes every step allows, or the answer is no.
///
/// `pad` bounds each control's error. A join no longer than that is closed by moving the control after it onto the
/// one before: the rail so closed is no farther than `pad` from the one stored, which every query allows for, and it
/// is the one proven. So a step must advance by more than its two controls' errors, one such move and the rounding of
/// the period: four times `pad`. A longer join is a step like any other.
fn advances_in_a_slanted_coordinate(spans: &[Span], winding: f64, period: [f64; 2], pad: f64) -> bool {
    let error = 4.0 * pad / period[0].min(period[1]);
    let closed_up = |span: &Span| span.closure_gap > 0.0 && span.closure_gap <= pad;
    let steps = |span: &Span| {
        let step = |pair: &[Pole]| {
            let step = euclidean(pair[1]).sub(euclidean(pair[0]));
            [step.x * winding / period[0], step.y * winding / period[1]]
        };
        span.poles.windows(2).map(step).collect::<Vec<_>>()
    };
    let (mut low, mut high) = (f64::NEG_INFINITY, f64::INFINITY);
    for [along, across] in spans.iter().filter(|span| !closed_up(span)).flat_map(steps) {
        let along = along - error;
        if across.abs() <= error {
            if along <= 0.0 {
                return false;
            }
            continue;
        }
        let slope = along / (across.abs() + if along > 0.0 { error } else { -error });
        if across > 0.0 {
            low = low.max(-slope);
        } else {
            high = high.min(slope);
        }
    }
    let k = low + 0.5 * (high - low);
    if !(low < high && k.is_finite()) {
        return false;
    }
    let error = error * (1.0 + k.abs());
    spans.iter().all(|span| closed_up(span) || steps(span).into_iter().all(|[along, across]| along + k * across > error))
}

fn append_join(spans: &mut Vec<Span>, from: Vec2, to: Vec2, closure_budget: f64) -> Option<()> {
    let gap = from.sub(to).length();
    if !gap.is_finite() || gap > closure_budget {
        return None;
    }
    if gap > 0.0 {
        let poles = vec![[from.x, from.y, 1.], [to.x, to.y, 1.]];
        spans.push(Span {
            bounds: Bounds::hull(&poles)?,
            poles,
            closure_gap: gap,
        });
    }
    Some(())
}

fn segment_crossing(a: Vec2, b: Vec2, at: Vec2, tolerance: f64) -> Crossing {
    // A rational degree-one curve traces this segment, independently of
    // disparities in endpoint weights and therefore in parameter speed.
    if at.distance_to_segment(a, b, 1e-30) <= tolerance {
        return Crossing::Boundary;
    }
    if (a.x > at.x) == (b.x > at.x) {
        return Crossing::Even;
    }
    let y = a.y + (b.y - a.y) * ((at.x - a.x) / (b.x - a.x));
    if at.y > y {
        Crossing::Odd
    } else {
        Crossing::Even
    }
}

fn span_crossings(
    poles: &[Pole],
    bounds: &Bounds,
    at: Vec2,
    tolerance: f64,
    depth: u32,
    budget: &mut usize,
) -> Crossing {
    let Some(remaining) = budget.checked_sub(1) else {
        return Crossing::Unresolved;
    };
    *budget = remaining;
    if poles.len() == 2 {
        return segment_crossing(euclidean(poles[0]), euclidean(poles[1]), at, tolerance);
    }
    // A piece's ends lie on the rail. Without this the halving below ends where the rail enters the tolerance
    // circle, and a point on a curved rail is left open.
    if [poles[0], poles[poles.len() - 1]].into_iter().any(|end| euclidean(end).sub(at).length() <= tolerance) {
        return Crossing::Boundary;
    }
    let p_gap = (bounds.p[0] - at.x).max(at.x - bounds.p[1]).max(0.0);
    let q_gap = (bounds.q[0] - at.y).max(at.y - bounds.q[1]).max(0.0);
    if p_gap.hypot(q_gap) > tolerance {
        if p_gap > 0.0 || at.y < bounds.q[0] {
            return Crossing::Even;
        }
        if at.y > bounds.q[1] {
            // Above the entire span, crossings telescope to the endpoint
            // comparison, including repeated crossings and tangencies.
            let first = euclidean(poles[0]).x > at.x;
            let last = euclidean(poles[poles.len() - 1]).x > at.x;
            return if first != last {
                Crossing::Odd
            } else {
                Crossing::Even
            };
        }
    }
    let p_distance = (bounds.p[0] - at.x).abs().max((bounds.p[1] - at.x).abs());
    let q_distance = (bounds.q[0] - at.y).abs().max((bounds.q[1] - at.y).abs());
    if p_distance.hypot(q_distance) <= tolerance {
        return Crossing::Boundary;
    }
    if depth == 48 {
        return Crossing::Unresolved;
    }
    let mut row = poles.to_vec();
    let mut a = Vec::with_capacity(poles.len());
    let mut b = Vec::with_capacity(poles.len());
    for count in (1..=poles.len()).rev() {
        a.push(row[0]);
        b.push(row[count - 1]);
        for i in 0..count - 1 {
            row[i] = blend(row[i + 1], row[i], 0.5);
        }
    }
    b.reverse();
    let (Some(ah), Some(bh)) = (Bounds::hull(&a), Bounds::hull(&b)) else {
        return Crossing::Unresolved;
    };
    let left = span_crossings(&a, &ah, at, tolerance, depth + 1, budget);
    if matches!(left, Crossing::Boundary | Crossing::Unresolved) {
        return left;
    }
    left.sum(span_crossings(&b, &bh, at, tolerance, depth + 1, budget))
}

