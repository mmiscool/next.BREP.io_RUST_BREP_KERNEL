//! A sampled closest-locus estimate with an outward-rounded lower witness.

use super::{
    half,
    line_surface::{bezier, span_domains},
    I,
};
use crate::{project_point_to_curve, NurbsCurve, Vec3};

type Pole = [I; 4];
const MAX_SPANS: usize = 128;
const MAX_SPLITS: usize = 2048;
const MAX_DEPTH: usize = 32;

fn positive_spans(curve: &NurbsCurve) -> Option<Vec<Vec<Pole>>> {
    if !(1..=8).contains(&curve.degree) || curve.control_points.len() > MAX_SPANS + curve.degree {
        return None;
    }
    let controls: Vec<_> = curve
        .control_points
        .iter()
        .map(|pole| {
            let values = [pole.x, pole.y, pole.z, pole.w];
            (pole.w > 0.0 && values.iter().all(|c| c.is_finite() && c.abs() < 1e100))
                .then_some(values.map(I::point))
        })
        .collect::<Option<_>>()?;
    // The evaluator ignores surplus repeated end knots, but the raw
    // extractor can emit their zero-width pieces. A pole from such a piece
    // has no corresponding point on the real curve.
    let domains = span_domains(&curve.knots, curve.degree)?;
    let spans = bezier(&curve.knots, &controls, curve.degree)?;
    (spans.len() == domains.len()).then_some(spans)
}

fn split(poles: &[Pole]) -> (Vec<Pole>, Vec<Pole>) {
    let mut work = poles.to_vec();
    let mut left = Vec::with_capacity(poles.len());
    let mut right = Vec::with_capacity(poles.len());
    left.push(work[0]);
    right.push(*work.last().expect("nonempty span"));
    for width in (1..work.len()).rev() {
        for i in 0..width {
            work[i] = std::array::from_fn(|axis| half(work[i][axis]) + half(work[i + 1][axis]));
        }
        left.push(work[0]);
        right.push(work[width - 1]);
    }
    right.reverse();
    (left, right)
}

fn point(pole: Pole) -> Option<[I; 3]> {
    Some([
        pole[0].divide(pole[3])?,
        pole[1].divide(pole[3])?,
        pole[2].divide(pole[3])?,
    ])
}

fn squared_gap(a: [I; 3], b: [I; 3]) -> Option<I> {
    let mut near = I::point(0.0);
    let mut far = I::point(0.0);
    for (a, b) in a.into_iter().zip(b) {
        let difference = a - b;
        if !difference.finite() {
            return None;
        }
        let minimum = if difference.contains_zero() {
            0.0
        } else {
            difference.lo.abs().min(difference.hi.abs())
        };
        let maximum = difference.lo.abs().max(difference.hi.abs());
        near = near + I::point(minimum) * I::point(minimum);
        far = far + I::point(maximum) * I::point(maximum);
    }
    Some(I::range(near.lo, far.hi))
}

fn hull(poles: &[Pole]) -> Option<[I; 3]> {
    let mut bounds = [I::range(f64::INFINITY, f64::NEG_INFINITY); 3];
    for &pole in poles {
        for (bound, component) in bounds.iter_mut().zip(point(pole)?) {
            bound.lo = bound.lo.min(component.lo);
            bound.hi = bound.hi.max(component.hi);
        }
    }
    Some(bounds)
}

fn clears(source: [I; 3], target: &[Vec<Pole>], radius: f64, splits: &mut usize) -> Option<bool> {
    let radius = I::point(radius) * I::point(radius);
    let mut pending = Vec::new();
    for span in target {
        if squared_gap(source, hull(span)?)?.lo > radius.hi {
            continue;
        }
        pending.push((span.clone(), 0));
        while let Some((poles, depth)) = pending.pop() {
            let gaps = squared_gap(source, hull(&poles)?)?;
            if gaps.lo > radius.hi {
                continue;
            }
            if gaps.hi <= radius.lo || depth == MAX_DEPTH || *splits == 0 {
                return Some(false);
            }
            *splits -= 1;
            let (left, right) = split(&poles);
            pending.push((left, depth + 1));
            pending.push((right, depth + 1));
        }
    }
    Some(true)
}

fn straight_segment(curve: &NurbsCurve) -> Option<(Vec3, Vec3)> {
    let [a, b] = curve.control_points.as_slice() else {
        return None;
    };
    if curve.degree != 1 || ![a.w, b.w].into_iter().all(|w| w.is_finite() && w > 0.0) {
        return None;
    }
    Some((a.point().ok()?, b.point().ok()?))
}

fn segment_distance(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let direction = b.sub(a);
    let offset = p.sub(a);
    let length = direction.length();
    if length == 0.0 {
        return offset.length();
    }
    let unit = direction.scale(1.0 / length);
    let along = offset.dot(unit).clamp(0.0, length);
    offset.sub(unit.scale(along)).length()
}

fn segment_roundoff(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    128.0 * f64::EPSILON * (1.0 + p.length() + a.length() + b.length())
}

/// Estimate the maximum directed separation at sampled points. A raised
/// result has a true sample farther than `minimum` from the entire target
/// locus, and a lower witness within ten percent of the returned estimate.
/// This does not bound unsampled parts of the source curve.
pub fn sampled_curve_displacement(from: &NurbsCurve, to: &NurbsCurve, minimum: f64) -> Option<f64> {
    let target_segment = straight_segment(to);
    if let (Some((start, end)), Some((a, b))) = (straight_segment(from), target_segment) {
        // Distance to a convex segment attains its maximum over a source
        // segment at an endpoint, regardless of either parameterization.
        let distance = segment_distance(start, a, b).max(segment_distance(end, a, b));
        let pad = segment_roundoff(start, a, b).max(segment_roundoff(end, a, b));
        return Some(if distance.is_finite() && distance - pad > minimum {
            distance
        } else {
            0.0
        });
    }
    let source = positive_spans(from)?;
    let mut target = None;
    let mut largest = 0.0_f64;
    let mut splits = MAX_SPLITS;
    for span in &source {
        let (left, _) = split(span);
        // Start and midpoint of each span, plus its far end (also covers the
        // last endpoint and the two one-sided ends of an interior knot).
        for pole in [span[0], *left.last()?, *span.last()?] {
            let p = point(pole)?;
            let [x, y, z] = p.map(I::mid);
            let estimate_point = Vec3::new(x, y, z);
            let estimate = if let Some((a, b)) = target_segment {
                segment_distance(estimate_point, a, b)
            } else {
                project_point_to_curve(to, estimate_point).ok()?.distance
            };
            if !estimate.is_finite() || estimate <= largest.max(minimum) {
                continue;
            }
            let lower = minimum.max(0.9 * estimate);
            let confirmed = if let Some((a, b)) = target_segment {
                let error = p
                    .iter()
                    .map(|coord| (coord.hi - coord.lo).abs())
                    .sum::<f64>();
                estimate - error - segment_roundoff(estimate_point, a, b) > lower
            } else {
                let target = target
                    .get_or_insert_with(|| positive_spans(to))
                    .as_deref()?;
                clears(p, target, lower, &mut splits)?
            };
            if confirmed {
                largest = estimate;
            }
        }
    }
    Some(largest)
}
