//! How often a ring of curves goes round a straight line, and whether a curve keeps off a ray: from the hulls of the poles.
use crate::round_wall::MOST_DEGREE;
use crate::topology::EdgeRecord;
use crate::{Vec3, Vec4};
use brep_geometry::curve::bezier_decompose_raw;
use std::f64::consts::TAU;

/// Halvings of a span before it counts as one that comes near.
const HALVINGS: u32 = 24;

/// One polynomial span: poles with positive weights, whose hull holds all of it.
pub(super) type Span = Vec<Vec4>;

pub(super) fn place(pole: &Vec4) -> Vec3 {
    Vec3::new(pole.x / pole.w, pole.y / pole.w, pole.z / pole.w)
}

/// The spans of `edge` over its own `t0..t1`, in the order of its curve; `None` where the curve cannot be read.
pub(super) fn spans(edge: &EdgeRecord) -> Option<Vec<Span>> {
    let (degree, poles, knots) = (edge.curve.degree, &edge.curve.control_points, &edge.curve.knots);
    let sound = |pole: &Vec4| pole.w > 0.0 && [pole.x, pole.y, pole.z, pole.w].iter().all(|at| at.is_finite());
    if !(1..=MOST_DEGREE).contains(&degree) || poles.len() <= degree || knots.len() != poles.len() + degree + 1 || !poles.iter().all(sound) {
        return None;
    }
    if !(edge.t0 >= knots[degree] && edge.t1 <= knots[poles.len()] && edge.t0 < edge.t1) {
        return None;
    }
    let zero = Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };
    let whole = bezier_decompose_raw(knots, poles, degree, zero, |upper, lower, share| between(&lower, &upper, share))?;
    let mut breaks: Vec<f64> = knots[degree..=poles.len()].to_vec();
    breaks.dedup();
    if whole.len() + 1 != breaks.len() {
        return None;
    }
    let mut active = Vec::new();
    for (span, ends) in whole.into_iter().zip(breaks.windows(2)) {
        let [from, to] = [ends[0].max(edge.t0), ends[1].min(edge.t1)];
        if from >= to {
            continue;
        }
        let kept = if to < ends[1] { halves(span, (to - ends[0]) / (ends[1] - ends[0])).0 } else { span };
        // Of what is left, `from` stands at its share of `ends[0]..to`.
        active.push(if from > ends[0] { halves(kept, (from - ends[0]) / (to - ends[0])).1 } else { kept });
    }
    Some(active)
}

/// The same way from its other end.
pub(super) fn reversed(mut spans: Vec<Span>) -> Vec<Span> {
    spans.reverse();
    spans.iter_mut().for_each(|span| span.reverse());
    spans
}

/// How often `ring`, spans in order and joined by short straight steps, goes round the line through `at` along `axis`, by the right hand;
/// `None` if it comes nearer to the line than `clear`. A span whose poles all stand on one side of the line turns by the angle of its ends.
pub(super) fn turns(ring: &[Span], at: Vec3, axis: Vec3, clear: f64) -> Option<i64> {
    let axis = axis.normalized().ok()?;
    let one = axis.perpendicular().ok()?;
    let two = axis.cross(one);
    let mut turned = 0.0;
    for (index, span) in ring.iter().enumerate() {
        let step = vec![*span.last()?, *ring[(index + 1) % ring.len()].first()?];
        for span in [span.clone(), step] {
            turned += angle(span, &|pole| { let off = place(pole).sub(at); [off.dot(one), off.dot(two)] }, clear, HALVINGS)?;
        }
    }
    let count = turned / TAU;
    ((count - count.round()).abs() < 1e-6).then_some(count.round() as i64)
}

fn angle(span: Span, flat: &impl Fn(&Vec4) -> [f64; 2], clear: f64, halvings: u32) -> Option<f64> {
    let points: Vec<[f64; 2]> = span.iter().map(flat).collect();
    let middle = points.iter().fold([0.0, 0.0], |sum, at| [sum[0] + at[0], sum[1] + at[1]]);
    let far = middle[0].hypot(middle[1]);
    if far > 0.0 && points.iter().all(|at| (at[0] * middle[0] + at[1] * middle[1]) / far > clear) {
        let (from, to) = (points.first()?, points.last()?);
        return Some((from[0] * to[1] - from[1] * to[0]).atan2(from[0] * to[0] + from[1] * to[1]));
    }
    // An end nearer than `clear` stays so however often it is halved.
    if halvings == 0 || [points.first()?, points.last()?].iter().any(|at| !(at[0].hypot(at[1]) > clear)) {
        return None;
    }
    let (left, right) = halves(span, 0.5);
    Some(angle(left, flat, clear, halvings - 1)? + angle(right, flat, clear, halvings - 1)?)
}

/// Whether the span keeps farther than `clear` from the whole ray, its start included.
pub(super) fn passes(span: &Span, from: Vec3, along: Vec3, clear: f64) -> bool {
    passes_by(span.clone(), from, along, clear, HALVINGS)
}

fn passes_by(span: Span, from: Vec3, along: Vec3, clear: f64, halvings: u32) -> bool {
    let points: Vec<Vec3> = span.iter().map(|pole| place(pole).sub(from)).collect();
    let middle = points.iter().fold(Vec3::default(), |sum, at| sum.add(*at));
    let aside = middle.sub(along.scale(middle.dot(along)));
    let far = aside.length();
    if points.iter().all(|at| at.dot(along) < -clear) || (far > 0.0 && points.iter().all(|at| at.dot(aside) / far > clear)) {
        return true;
    }
    let off = |at: &Vec3| at.sub(along.scale(at.dot(along).max(0.0))).length() > clear;
    if halvings == 0 || !points.first().is_some_and(off) || !points.last().is_some_and(off) {
        return false;
    }
    let (left, right) = halves(span, 0.5);
    passes_by(left, from, along, clear, halvings - 1) && passes_by(right, from, along, clear, halvings - 1)
}

/// De Casteljau's two parts.
fn halves(span: Span, at: f64) -> (Span, Span) {
    let (mut left, mut right, mut row) = (Vec::with_capacity(span.len()), Vec::with_capacity(span.len()), span);
    while let (Some(first), Some(last)) = (row.first().copied(), row.last().copied()) {
        left.push(first);
        right.push(last);
        row = row.windows(2).map(|two| between(&two[0], &two[1], at)).collect();
    }
    right.reverse();
    (left, right)
}

fn between(one: &Vec4, two: &Vec4, at: f64) -> Vec4 {
    let mix = |a: f64, b: f64| a * (1.0 - at) + b * at;
    Vec4 { x: mix(one.x, two.x), y: mix(one.y, two.y), z: mix(one.z, two.z), w: mix(one.w, two.w) }
}
