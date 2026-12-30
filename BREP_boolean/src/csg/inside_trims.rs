//! Whether a box of a face's chart lies in the face, clear of every trim: from the poles of the trims alone, halved until they say so.
use super::round_wall::MOST_DEGREE;
use crate::topology::FaceRecord;
use crate::Vec4;
use brep_geometry::curve::bezier_decompose_raw;

/// A box of the chart, by u and by v.
pub(super) type ChartBox = [[f64; 2]; 2];

/// Halvings of a trim before it counts as one that comes near the box.
const HALVINGS: u32 = 40;

/// `Some` whether the box is inside the face; `None` where a trim comes into it or the trims cannot be read.
///
/// A line goes up from the middle of the box, and the trims it meets are counted. A trim whose hull lies beside the box meets it or not by
/// where its two ends are. No trim may end in the strip of the line, so that a gap between two trims' ends does not count wrongly.
pub(super) fn holds(face: &FaceRecord, place: ChartBox) -> Option<bool> {
    let [[u0, u1], [v0, v1]] = place;
    if !(u0 < u1 && v0 < v1) {
        return None;
    }
    let slack = [0.5 * (u1 - u0), 0.5 * (v1 - v0)];
    let mut met = 0usize;
    for ring in &face.loops {
        let mut ends = Vec::with_capacity(2 * ring.coedges.len());
        for coedge in &ring.coedges {
            let curve = &coedge.pcurve;
            if curve.control_points.iter().any(|pole| !(pole.w > 0.0 && pole.w.is_finite() && pole.x.is_finite() && pole.y.is_finite())) {
                return None;
            }
            // Before anything counts with them: a torn trim can say any number.
            if !(1..=MOST_DEGREE).contains(&curve.degree) || curve.control_points.len() <= curve.degree || curve.knots.len() != curve.control_points.len() + curve.degree + 1 {
                return None;
            }
            let zero = Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };
            let spans = bezier_decompose_raw(&curve.knots, &curve.control_points, curve.degree, zero, |upper, lower, share| between(lower, upper, share))?;
            ends.extend([spans.first()?.first()?, spans.last()?.last()?].map(flat));
            for span in spans {
                met += usize::from(meets(span, place, HALVINGS)?);
            }
        }
        // Each end goes on in one other, and in no more: a ring open in the chart has no inside there, and of three ends that meet it is not
        // known which goes on in which.
        let near = |one: &[f64; 2], two: &[f64; 2]| (one[0] - two[0]).abs() <= slack[0] && (one[1] - two[1]).abs() <= slack[1];
        let joined = |one: &[f64; 2]| ends.iter().filter(|two| near(one, two)).count() == 2;
        if ends.iter().any(|end| end[0] >= u0 && end[0] <= u1) || !ends.iter().all(joined) {
            return None;
        }
    }
    Some(met % 2 == 1)
}

/// Whether the line up from the middle of `place` meets the span an odd number of times.
fn meets(span: Vec<Vec4>, place: ChartBox, halvings: u32) -> Option<bool> {
    let [[u0, u1], [v0, v1]] = place;
    let points = || span.iter().map(flat);
    if points().all(|at| at[0] < u0) || points().all(|at| at[0] > u1) || points().all(|at| at[1] < v0) {
        return Some(false);
    }
    let middle = 0.5 * (u0 + u1);
    if points().all(|at| at[1] > v1) {
        return Some((flat(span.first()?)[0] > middle) != (flat(span.last()?)[0] > middle));
    }
    let halvings = halvings.checked_sub(1)?;
    // De Casteljau's two halves.
    let (mut left, mut right, mut row) = (Vec::with_capacity(span.len()), Vec::with_capacity(span.len()), span);
    while let (Some(first), Some(last)) = (row.first().copied(), row.last().copied()) {
        left.push(first);
        right.push(last);
        row = row.windows(2).map(|two| between(two[0], two[1], 0.5)).collect();
    }
    right.reverse();
    Some(meets(left, place, halvings)? != meets(right, place, halvings)?)
}

fn flat(pole: &Vec4) -> [f64; 2] {
    [pole.x / pole.w, pole.y / pole.w]
}

fn between(one: Vec4, two: Vec4, at: f64) -> Vec4 {
    let mix = |a: f64, b: f64| a * (1.0 - at) + b * at;
    Vec4 { x: mix(one.x, two.x), y: mix(one.y, two.y), z: mix(one.z, two.z), w: mix(one.w, two.w) }
}

