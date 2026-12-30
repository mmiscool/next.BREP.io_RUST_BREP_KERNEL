//! `BREP_ZERO_AREA_WHOLE_SPAN` (default on): a face is empty only where that is proven.
//!
//! Its two edges were read against each other at 17 stations. A cap 2.5e-7 wide with a lobe 0.2 high between two of them read as
//! empty: it was folded away, 0.003 of volume with it, and nothing said so. Here the two edges are cut into matching pieces until a
//! bound over ALL of each pair keeps them within the weld ([`apart`]), and the face's own area is read as well: two edges on one curve
//! also bound the whole rest of a closed surface. What is not settled is not empty.
//!
//! That area is read from the face's trims, and they need not lie on its edges: a pin 1e-4 beside its bore had two caps whose edges were
//! one rim and whose trims stood 1e-4 apart, and they stayed. On a plane the edges alone can say it ([`out_and_back`]).
use super::EdgeRecord;
use crate::curve::bezier_decompose_raw;
use crate::projection::project_point_to_curve;
use crate::{CoedgeRecord, FaceRecord, NurbsCurve, Vec3, Vec4};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_ZERO_AREA_WHOLE_SPAN", true)
}

/// The most pairs of pieces read for one face. Arcs of one circle take one for each of their spans; an arc of radius 1000 and a
/// spline fitted to it took about 1,100.
const PIECES: usize = 1 << 13;

/// One polynomial piece, as its homogeneous control points.
type Piece = Vec<Vec4>;

/// Whether `along` and `kept` are proven to run within `weld` of each other, every point of either, the same way round or against it.
pub(super) fn together(along: &EdgeRecord, kept: &EdgeRecord, same_direction: bool, weld: f64) -> bool {
    paired(along, kept, same_direction, weld, |one, two| Some(apart(one, two)? <= weld && apart(two, one)? <= weld))
}

/// Whether `along` and `kept` can be cut into pairs of pieces, in order from end to end, each of which `close` calls close. Where one of
/// them has nothing left, all of the other's rest lies within `weld` of that end.
fn paired(along: &EdgeRecord, kept: &EdgeRecord, same_direction: bool, weld: f64, close: impl Fn(&[Vec4], &[Vec4]) -> Option<bool>) -> bool {
    let proven = || {
        let (one, mut two) = (drawn(along)?, drawn(kept)?);
        if !same_direction {
            two.reverse();
            two.iter_mut().for_each(|piece| piece.reverse());
        }
        let mut left = vec![(one, two)];
        for _ in 0..PIECES {
            let Some((one, two)) = left.pop() else { return Some(()) };
            let ((one_before, one_after), (two_before, two_after)) = if one.len() > 1 {
                let (before, after) = one.split_at(one.len() / 2);
                ((before.to_vec(), after.to_vec()), at_foot(&two, after[0][0].point().ok()?, weld)?)
            } else if two.len() > 1 {
                let (before, after) = two.split_at(two.len() / 2);
                (at_foot(&one, after[0][0].point().ok()?, weld)?, (before.to_vec(), after.to_vec()))
            } else if close(&one[0], &two[0])? {
                continue;
            } else {
                let (before, after) = cut(&one[0], 0.5);
                let middle = after[0].point().ok()?;
                ((vec![before], vec![after]), at_foot(&two, middle, weld)?)
            };
            // Where the cut fell on an end of one of them, all that the other still has there must lie within the weld of that end.
            let stub = |rest: &[Piece], end: Option<Vec4>| {
                let end = end?.point().ok()?;
                rest.iter().try_fold(true, |all, piece| Some(all && places(piece)?.0.iter().all(|place| place.sub(end).length() <= weld)))
            };
            let first = |pieces: &[Piece]| pieces.first().map(|piece| piece[0]);
            let last = |pieces: &[Piece]| pieces.last().map(|piece| piece[piece.len() - 1]);
            let (one_starts, two_starts) = (first(&one_after), first(&two_after));
            let sides = [(last(&one_before), last(&two_before), one_after, two_after), (one_starts, two_starts, one_before, two_before)];
            for (one_end, two_end, one, two) in sides {
                match (one.is_empty(), two.is_empty()) {
                    (false, false) => left.push((one, two)),
                    (true, false) if stub(&two, one_end)? => {}
                    (false, true) if stub(&one, two_end)? => {}
                    _ => return None,
                }
            }
        }
        None
    };
    proven().is_some()
}

/// Whether the edges of `face` alone say that it is empty, whatever its trims enclose. Asked of edges that run [`together`] in
/// `same_direction`; what is not shown here is left to the area.
///
/// The face lies on a plane, and its one loop is out along the one edge and back along the other, the two never farther than a weld apart
/// at the same step of their way ([`in_step`]). The straight ways from each step to its own sweep all that the loop goes round, so all of
/// it lies within a weld of the kept edge: no more than a strip of a weld to either side and a disc of a weld for the ends. That strip is
/// what a face of no area may have, and on an edge of 100 welds the disc adds less than two hundredths to it.
///
/// Twice the same way round a circle is not back again, a shorter edge may carry a lobe wider than itself, and on a curved face the rest of
/// the surface may be what is meant.
pub(super) fn out_and_back(face: &FaceRecord, along: &EdgeRecord, kept: &EdgeRecord, same_direction: bool, weld: f64) -> bool {
    let [lp] = face.loops.as_slice() else { return false };
    let [one, two] = lp.coedges.as_slice() else { return false };
    let of_both = [one.edge_id, two.edge_id] == [kept.id, along.id] || [one.edge_id, two.edge_id] == [along.id, kept.id];
    // Where a coedge begins and ends, as the loop uses it.
    let ends = |coedge: &CoedgeRecord| {
        let edge = if coedge.edge_id == kept.id { kept } else { along };
        let (from, to) = if coedge.forward { (edge.t0, edge.t1) } else { (edge.t1, edge.t0) };
        Some([edge.curve.evaluate(from).ok()?, edge.curve.evaluate(to).ok()?])
    };
    let meet = |ends: Option<([Vec3; 2], [Vec3; 2])>| ends.is_some_and(|(one, two)| one[1].sub(two[0]).length() <= weld && two[1].sub(one[0]).length() <= weld);
    weld > 0.0
        && weld.is_finite()
        && of_both
        && (one.forward != two.forward) == same_direction
        && face.surface.is_affine().unwrap_or(false)
        && meet(ends(one).zip(ends(two)))
        && unbroken(along).is_some()
        && unbroken(kept).is_some_and(|length| length.is_finite() && length >= 100.0 * weld)
        && paired(along, kept, same_direction, weld, |one, two| Some(in_step(one, two)? <= weld))
}

/// A length `edge` is no shorter than, by the straight ways from end to middle to end of its pieces; `None` where the curve may break off
/// at a knot and go on elsewhere, on the way or where the edge ends: `evaluate` would read the other side there.
pub(super) fn unbroken(edge: &EdgeRecord) -> Option<f64> {
    let (curve, [low, high]) = (&edge.curve, [edge.t0.min(edge.t1), edge.t0.max(edge.t1)]);
    let [first, last] = curve.domain().ok()?;
    let within: Vec<f64> = curve.knots.iter().copied().filter(|knot| low <= *knot && *knot <= high && first < *knot && *knot < last).collect();
    if within.windows(curve.degree + 1).any(|knots| knots[0] == knots[curve.degree]) {
        return None;
    }
    drawn(edge)?.iter().try_fold(0.0, |length, piece| {
        let middle = cut(piece, 0.5).1[0].point().ok()?;
        Some(length + middle.sub(piece[0].point().ok()?).length() + piece[piece.len() - 1].point().ok()?.sub(middle).length())
    })
}

/// The area of `face` over that of a strip a weld to either side of `kept`: a face of no area has no more than 1.
pub(super) fn area_share(face: &FaceRecord, kept: &EdgeRecord, weld: f64) -> Result<f64, String> {
    let area = crate::mass_properties::face_area(face)?;
    let length = crate::mass_properties::curve_arc_length(&kept.curve, kept.t0, kept.t1)?;
    Ok(area.abs() / (2.0 * weld * length))
}

/// How far the two edges stand apart at their two ends, for the debug line: more than a weld is a kind of its own, the vertices being shared.
pub(super) fn ends_apart(along: &EdgeRecord, kept: &EdgeRecord, same_direction: bool) -> Option<[f64; 2]> {
    let (from, to) = if same_direction { (kept.t0, kept.t1) } else { (kept.t1, kept.t0) };
    let gap = |t: f64, u: f64| Some(along.curve.evaluate(t).ok()?.sub(kept.curve.evaluate(u).ok()?).length());
    Some([gap(along.t0, from)?, gap(along.t1, to)?])
}

/// The polynomial pieces of an edge, from its start to its end: exactly the stretch its trim names. `NurbsCurve::split` would move a cut
/// to a knot beside it and drop what lies between, and a short parameter step can hold a long way in space.
fn drawn(edge: &EdgeRecord) -> Option<Vec<Piece>> {
    let curve = &edge.curve;
    let zero = Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };
    let blend = |a: Vec4, b: Vec4, t: f64| a.scale(t).add(b.scale(1.0 - t));
    let spans = bezier_decompose_raw(&curve.knots, &curve.control_points, curve.degree, zero, blend)?;
    let mut knots = curve.knots.clone();
    knots.dedup();
    if knots.len() != spans.len() + 1 {
        return None;
    }
    // The curve stands still outside its domain: `evaluate` clamps.
    let [low, high] = [edge.t0.min(edge.t1), edge.t0.max(edge.t1)].map(|t| t.clamp(knots[0], knots[spans.len()]));
    if !(low < high) {
        return None;
    }
    let mut pieces = Vec::with_capacity(spans.len());
    for (span, ends) in spans.into_iter().zip(knots.windows(2)) {
        let (from, to) = (low.max(ends[0]), high.min(ends[1]));
        if !(from < to) {
            continue;
        }
        let mut piece = span;
        if to < ends[1] {
            piece = cut(&piece, (to - ends[0]) / (ends[1] - ends[0])).0;
        }
        if from > ends[0] {
            piece = cut(&piece, (from - ends[0]) / (to - ends[0])).1;
        }
        pieces.push(piece);
    }
    if edge.t0 > edge.t1 {
        pieces.reverse();
        pieces.iter_mut().for_each(|piece| piece.reverse());
    }
    (!pieces.is_empty()).then_some(pieces)
}

/// A piece before and after `place` between 0 and 1 (de Casteljau).
fn cut(piece: &[Vec4], place: f64) -> (Piece, Piece) {
    let mut row = piece.to_vec();
    let (mut before, mut after) = (vec![row[0]], vec![row[row.len() - 1]]);
    while row.len() > 1 {
        row = row.windows(2).map(|pair| pair[0].scale(1.0 - place).add(pair[1].scale(place))).collect();
        before.push(row[0]);
        after.push(row[row.len() - 1]);
    }
    after.reverse();
    (before, after)
}

/// `pieces` cut where they come nearest `point`, `None` where that is farther than `weld`. The end of a piece at the same place is taken
/// instead. Any place would do: it only pairs the pieces, [`apart`] judges them.
fn at_foot(pieces: &[Piece], point: Vec3, weld: f64) -> Option<(Vec<Piece>, Vec<Piece>)> {
    let mut nearest: Option<(f64, usize, f64)> = None;
    for (index, piece) in pieces.iter().enumerate() {
        // A piece lies in the box of its control points.
        let (places, _) = places(piece)?;
        let clear = [|p: Vec3| p.x, |p: Vec3| p.y, |p: Vec3| p.z].iter().any(|read| {
            let least = places.iter().map(|place| read(*place)).fold(f64::INFINITY, f64::min);
            let most = places.iter().map(|place| read(*place)).fold(f64::NEG_INFINITY, f64::max);
            read(point) < least - weld || read(point) > most + weld
        });
        if clear {
            continue;
        }
        let degree = piece.len() - 1;
        let knots = [vec![0.0; degree + 1], vec![1.0; degree + 1]].concat();
        let curve = NurbsCurve::new(degree, knots, piece.clone()).ok()?;
        let place = project_point_to_curve(&curve, point).ok()?.u.clamp(0.0, 1.0);
        let on = curve.evaluate(place).ok()?;
        let same = |end: usize| places[end].sub(on).length() <= 1e-3 * weld;
        let place = if same(0) && place <= 0.5 { 0.0 } else if same(degree) && place > 0.5 { 1.0 } else { place };
        let gap = on.sub(point).length();
        if gap <= weld && nearest.is_none_or(|(least, ..)| gap < least) {
            nearest = Some((gap, index, place));
        }
    }
    let (_, index, place) = nearest?;
    let (mut before, mut after) = (pieces[..index].to_vec(), Vec::new());
    if place <= 0.0 {
        after.push(pieces[index].clone());
    } else if place >= 1.0 {
        before.push(pieces[index].clone());
    } else {
        let (first, second) = cut(&pieces[index], place);
        before.push(first);
        after.push(second);
    }
    after.extend_from_slice(&pieces[index + 1..]);
    Some((before, after))
}

/// The control points in space and their weights, `None` where a weight is not positive: the curve then leaves their hull.
fn places(controls: &[Vec4]) -> Option<(Vec<Vec3>, Vec<f64>)> {
    controls.iter().map(|control| (control.w > 0.0).then(|| Some((control.point().ok()?, control.w))).flatten()).collect::<Option<Vec<_>>>().map(|all| all.into_iter().unzip())
}

/// The control points of one polynomial piece raised to `degree`, its end weights made 1: that moves no point of it, only the
/// parameters, and two arcs of one circle then have the same weights.
fn raised(piece: &[Vec4], degree: usize) -> Option<(Vec<Vec3>, Vec<f64>)> {
    let mut controls = piece.to_vec();
    while controls.len() <= degree {
        let count = controls.len();
        let between = (1..count).map(|k| {
            let share = k as f64 / count as f64;
            controls[k - 1].scale(share).add(controls[k].scale(1.0 - share))
        });
        controls = [controls[0]].into_iter().chain(between).chain([controls[count - 1]]).collect();
    }
    let (first, last) = (controls[0].w, controls[degree].w);
    if !(first > 0.0 && last > 0.0) {
        return None;
    }
    let step = (first / last).powf(1.0 / degree as f64);
    for (k, control) in controls.iter_mut().enumerate() {
        *control = control.scale(step.powi(k as i32) / first);
    }
    places(&controls)
}

/// No point of piece `one` lies farther from piece `two` than this, both one polynomial piece.
///
/// At equal parameters the two stand apart by the weighted mean of what their control points do, and by the difference of the weights
/// times the size of the piece. Only what goes ACROSS the piece counts in full: `two` leaves its chord by no more than the steepest leg
/// of its control polygon, so a step along the chord moves it by that share across. A step beyond its end counts in full again.
fn apart(one: &[Vec4], two: &[Vec4]) -> Option<f64> {
    let degree = one.len().max(two.len()) - 1;
    let ((ones, one_weights), (twos, two_weights)) = (raised(one, degree)?, raised(two, degree)?);
    let largest = |values: &mut dyn Iterator<Item = f64>| values.fold(0.0_f64, f64::max);
    // Every control point against every other: enough where both pieces are next to nothing.
    let near = largest(&mut ones.iter().flat_map(|a| twos.iter().map(|b| a.sub(*b).length())));
    let chord = twos[degree].sub(twos[0]);
    let length = chord.length();
    let differ = largest(&mut one_weights.iter().zip(&two_weights).map(|(a, b)| (a / b - 1.0).abs()));
    if !(length > 0.0 && differ < 0.5) {
        return Some(near);
    }
    let way = chord.scale(1.0 / length);
    let split = |step: Vec3| {
        let along = step.dot(way);
        (along, step.sub(way.scale(along)).length())
    };
    let mut steepest = 0.0_f64;
    for leg in twos.windows(2).map(|pair| pair[1].sub(pair[0])).filter(|leg| leg.length() > 0.0) {
        let (along, across) = split(leg);
        if !(along > 0.0) {
            return Some(near);
        }
        steepest = steepest.max(across / along);
    }
    let weighed = 2.0 * differ / (1.0 - differ);
    let steps: Vec<_> = ones.iter().zip(&twos).map(|(a, b)| split(a.sub(*b))).collect();
    let sizes: Vec<_> = twos.iter().map(|b| split(b.sub(twos[0]))).collect();
    let across = largest(&mut steps.iter().map(|step| step.1)) + weighed * largest(&mut sizes.iter().map(|size| size.1));
    let along = largest(&mut steps.iter().map(|step| step.0.abs())) + weighed * largest(&mut sizes.iter().map(|size| size.0.abs()));
    let beyond = largest(&mut ones.iter().map(|a| {
        let place = a.sub(twos[0]).dot(way);
        (-place).max(place - length)
    }));
    Some(near.min((across + steepest * along).hypot(beyond)))
}

/// Two polynomial pieces drawn at one pace, by their weights at the ends, are never farther apart than this at the same step: infinity where
/// that is not known. Nothing is
/// taken off for a step along the way, as [`apart`] does.
///
/// They differ by the weighted mean of what their control points do, and by the difference of the weights times the size of the piece.
pub(super) fn in_step(one: &[Vec4], two: &[Vec4]) -> Option<f64> {
    let degree = one.len().max(two.len()) - 1;
    let ((ones, one_weights), (twos, two_weights)) = (raised(one, degree)?, raised(two, degree)?);
    // `f64::max` passes over what is not a number: one such value and nothing is known.
    let largest = |values: &mut dyn Iterator<Item = f64>| values.map(|value| value.is_finite().then_some(value)).try_fold(0.0_f64, |most, value| Some(most.max(value?)));
    let read = || {
        largest(&mut one_weights.iter().chain(&two_weights).copied())?;
        let differ = largest(&mut one_weights.iter().zip(&two_weights).map(|(a, b)| (a / b - 1.0).abs()))?;
        let points = largest(&mut ones.iter().zip(&twos).map(|(a, b)| a.sub(*b).length()))?;
        let size = largest(&mut twos.iter().map(|b| b.sub(twos[0]).length()))?;
        (differ < 0.5).then(|| points + 2.0 * differ / (1.0 - differ) * size).filter(|far| far.is_finite())
    };
    Some(read().unwrap_or(f64::INFINITY))
}
