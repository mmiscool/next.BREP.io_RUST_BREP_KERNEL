//! WHERE A PARAMETER POINT LIES AGAINST THE TRIMS AS THEY ARE STORED, proved from the chords.
//!
//! The generic lane counts crossings on chords between sampled stations. Chord `j` stands in for a piece of the stored
//! path: the curve over the chord's parameters and, behind a trim's last station, the straight join from that trim's own
//! end to the next trim's own start. The path is taken only where it is ONE closed curve: no knot runs back, none inside a
//! trim is as many as would let it jump, and the stations run from the trim's start to its end without a gap.
//!
//! The chord's REACH `h(j)` is the farthest that any control point of the exact Bezier pieces of its path lies from it,
//! rounded outward. Path and chord then lie in one convex capsule of radius `h(j)`, and the straight homotopy from the
//! one to the other stays in it. Neighbours meet in one point of the path and one vertex of the polygon, so the
//! homotopies join up; the vertex itself need not lie on the path, and NOTHING is assumed of how the station was
//! evaluated. Hence, for a point farther from EVERY chord than its reach plus the tolerance, the parity on the chords is
//! the parity of the closed stored trims, and the point is farther than the tolerance from them. A chord that is nearer
//! is halved, curve and all, until that holds of every half, or until an actual point of the path is within the tolerance.
//!
//! What this says is about the trims AS STORED, in the parameter plane. A gap between two trims is closed by its straight
//! join, and a trim that lies wrong itself is believed. On a surface that closes on itself the place has more than one
//! parameter: it is read only where all trims lie in one turn and the point is clear of the seam. A pole, or a loop that
//! runs round a periodic surface, is no matter of parity: whoever asks keeps to the faces of the generic lane ([`containment_lane`]).
//!
//! ROUNDING. `u` is the unit roundoff, `p` the degree, `R` the heaviest weight over the lightest, `C` the largest
//! coordinate of a control point.
//! - One mean `a(1 - s) + bs`, `s = (at - left) / (right - left)`, `left <= at <= right`: `s` errs by at most `3u`, the clamp
//!   takes it no farther off, `1 - s` errs by `4u`, two products and a sum add `3u`. That is `10u` of the largest number that goes
//!   in, on top of the error the inputs bring, which a mean does not enlarge. `p` means follow one another: `10pu`. Halving
//!   has `s` exact: `pu` a time. So after `l` halvings every weighted coordinate and every weight is within `10pu(1 + l)`
//!   of the largest of its kind.
//! - Dividing by the weight: at most `2 * 10pu(1 + l) * RC * 4/3 + 2uC` a coordinate while that bound is small against a weight, and `sqrt 2` times it in
//!   the plane: below `41pu(1 + l)RC`. [`rounding`] says 64, and declines a trim where 64 times that over all halvings
//!   passes a hundredth, or a number lies outside `1e-50..1e50`, so that second-order terms and underflow are covered.
//! - A distance from a segment: `S` the sum of the three largest coordinates. Differences, foot and length err by `16uS`; a foot
//!   placed wrong by `9u` of its own distance costs `13uS` more. [`distance`] says 64.
//! - Sums that are compared are rounded outward by [`outward`]; the sides of a line carry Shewchuk's bound.
use super::{prepared_face, timed_lane, GenericPrep, PolygonClass, PreparedFace, Vec2};
use crate::topology::FaceRecord;
use crate::NurbsCurve;

/// The unit roundoff.
const U: f64 = f64::EPSILON / 2.0;
/// How often one chord may be halved, and how many halves one question may read.
const LEVELS: u32 = 48;
const READS: usize = 4096;
/// Numbers beyond this are not read, nor weights below its reciprocal, and orientations this small are not trusted.
const LARGEST: f64 = 1e50;
const SMALLEST: f64 = 1e-280;
/// By how much of a turn a trim stored on the seam may leave the domain and still count as lying on it. Whatever it is, a
/// point is kept that much farther from the seam.
const SPILL: f64 = 1e-9;

/// `BREP_FACE_COUNT_BY_CURVE` (default off until its promotion).
pub(super) fn enabled() -> bool {
    crate::switch!("BREP_FACE_COUNT_BY_CURVE", false)
}

/// What [`read_stored_trims_over`] can say.
#[doc(hidden)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StoredTrims {
    /// Inside or Outside: the parity of the closed stored trims, and the point is farther than the tolerance from them.
    /// Boundary: a point of a stored trim, or of the straight join between two, lies within the tolerance.
    Proved(PolygonClass),
    /// Neither was shown: the halving ran out, a crossing was too close to call, or the place is outside the surface's
    /// domain or at its seam ([`Reaches::in_one_turn`]).
    Unproved,
    /// The trims are no closed curve with a bound here: knots that run back or let a trim jump, a weight that is not
    /// positive, numbers out of range, a loop that may run round, or one that leaves the domain where the surface closes on
    /// itself.
    Unread,
}

/// A piece of path: a Bezier net (weighted `x`, `y`, and the weight), and the chord it is read against, whose ends need not
/// lie on it.
struct Piece {
    net: Vec<[f64; 3]>,
    ends: [Vec2; 2],
    level: u32,
}

/// Every chord's reach, prepared once a face.
pub(super) struct Reaches {
    chords: Vec<Vec<f64>>,
    largest: f64,
    /// Every trim's own first point, by loop and coedge.
    starts: Vec<Vec<Vec2>>,
    /// How far an evaluated point may stand off the curve's own, over all trims, and what each halving adds.
    rounding: f64,
    /// Every join between two trims is proved narrower than a quarter of the domain, along u and along v. A wider one may stand for a
    /// loop that runs round the surface, where parity says nothing.
    closed_loops: bool,
    /// The surface's domain along u and along v and, where the surface closes on itself that way, how far the path of any
    /// trim or join may leave it.
    turn: [([f64; 2], Option<f64>); 2],
}

/// A sum of a few numbers that are not negative, rounded outward.
fn outward(sum: f64) -> f64 {
    sum * (1.0 + 8.0 * U)
}

/// How far a place within `rounding` of `at` may lie outside `[from, to]`, nought where it cannot. Each difference is rounded
/// up before the sum: a negative one cancels against `rounding`, and what it lost would show in no share of the sum.
fn excursion(at: f64, [from, to]: [f64; 2], rounding: f64) -> f64 {
    let out = (from - at).next_up().max((at - to).next_up());
    (out + rounding).next_up().max(0.0)
}

/// The distance of `p` from the segment, between a lower and an upper bound.
fn distance(p: Vec2, [a, b]: [Vec2; 2]) -> (f64, f64) {
    let (along, to) = (b.sub(a), p.sub(a));
    let square = along.dot(along);
    let at = if square > 1e-200 { (to.dot(along) / square).clamp(0.0, 1.0) } else { 0.0 };
    let read = to.sub(along.scale(at)).length();
    let size = |v: Vec2| v.x.abs().max(v.y.abs());
    // A segment too short to divide by is read as its start.
    let short = if square > 1e-200 { 0.0 } else { 2.0 * (along.x.abs() + along.y.abs()) };
    let slack = 64.0 * U * (size(p) + size(a) + size(b)) + short + 1e-100;
    (read - slack, read + slack)
}

/// Whether `p` lies to the left of the line from `a` to `b`, or `None` where rounding leaves it open: the sign of a
/// determinant with Shewchuk's first error bound.
fn left_of(p: Vec2, [a, b]: [Vec2; 2]) -> Option<bool> {
    let (left, right) = ((a.x - p.x) * (b.y - p.y), (a.y - p.y) * (b.x - p.x));
    let (side, size) = (left - right, left.abs() + right.abs());
    (size > SMALLEST && side.abs() > (3.0 + 16.0 * U) * U * size * 1.0000001).then_some(side > 0.0)
}

/// The box from `low` to `high` against a segment: a lower bound of their distance (nought unless they are seen apart
/// along x, along y or across the segment), and an upper one, that of the box's middle.
fn box_distance([low, high]: [Vec2; 2], middle: Vec2, ends: [Vec2; 2]) -> (f64, f64) {
    let [a, b] = ends;
    let corners = [low, Vec2 { x: high.x, y: low.y }, high, Vec2 { x: low.x, y: high.y }];
    let sides = corners.map(|corner| left_of(corner, ends));
    let beside = sides.iter().all(|side| *side == Some(true)) || sides.iter().all(|side| *side == Some(false));
    let apart = beside || low.x > a.x.max(b.x) || high.x < a.x.min(b.x) || low.y > a.y.max(b.y) || high.y < a.y.min(b.y);
    let upper = distance(middle, ends).1;
    if !apart {
        return (0.0, upper);
    }
    // Apart, two convex figures are nearest at a corner of one of them.
    let to_box = |p: Vec2| distance(p, [Vec2 { x: p.x.clamp(low.x, high.x), y: p.y.clamp(low.y, high.y) }; 2]).0;
    let all = corners.iter().map(|corner| distance(*corner, ends).0).chain([to_box(a), to_box(b)]);
    (all.fold(f64::INFINITY, |least, next| if next >= least { least } else { next }).max(0.0), upper)
}

/// Whether the ray from `p` along +x crosses the segment (upper end excluded), or `None` where rounding leaves it open.
/// The heights are compared as they are.
fn crosses(p: Vec2, [a, b]: [Vec2; 2]) -> Option<bool> {
    if (a.y > p.y) == (b.y > p.y) {
        return Some(false);
    }
    Some(left_of(p, [a, b])? == (b.y > a.y))
}

/// How far an evaluated point of this trim may stand off its own, before any halving: see ROUNDING above.
fn rounding(curve: &NurbsCurve) -> Option<f64> {
    let (mut lightest, mut heaviest, mut largest) = (f64::INFINITY, 0.0f64, 0.0f64);
    for c in &curve.control_points {
        let [x, y] = [c.x, c.y].map(|weighted| weighted.abs().max((weighted / c.w).abs()));
        if !(c.w >= 1.0 / LARGEST && c.w <= LARGEST && x <= LARGEST && y <= LARGEST) {
            return None;
        }
        (lightest, heaviest) = (lightest.min(c.w), heaviest.max(c.w));
        largest = largest.max((c.x / c.w).abs()).max((c.y / c.w).abs());
    }
    let share = 64.0 * curve.degree as f64 * U * (heaviest / lightest);
    (share * (1 + LEVELS) as f64 <= 0.01).then_some(share * largest + 1e-100)
}

/// Whether the trim is one continuous curve over its domain: the knots never run back, and none strictly inside is there
/// more often than the degree. One that is lets the curve jump; that the two controls may agree is not asked.
fn one_curve(curve: &NurbsCurve) -> bool {
    let (p, u, n) = (curve.degree, &curve.knots, curve.control_points.len());
    if p == 0 || n < p + 1 || u.len() != n + p + 1 || !u.iter().all(|knot| knot.abs() <= LARGEST) || u.windows(2).any(|pair| pair[1] < pair[0]) {
        return false;
    }
    // Both ends start a span: nothing of the domain is cut off by a knot too many there.
    u[p] < u[p + 1] && u[n - 1] < u[n] && (p + 1..n).all(|i| i + p >= n || u[i] < u[i + p])
}

fn point_of([x, y, w]: [f64; 3]) -> Vec2 {
    Vec2 { x: x / w, y: y / w }
}

fn mean(a: [f64; 3], b: [f64; 3], s: f64) -> [f64; 3] {
    std::array::from_fn(|i| a[i] * (1.0 - s) + b[i] * s)
}

/// The Bezier nets of `curve`, which is [`one_curve`], over `[from, to]`, one a knot span, by blossoming.
fn nets(curve: &NurbsCurve, from: f64, to: f64) -> Option<Vec<Vec<[f64; 3]>>> {
    let (p, u, n) = (curve.degree, &curve.knots, curve.control_points.len());
    if !(from < to) || !(u[p] <= from && to <= u[n]) {
        return None;
    }
    let mut found = Vec::new();
    // The last span that starts at or before `from`.
    let mut k = u[..=n].partition_point(|knot| *knot <= from).saturating_sub(1).clamp(p, n - 1);
    while k < n && u[k] < to {
        let (low, high) = (u[k].max(from), u[k + 1].min(to));
        if low < high {
            let net = (0..=p).map(|i| {
                let mut d: Vec<[f64; 3]> = curve.control_points[k - p..=k].iter().map(|c| [c.x, c.y, c.w]).collect();
                for r in 1..=p {
                    // `i` of the arguments are the high end.
                    let at = if r <= i { high } else { low };
                    for j in (r..=p).rev() {
                        let (left, right) = (u[k - p + j], u[k + 1 + j - r]);
                        d[j] = mean(d[j - 1], d[j], ((at - left) / (right - left)).clamp(0.0, 1.0));
                    }
                }
                d[p]
            });
            found.push(net.collect());
        }
        k += 1;
    }
    (!found.is_empty()).then_some(found)
}

fn halved(net: &[[f64; 3]]) -> [Vec<[f64; 3]>; 2] {
    let mut row = net.to_vec();
    let (mut first, mut second) = (vec![row[0]], vec![row[row.len() - 1]]);
    while row.len() > 1 {
        row = row.windows(2).map(|pair| mean(pair[0], pair[1], 0.5)).collect();
        first.push(row[0]);
        second.push(row[row.len() - 1]);
    }
    second.reverse();
    [first, second]
}

impl Reaches {
    fn new(face: &FaceRecord, generic: &GenericPrep) -> Option<Self> {
        let mut rounded = 0.0f64;
        let mut starts = Vec::with_capacity(face.loops.len());
        for (record, chords) in face.loops.iter().zip(&generic.segments) {
            let mut firsts = Vec::with_capacity(record.coedges.len());
            let mut rest = chords.as_slice();
            for (index, coedge) in record.coedges.iter().enumerate() {
                let curve = &coedge.pcurve;
                rounded = rounded.max(rounding(curve)?);
                // This trim's stations: from its own start to its own end, each from where the last one stopped.
                let (own, others) = rest.split_at(rest.iter().take_while(|chord| chord.coedge_index == index).count());
                let whole = one_curve(curve)
                    && own.first().is_some_and(|chord| chord.parameter_start == curve.knots[curve.degree])
                    && own.last().is_some_and(|chord| chord.parameter_end == curve.knots[curve.control_points.len()])
                    && own.windows(2).all(|pair| pair[0].parameter_end == pair[1].parameter_start);
                if !whole {
                    return None;
                }
                firsts.push(point_of(nets(curve, own[0].parameter_start, own[0].parameter_end)?[0][0]));
                rest = others;
            }
            if !rest.is_empty() {
                return None;
            }
            starts.push(firsts);
        }
        let mut found = Self { chords: Vec::with_capacity(generic.loops.len()), largest: 0.0, starts, rounding: rounded, closed_loops: true, turn: [([0.0; 2], None); 2] };
        let ([u0, u1], [v0, v1]) = (face.surface.domain_u().ok()?, face.surface.domain_v().ok()?);
        let (closed_u, closed_v) = face.surface.closed_directions().ok()?;
        found.turn = [([u0, u1], closed_u.then_some(0.0)), ([v0, v1], closed_v.then_some(0.0))];
        for (loop_index, chords) in generic.segments.iter().enumerate() {
            let polygon = &generic.loops[loop_index].polygon;
            let mut reaches = Vec::with_capacity(chords.len());
            for index in 0..chords.len() {
                let ends = [polygon[index], polygon[(index + 1) % polygon.len()]];
                let pieces = found.path(face, generic, loop_index, index)?;
                if chords.get(index + 1).is_none_or(|next| next.coedge_index != chords[index].coedge_index) {
                    let join = &pieces.last()?.net;
                    let (from, to) = (point_of(join[0]), point_of(join[1]));
                    // The join at its widest, both ends' rounding charged, against the domain at its narrowest.
                    let short = |a: f64, b: f64, span: f64| outward((b - a).abs() + 2.0 * found.rounding) < 0.25 * span * (1.0 - 8.0 * U);
                    found.closed_loops &= short(from.x, to.x, u1 - u0) && short(from.y, to.y, v1 - v0);
                }
                // A piece of path lies among its controls.
                for q in pieces.iter().flat_map(|piece| &piece.net).map(|c| point_of(*c)) {
                    for (at, ([from, to], spill)) in [q.x, q.y].into_iter().zip(&mut found.turn) {
                        if let Some(spill) = spill {
                            *spill = spill.max(excursion(at, [*from, *to], rounded));
                        }
                    }
                }
                let reach = pieces.iter().map(|piece| found.reach(&piece.net, ends, 0)).fold(0.0, f64::max);
                if !(reach <= LARGEST) {
                    return None;
                }
                found.largest = found.largest.max(reach);
                reaches.push(reach);
            }
            found.chords.push(reaches);
        }
        Some(found)
    }

    /// Whether parity on the stored trims says where a point of the face lies: every loop is closed by short joins, and its
    /// whole path lies in one turn of the surface, up to rounding.
    fn is_parity(&self) -> bool {
        self.closed_loops && self.turn.iter().all(|([from, to], spill)| spill.is_none_or(|spill| spill <= SPILL * (to - from)))
    }

    /// Whether the whole box lies in the surface's domain and, where the surface closes on itself, farther than `tolerance`
    /// from both sides of the seam, with what the trims may leave the domain by. Every other turn of the box is then clear
    /// of all trims, and what is read here is read of the place on the surface.
    fn in_one_turn(&self, [low, high]: [Vec2; 2], tolerance: f64) -> bool {
        let inside = |low: f64, high: f64, ([from, to], spill): ([f64; 2], Option<f64>)| {
            // A difference is within one rounding of itself.
            let least = (low - from).min(to - high) * (1.0 - 4.0 * U);
            low >= from && high <= to && spill.is_none_or(|spill| least > outward(tolerance + spill))
        };
        inside(low.x, high.x, self.turn[0]) && inside(low.y, high.y, self.turn[1])
    }

    /// The path of one chord in pieces: the curve by its knot spans and, behind a trim's last station, the join from its own
    /// end to the next trim's own start. Only there is anything closed by a straight line.
    fn path(&self, face: &FaceRecord, generic: &GenericPrep, loop_index: usize, index: usize) -> Option<Vec<Piece>> {
        let (polygon, chords) = (&generic.loops[loop_index].polygon, &generic.segments[loop_index]);
        let chord = chords[index];
        let ends = [polygon[index], polygon[(index + 1) % polygon.len()]];
        let mut found = nets(&face.loops[loop_index].coedges[chord.coedge_index].pcurve, chord.parameter_start, chord.parameter_end)?;
        if chords.get(index + 1).is_none_or(|next| next.coedge_index != chord.coedge_index) {
            let (last, starts) = (point_of(*found.last()?.last()?), &self.starts[loop_index]);
            let next = starts[(chord.coedge_index + 1) % starts.len()];
            found.push(vec![[last.x, last.y, 1.0], [next.x, next.y, 1.0]]);
        }
        let (count, mut start) = (found.len(), ends[0]);
        let pieces = found.into_iter().enumerate().map(|(i, net)| {
            let end = if i + 1 < count { point_of(net[net.len() - 1]) } else { ends[1] };
            let piece = Piece { net, ends: [start, end], level: 0 };
            start = end;
            piece
        });
        Some(pieces.collect())
    }

    /// How far evaluated points may stand off the exact ones after `level` halvings.
    fn rounding_at(&self, level: u32) -> f64 {
        self.rounding * (1.0 + level as f64)
    }

    /// How far the path of `net` can leave the chord `ends`. A net that is not a number reaches everywhere.
    /// Of that, [`Self::rounding_at`] is rounding, which no halving takes away.
    fn reach(&self, net: &[[f64; 3]], ends: [Vec2; 2], level: u32) -> f64 {
        let far = net.iter().map(|c| distance(point_of(*c), ends).1).fold(0.0, |far: f64, next| if next <= far { far } else { next });
        if far.is_nan() { f64::INFINITY } else { outward(far + self.rounding_at(level)) }
    }

    /// Whether an actual point of the path of `net` is within `tolerance` of `p`: one of its two ends or, where the net is a
    /// straight line, any point of it.
    fn witness(&self, net: &[[f64; 3]], level: u32, p: Vec2, tolerance: f64) -> bool {
        let ends = [point_of(net[0]), point_of(net[net.len() - 1])];
        let within = |place: [Vec2; 2]| outward(distance(p, place).1 + self.rounding_at(level)) <= tolerance;
        if net.len() == 2 { within(ends) } else { ends.iter().any(|end| within([*end, *end])) }
    }

    /// The point against the closed stored trims, or the connected place it stands for: `off` bounds that place's
    /// distance from a segment, so what is proved of `p` holds of all of it.
    fn read(&self, face: &FaceRecord, generic: &GenericPrep, [low, high]: [Vec2; 2], tolerance: f64, off: impl Fn([Vec2; 2]) -> (f64, f64)) -> StoredTrims {
        let (p, one_point) = (middle(low, high), low.x == high.x && low.y == high.y);
        let (mut odd, mut open, mut reads) = (false, false, 0);
        let mut unread = false;
        let mut boundary = false;
        // `true` ends the walk: the answer is known.
        let mut visit = |loop_index: usize, index: usize| -> bool {
            let polygon = &generic.loops[loop_index].polygon;
            let ends = [polygon[index], polygon[(index + 1) % polygon.len()]];
            if off(ends).0 > outward(self.chords[loop_index][index] + tolerance) {
                match crosses(p, ends) {
                    Some(crossed) => odd ^= crossed,
                    None => open = true,
                }
                return false;
            }
            let Some(mut stack) = self.path(face, generic, loop_index, index) else {
                unread = true;
                return true;
            };
            while let Some(piece) = stack.pop() {
                let (from, to) = off(piece.ends);
                let (reach, least) = (self.reach(&piece.net, piece.ends, piece.level), self.rounding_at(piece.level));
                if from > outward(reach + tolerance) {
                    match crosses(p, piece.ends) {
                        Some(crossed) => odd ^= crossed,
                        None => open = true,
                    }
                } else if one_point && self.witness(&piece.net, piece.level, p, tolerance) {
                    boundary = true;
                    return true;
                } else if reach <= 4.0 * least && !(one_point && to + reach <= tolerance)
                    || piece.level >= LEVELS
                    || reads >= READS
                    || !one_point && piece.ends.iter().any(|end| off([*end, *end]).0 <= outward(least + tolerance))
                {
                    // What is left is rounding (and no end of a shorter piece can come within the tolerance), the halving
                    // has run out, or the path itself comes to the box.
                    open = true;
                } else {
                    reads += 1;
                    let [first, second] = halved(&piece.net);
                    let (cut, level) = (point_of(second[0]), piece.level + 1);
                    stack.push(Piece { net: second, ends: [cut, piece.ends[1]], level });
                    stack.push(Piece { net: first, ends: [piece.ends[0], cut], level });
                }
                // Open, and nothing later can be a witness: a box has none, nor a tolerance below the rounding.
                if open && (!one_point || least >= tolerance) {
                    return true;
                }
            }
            false
        };
        let index = (generic.chord_count >= super::CHORD_INDEX_MIN_CHORDS).then(|| super::chord_index(generic)).flatten();
        match index {
            Some(index) => index.visit_near_or_level(low, high, self.largest + tolerance, p, &mut visit),
            None => {
                let _ = self.chords.iter().enumerate().any(|(loop_index, chords)| (0..chords.len()).any(|index| visit(loop_index, index)));
            }
        }
        match (unread, boundary, open, odd) {
            (true, ..) => StoredTrims::Unread,
            (_, true, ..) => StoredTrims::Proved(PolygonClass::Boundary),
            (_, _, true, _) => StoredTrims::Unproved,
            (.., true) => StoredTrims::Proved(PolygonClass::Inside),
            _ => StoredTrims::Proved(PolygonClass::Outside),
        }
    }
}

fn middle(low: Vec2, high: Vec2) -> Vec2 {
    Vec2 { x: (low.x + 0.5 * (high.x - low.x)).clamp(low.x, high.x), y: (low.y + 0.5 * (high.y - low.y)).clamp(low.y, high.y) }
}

fn reaches<'a>(face: &FaceRecord, generic: &'a GenericPrep) -> Option<&'a Reaches> {
    generic.reaches.get_or_init(|| Reaches::new(face, generic).map(Box::new)).as_deref()
}

fn readable(p: Vec2, tolerance: f64) -> bool {
    p.x.abs() <= LARGEST && p.y.abs() <= LARGEST && tolerance >= 0.0 && tolerance <= LARGEST
}

/// The switch's question in the generic lane, by the rules of [`read_stored_trims_over`], near the trims and far from them:
/// where no chord is near, the count stands, and the side of the nearest curve does not overrule it.
pub(super) fn stored_trims(face: &FaceRecord, generic: &GenericPrep, p: Vec2, tolerance: f64) -> StoredTrims {
    match reaches(face, generic).filter(|reaches| reaches.is_parity() && readable(p, tolerance)) {
        Some(reaches) if reaches.in_one_turn([p, p], tolerance) => reaches.read(face, generic, [p, p], tolerance, |ends| distance(p, ends)),
        Some(_) => StoredTrims::Unproved,
        None => StoredTrims::Unread,
    }
}

fn generic_of<'a>(face: &FaceRecord, prepared: &'a PreparedFace) -> Result<&'a GenericPrep, String> {
    timed_lane(&prepared.generic, || super::prepare_generic(face, prepared), |p, ms| {
        p.generic_preps += 1;
        p.generic_ms += ms;
    })
}

/// Where `point` lies against the closed trims of `face` as stored, proved or not said: [`read_stored_trims_over`] of a
/// box that is one point.
#[doc(hidden)]
pub fn read_stored_trims(face: &FaceRecord, point: Vec2, tolerance: f64) -> Result<StoredTrims, String> {
    read_stored_trims_over(face, [point, point], tolerance)
}

/// Where the whole box from its low to its high corner lies against the closed trims of `face` as stored. A PROOF ONLY:
/// it answers near and far alike, asks no nearest curve for its side, reads no switch, and has no older answer behind it.
///
/// `Proved(Inside)` and `Proved(Outside)` hold for EVERY point of the box, each farther than `tolerance` from every trim
/// and every join between trims. `Proved(Boundary)` is said of a single point only: it is within `tolerance` of one.
/// `Unproved`: the box meets a trim, comes nearer than the tolerance, leaves the surface's domain or, on a surface that
/// closes on itself, comes within the tolerance of the seam: the trim it lies on may be stored at the other end. `Unread`:
/// the question is no matter of parity here, as far as this can tell: another lane's face, a sphere, a join as wide as a
/// quarter of the domain (a loop that runs round), a trim that leaves the domain where the surface closes, one that may
/// jump, or one without a bound.
///
/// It says nothing about what [`super::parameter_point_in_face`] answers at the same place.
#[doc(hidden)]
pub fn read_stored_trims_over(face: &FaceRecord, [low, high]: [Vec2; 2], tolerance: f64) -> Result<StoredTrims, String> {
    let other_lane = !matches!(super::containment_lane(face)?, super::ContainmentLane::Generic { .. }) || super::sphere_chart_atlas(face).is_some();
    if other_lane || !readable(low, tolerance) || !readable(high, tolerance) || !(low.x <= high.x && low.y <= high.y) {
        return Ok(StoredTrims::Unread);
    }
    let prepared = prepared_face(face);
    let generic = generic_of(face, &prepared)?;
    let Some(reaches) = reaches(face, generic).filter(|reaches| reaches.is_parity()) else { return Ok(StoredTrims::Unread) };
    if !reaches.in_one_turn([low, high], tolerance) {
        return Ok(StoredTrims::Unproved);
    }
    let at = middle(low, high);
    Ok(reaches.read(face, generic, [low, high], tolerance, |ends| box_distance([low, high], at, ends)))
}

/// How far each trim can stand off the chords the containment lanes sample it at, per loop and coedge, rounded outward:
/// the curve and, behind its last station, the straight join to the next trim. `None` where a trim has no bound.
#[doc(hidden)]
pub fn trim_chord_reaches(face: &FaceRecord) -> Result<Option<Vec<Vec<f64>>>, String> {
    let prepared = prepared_face(face);
    let generic = generic_of(face, &prepared)?;
    let Some(found) = reaches(face, generic) else { return Ok(None) };
    let per_trim = |(record, (chords, reaches)): (&crate::topology::LoopRecord, (&Vec<super::SegmentPrep>, &Vec<f64>))| {
        let mut most = vec![0.0f64; record.coedges.len()];
        for (chord, reach) in chords.iter().zip(reaches) {
            most[chord.coedge_index] = most[chord.coedge_index].max(*reach);
        }
        most
    };
    Ok(Some(face.loops.iter().zip(generic.segments.iter().zip(&found.chords)).map(per_trim).collect()))
}

