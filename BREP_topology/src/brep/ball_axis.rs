//! A ball's carrier turned so that both its poles lie off a face that holds one.
//!
//! A face that goes round a pole of its ball's carrier with no edge there has no closed trim in
//! the carrier's chart: the box about its trims leaves the pole out, and a boolean that meets the
//! face only there is wrong without a word. On an axis whose poles are both off the face the same
//! boundary is one ordinary closed trim. The ball is the same points on any axis, so no edge and
//! no vertex is touched.
//!
//! STEP import has such a search of thirteen directions, 45 degrees apart (`pole_free_axis`). Half
//! a ball with a neck's hole at its rim needs an axis tilted into that hole, between two of them:
//! the round knob of a user's lid. This one looks finely, and is asked where that one finds none.
//!
//! The axis is a choice that saved bodies carry on: the directions, their order and the way two
//! equal ones are told apart must not change.
//!
//! What it returns is a PROPOSAL. That the whole boundary keeps off both poles and the seam is
//! proven ([`boundary_clears`]); on which side of the boundary they lie was read at places along it.
//! Who puts the carrier under a face has that to show: in the new chart, the loops taken with their
//! senses enclose a positive area if poles and seam are off the face, and a negative one if not.

use crate::topology::EdgeRecord;
use crate::{NurbsCurve, Vec3};
use std::f64::consts::{PI, TAU};

/// Least angle between the new axis and the face's boundary, and between the old pole and it.
const CLEARANCE: f64 = 5.0 * PI / 180.0;
/// Least free angle about the new axis for the seam.
const SEAM_ROOM: f64 = 15.0 * PI / 180.0;
/// Readings along one edge.
const SAMPLES: usize = 64;
/// The farthest two neighbouring readings may stand apart, on the unit ball. Under it an axis
/// [`CLEARANCE`] away is passed by less than half a turn, so the winding is read right.
const STEP: f64 = 0.15;
/// The directions are those of a cube's surface, this many steps from its middle to its side.
const CUBE: i32 = 8;
/// How often an edge is halved to prove that it keeps off the poles and the seam.
const HALVINGS: usize = 16;

/// Where the poles and the seam of a ball's carrier go; both are of unit length.
#[derive(Clone, Copy, Debug)]
pub struct BallAxis {
    pub axis: Vec3,
    /// At right angles to `axis`, in the middle of the widest free angle about it.
    pub seam: Vec3,
}

/// The axis for a face of the ball about `centre` whose carrier has its poles along `frame[2]`,
/// bounded by `loops` (each edge with its sense in the loop; the face lies left of them seen from
/// its own outward side, which is away from `centre` where `same_sense`).
///
/// `None`, which leaves the face as it is, unless the boundary goes round the old axis and exactly
/// one old pole is in the face, [`CLEARANCE`] from the boundary; where an edge has no length, or
/// two that follow each other do not meet within `resolution`; and where no axis serves, as for
/// half a ball or more with one round rim. Any doubt is `None` too. That the old pole is in the
/// face, and the new ones are not, is read at places along the boundary and not proven.
pub fn ball_axis_off_face(centre: Vec3, frame: [Vec3; 3], loops: &[Vec<(&EdgeRecord, bool)>], same_sense: bool, resolution: f64) -> Option<BallAxis> {
    if !(resolution > 0.0 && resolution.is_finite()) {
        return None;
    }
    let rims = loops.iter().map(|edges| rim(centre, edges, resolution)).collect::<Option<Vec<_>>>()?;
    if rims.is_empty() {
        return None;
    }
    let old = frame[2].normalized().ok()?;
    if nearness(&rims, old) > CLEARANCE.cos() || !goes_round(&rims, old)? {
        return None;
    }
    if in_face(&rims, old, same_sense)? == in_face(&rims, old.scale(-1.0), same_sense)? {
        return None;
    }
    let mut best: Option<(f64, BallAxis)> = None;
    for axis in directions(frame) {
        let near = nearness(&rims, axis);
        if near > CLEARANCE.cos() || best.is_some_and(|(least, _)| near > least - 1e-9) || goes_round(&rims, axis)? {
            continue;
        }
        // A boundary that does not go round the axis has both its ends on one side.
        let ends = [axis, axis.scale(-1.0)].map(|end| in_face(&rims, end, same_sense));
        if ends != [Some(false); 2] {
            continue;
        }
        if let Some(seam) = seam(&rims, axis) {
            best = Some((near, BallAxis { axis, seam }));
        }
    }
    let (_, found) = best?;
    boundary_clears(centre, found, loops.iter().flatten().map(|(edge, _)| *edge), resolution).then_some(found)
}

/// Whether the whole of every edge, between its ends, is proven to keep more than `bar` off the half
/// plane that holds the new poles and the seam. No loop of such edges can go round the axis.
/// `false` where that is not shown, and for a `bar` that is no length.
pub fn boundary_clears<'a>(centre: Vec3, to: BallAxis, mut edges: impl Iterator<Item = &'a EdgeRecord>, bar: f64) -> bool {
    let finite = [centre, to.axis, to.seam].iter().all(|at| at.length().is_finite());
    if !(finite && bar >= 0.0 && bar.is_finite()) {
        return false;
    }
    edges.all(|edge| {
        // `min` and `max` would take the other end for one that is no number.
        if !(edge.t0.is_finite() && edge.t1.is_finite()) {
            return false;
        }
        let (from, until) = (edge.t0.min(edge.t1), edge.t0.max(edge.t1));
        let mut active = std::borrow::Cow::Borrowed(&edge.curve);
        // What lies past an end goes only where the cut is at that very end; else it is asked too.
        if let Some((kept, _)) = halves(&active, until).filter(|(kept, _)| ends(kept).is_some_and(|[_, high]| high >= until)) {
            active = std::borrow::Cow::Owned(kept);
        }
        if let Some((_, kept)) = halves(&active, from).filter(|(_, kept)| ends(kept).is_some_and(|[low, _]| low <= from)) {
            active = std::borrow::Cow::Owned(kept);
        }
        let whole = ends(&active).is_some_and(|[low, high]| low <= from && until <= high);
        whole && clears(&active, centre, to, bar, HALVINGS)
    })
}

fn ends(curve: &NurbsCurve) -> Option<[f64; 2]> {
    curve.domain().ok()
}

/// `curve` in two at `at`, or at the one knot beside it, which `split` would take for it: the two
/// cover it without a gap. `None` at its ends, and where two knots stand so close beside `at` that
/// `split` would make one of them.
fn halves(curve: &NurbsCurve, at: f64) -> Option<(NurbsCurve, NurbsCurve)> {
    let mut beside = curve.knots.iter().copied().filter(|knot| !((knot - at).abs() > 4.0 * crate::KNOT_IDENTITY_TOL));
    let at = match beside.next() {
        Some(knot) if beside.all(|other| other == knot) => knot,
        Some(_) => return None,
        None => at,
    };
    let (one, two) = curve.split(at).ok()?;
    let ([low, high], [first, middle], [next, last]) = (ends(curve)?, ends(&one)?, ends(&two)?);
    (first <= low && middle == next && last >= high).then_some((one, two))
}

/// A curve of positive weights lies within the hull of its control points: it is off the half plane
/// where they are all to one side of it, or all behind the axis; it is halved until they are.
fn clears(curve: &NurbsCurve, centre: Vec3, to: BallAxis, bar: f64, halvings: usize) -> bool {
    let side = to.axis.cross(to.seam);
    let mut hull = Vec::with_capacity(curve.control_points.len());
    for point in &curve.control_points {
        if !(point.w > 0.0) {
            return false;
        }
        let from = Vec3::new(point.x / point.w, point.y / point.w, point.z / point.w).sub(centre);
        hull.push([from.dot(to.seam), from.dot(side)]);
    }
    if hull.iter().all(|at| at[1] > bar) || hull.iter().all(|at| at[1] < -bar) || hull.iter().all(|at| at[0] < -bar) {
        return true;
    }
    let two = || ends(curve).and_then(|[low, high]| halves(curve, 0.5 * (low + high)));
    halvings > 0 && two().is_some_and(|(one, two)| [one, two].iter().all(|half| clears(half, centre, to, bar, halvings - 1)))
}

/// A closed run of `edges`, each ending where the next begins, as directions from `centre`.
fn rim(centre: Vec3, edges: &[(&EdgeRecord, bool)], resolution: f64) -> Option<Vec<Vec3>> {
    let end = |(edge, forward): (&EdgeRecord, bool), last: bool| edge.curve.evaluate(if forward == last { edge.t1 } else { edge.t0 }).ok();
    let mut points: Vec<Vec3> = Vec::with_capacity(edges.len() * SAMPLES);
    for (k, &(edge, forward)) in edges.iter().enumerate() {
        let next = edges[(k + 1) % edges.len()];
        if edge.degenerate || !(end((edge, forward), true)?.sub(end(next, false)?).length() <= resolution) {
            return None;
        }
        // The edge's end is the next one's start.
        for step in 0..SAMPLES {
            let share = step as f64 / SAMPLES as f64;
            let share = if forward { share } else { 1.0 - share };
            points.push(edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * share).ok()?.sub(centre).normalized().ok()?);
        }
    }
    let close = |k: usize| points[k].sub(points[(k + 1) % points.len()]).length() < STEP;
    (!points.is_empty() && (0..points.len()).all(close)).then_some(points)
}

/// The cosine of the least angle between the line `axis` and the boundary.
fn nearness(rims: &[Vec<Vec3>], axis: Vec3) -> f64 {
    rims.iter().flatten().map(|point| point.dot(axis).abs()).fold(0.0, f64::max)
}

/// Two directions at right angles to `axis` and to each other, right-handed with it.
fn across(axis: Vec3) -> Option<[Vec3; 2]> {
    let x = axis.perpendicular().ok()?;
    Some([x, axis.cross(x)])
}

fn angles(rim: &[Vec3], [x, y]: [Vec3; 2]) -> Vec<f64> {
    rim.iter().map(|point| point.dot(y).atan2(point.dot(x))).collect()
}

/// Whether any loop of the boundary goes round `axis`.
fn goes_round(rims: &[Vec<Vec3>], axis: Vec3) -> Option<bool> {
    let about = across(axis)?;
    Some(rims.iter().any(|rim| {
        let angles = angles(rim, about);
        let turn = |k: usize| {
            let by = angles[(k + 1) % angles.len()] - angles[k];
            by - TAU * (by / TAU).round()
        };
        ((0..angles.len()).map(turn).sum::<f64>() / TAU).round() != 0.0
    }))
}

/// Whether `query` is in the face: the great circle arc from a point just inside the boundary to
/// it crosses the boundary an even number of times. Read from two such points; `None` where they
/// do not agree, or an arc meets the boundary at one of its readings.
fn in_face(rims: &[Vec<Vec3>], query: Vec3, same_sense: bool) -> Option<bool> {
    let from = |rim: &[Vec3], k: usize| -> Option<bool> {
        let (a, b) = (rim[k], rim[(k + 1) % rim.len()]);
        let along = b.sub(a);
        let inward = a.cross(along).scale(if same_sense { 1.0 } else { -1.0 });
        // A fiftieth of the readings' own distance to the face's side of the boundary.
        let start = a.add(along.scale(0.5)).add(inward.scale(0.02)).normalized().ok()?;
        let plane = start.cross(query);
        if plane.length() < 1e-6 {
            return None;
        }
        let mut crossings = 0;
        for rim in rims {
            for k in 0..rim.len() {
                let (a, b) = (rim[k], rim[(k + 1) % rim.len()]);
                let (side_a, side_b) = (plane.dot(a), plane.dot(b));
                if side_a.abs() < 1e-12 || side_b.abs() < 1e-12 {
                    return None;
                }
                if (side_a > 0.0) == (side_b > 0.0) {
                    continue;
                }
                let at = a.scale(side_b.abs()).add(b.scale(side_a.abs()));
                // On the arc itself, not on the rest of its great circle.
                if start.cross(at).dot(plane) > 0.0 && at.cross(query).dot(plane) > 0.0 {
                    crossings += 1;
                }
            }
        }
        Some(crossings % 2 == 0)
    };
    // The middle one of an edge's readings: no corner stands beside it.
    let rim = rims.iter().max_by_key(|rim| rim.len())?;
    let mut read = (0..rim.len()).skip(SAMPLES / 2).step_by(SAMPLES / 4).filter_map(|k| from(rim, k));
    let (first, second) = (read.next()?, read.next()?);
    (first == second).then_some(first)
}

/// The middle of the widest free angle about `axis`, at least [`SEAM_ROOM`] wide.
fn seam(rims: &[Vec<Vec3>], axis: Vec3) -> Option<Vec3> {
    let [x, y] = across(axis)?;
    let mut angles: Vec<f64> = rims.iter().flat_map(|rim| angles(rim, [x, y])).collect();
    angles.sort_by(f64::total_cmp);
    angles.push(angles.first()? + TAU);
    let mut widest = (0.0, 0.0);
    for pair in angles.windows(2) {
        if pair[1] - pair[0] > widest.0 + 1e-9 {
            widest = (pair[1] - pair[0], 0.5 * (pair[0] + pair[1]));
        }
    }
    (widest.0 >= SEAM_ROOM).then(|| x.scale(widest.1.cos()).add(y.scale(widest.1.sin())))
}

/// One of each two opposite directions through the points of a cube's surface, in `frame`.
fn directions(frame: [Vec3; 3]) -> impl Iterator<Item = Vec3> {
    let side = move || -CUBE..=CUBE;
    side().flat_map(move |a| side().flat_map(move |b| side().map(move |c| (a, b, c)))).filter_map(move |(a, b, c)| {
        if (a, b, c) <= (0, 0, 0) || a.abs().max(b.abs()).max(c.abs()) != CUBE {
            return None;
        }
        let [x, y, z] = frame;
        x.scale(f64::from(a)).add(y.scale(f64::from(b))).add(z.scale(f64::from(c))).normalized().ok()
    })
}

