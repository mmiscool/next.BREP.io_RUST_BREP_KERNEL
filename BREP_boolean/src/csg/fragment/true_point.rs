//! `BREP_FRAGMENT_TRUE_TEST_POINT` (default off): a fragment's test point is asked against the
//! curves that bound it, not only against the chords the arrangement drew.
//!
//! The arrangement draws each trim as chords and picks a region's test point inside that polygon.
//! In a region thinner than the chords' sag (the crescent two equal rims leave when one stands a
//! hair beside the other) the point can lie outside the region itself, on the neighbouring one, and
//! the whole fragment is then kept or dropped by its neighbour's answer: a union lost such a crescent
//! and closed the gap by moving a vertex.
//!
//! A region is read again only when its point stands within the chords' own sag of a chord. Its
//! loops are then drawn to `bound`, and only a point that lies OUTSIDE them is replaced, by
//! midpoints of the region's widest inward crossings, each proven inside. Any doubt (a loop that
//! does not close in the chart, no proven point) leaves today's point.
use super::loop_split::signed_area;
use super::loops::point_in_polygon;
use super::sampling::{point_segment_distance, sample_boundary_chain, sample_chain};
use super::*;

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_FRAGMENT_TRUE_TEST_POINT", false)
}

/// The most chords one curve is drawn with.
const MOST_CHORDS: usize = 1 << 14;
/// The inward crossings a replacement is chosen from, spaced round the outer loop.
const CROSSINGS: usize = 96;

type Loops = Vec<Vec<Vec2>>;

/// The loops as polygons; `None` when one does not close in the chart within `join`.
fn drawn(loops: &[FragmentLoop], join: f64, chain: impl Fn(&NurbsCurve) -> Option<Vec<Vec2>>) -> Option<Loops> {
    loops
        .iter()
        .map(|record| {
            let parts = record.coedges.iter().map(|coedge| chain(&coedge.pcurve)).collect::<Option<Vec<_>>>()?;
            let meets = (0..parts.len()).all(|i| match (parts[i].last(), parts[(i + 1) % parts.len()].first()) {
                (Some(end), Some(start)) => end.sub(*start).length() <= join,
                _ => false,
            });
            meets.then(|| parts.iter().flat_map(|part| &part[..part.len() - 1]).copied().collect())
        })
        .collect()
}

fn sides(loops: &Loops) -> impl Iterator<Item = (Vec2, Vec2)> + '_ {
    loops.iter().flat_map(|polygon| (0..polygon.len()).map(move |i| (polygon[i], polygon[(i + 1) % polygon.len()])))
}

fn clearance(loops: &Loops, point: Vec2) -> f64 {
    sides(loops).map(|(a, b)| point_segment_distance(point, a, b)).fold(f64::INFINITY, f64::min)
}

fn inside(loops: &Loops, point: Vec2) -> bool {
    loops.split_first().is_some_and(|(outer, holes)| {
        point_in_polygon(point, outer) && !holes.iter().any(|hole| point_in_polygon(point, hole))
    })
}

/// The largest distance from a coarse chord to its curve.
fn coarse_sag(loops: &[FragmentLoop]) -> Option<f64> {
    let mut worst = 0.0f64;
    for coedge in loops.iter().flat_map(|record| &record.coedges) {
        let points = sample_chain(&coedge.pcurve).ok()?;
        let [start, end] = coedge.pcurve.domain().ok()?;
        let count = points.len().saturating_sub(1);
        if count < 2 {
            continue;
        }
        for index in 0..count {
            for fraction in [0.25, 0.5, 0.75] {
                let at = coedge.pcurve.evaluate(start + (end - start) * (index as f64 + fraction) / count as f64).ok()?;
                worst = worst.max(point_segment_distance(Vec2 { x: at.x, y: at.y }, points[index], points[index + 1]));
            }
        }
    }
    Some(worst)
}

/// Up to three points proven inside `fine`, from its widest inward crossings.
fn proven(fine: &Loops, bound: f64) -> Vec<Vec2> {
    let outer = &fine[0];
    let turn = signed_area(outer).signum();
    let step = (outer.len() / CROSSINGS).max(1);
    let mut found: Vec<(f64, Vec2)> = Vec::new();
    for index in (0..outer.len()).step_by(step) {
        let (a, b) = (outer[index], outer[(index + 1) % outer.len()]);
        let along = b.sub(a);
        let length = along.length();
        if !(length > 0.0) {
            continue;
        }
        let from = a.add(along.scale(0.5));
        let inward = Vec2 { x: -along.y * turn / length, y: along.x * turn / length };
        let reach = sides(fine)
            .filter_map(|(p, q)| {
                let (edge, to) = (q.sub(p), p.sub(from));
                let turn = inward.x * edge.y - inward.y * edge.x;
                if turn == 0.0 {
                    return None;
                }
                let distance = (to.x * edge.y - to.y * edge.x) / turn;
                let share = (to.x * inward.y - to.y * inward.x) / turn;
                (distance > bound && (0.0..=1.0).contains(&share)).then_some(distance)
            })
            .fold(f64::INFINITY, f64::min);
        if reach.is_finite() {
            let point = from.add(inward.scale(0.5 * reach));
            let clear = clearance(fine, point);
            if clear > 2.0 * bound && inside(fine, point) {
                found.push((clear, point));
            }
        }
    }
    found.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut picked: Vec<Vec2> = Vec::new();
    for (clear, point) in found {
        if picked.iter().all(|other| other.sub(point).length() > clear) {
            picked.push(point);
            if picked.len() == 3 {
                break;
            }
        }
    }
    picked
}

/// The points to judge the region by instead of `test`, when `test` lies outside the curves of
/// `loops` (outer first); `None` leaves the arrangement's.
pub(super) fn replacement(loops: &[FragmentLoop], test: Vec2, bound: f64) -> Option<Vec<Vec2>> {
    if !(bound > 0.0 && bound.is_finite()) {
        return None;
    }
    let sag = coarse_sag(loops)?;
    if sag <= bound {
        return None;
    }
    let join = 2.0 * bound;
    let coarse = drawn(loops, join, |curve| sample_chain(curve).ok())?;
    if clearance(&coarse, test) > 2.0 * (sag + bound) {
        return None;
    }
    let fine = drawn(loops, join, |curve| sample_boundary_chain(curve, bound, MOST_CHORDS).ok())?;
    if inside(&fine, test) || clearance(&fine, test) <= 2.0 * bound {
        return None;
    }
    let points = proven(&fine, bound);
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("fragment test point ({:.9},{:.9}) outside its curves: {} proven instead", test.x, test.y, points.len());
    }
    (!points.is_empty()).then_some(points)
}

