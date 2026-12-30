#[path = "face_containment_cutoff.rs"]
mod distance_cutoff;
#[path = "face_containment_by_curve.rs"]
mod by_curve;

#[path = "level_rim.rs"]
mod level_rim;
#[path = "true_torus_band.rs"]
mod true_torus_band;

use distance_cutoff::{PreparedDistanceCutoff, TrimDistanceCutoff};
pub use by_curve::{read_stored_trims, read_stored_trims_over, trim_chord_reaches, StoredTrims};
use crate::curve::interior_knot_count;
use crate::topology::LoopRecord;
pub use super::*;

/// How many chords the containment lanes sample ONE pcurve at:
/// `max(2, (k + 1)(p + 1)·4)`, `k` the pcurve's distinct interior knots (two
/// knots are one when they differ by no more than
/// [`KNOT_DEDUP_EPS`](crate::KNOT_DEDUP_EPS), and a knot that close to an end
/// of the active domain is not interior) and `p` its degree. Knot- and
/// degree-aware, so a spline trim is resolved wherever its shape can bend and a
/// line is two chords.
///
/// Nothing compares the count; it IS the polygon [`parameter_point_in_face`]
/// classifies against. The generic scan, the wrapped-horizon, sphere-cap and
/// covering-rim-strip lanes sample every pcurve at
/// [`trim_station`]`(start, end, i, count)` for `i` in `0..count` (the rim
/// strip `0..=count`), the pcurve's domain being `[start, end]`.
///
/// Published rather than copied: [`crate::loop_self_crossings`] and the
/// soundness detectors test EXACTLY these chords, or the kernel could hold that
/// a loop does not cross itself while classifying points against a polygon
/// that does; and a caller that answers containment questions ahead of the
/// kernel (the sheets' hidden-line pass) must build its polygon from the same
/// stations, or it stops answering as the kernel does.
pub fn trim_sample_count(curve: &NurbsCurve) -> usize {
    2usize.max((interior_knot_count(&curve.knots, curve.degree) + 1) * (curve.degree + 1) * 4)
}

/// The pcurve parameter of trim station `index` of `count` over `[start, end]`:
/// `start + (end − start)·index / count`, evaluated in exactly that order.
///
/// The comparand is bit identity with the stations the lanes sampled: the
/// prepared-face cache, the self-crossing detector and any caller mirroring a
/// lane rely on the same floats. At `index == count` this is NOT `end` to the
/// bit; the generic scan closes a pcurve's last chord at `end` itself.
pub fn trim_station(start: f64, end: f64, index: usize, count: usize) -> f64 {
    start + (end - start) * index as f64 / count as f64
}

/// `BREP_NO_SPHERE_CHART_TRIM`: SET to any value (compared: present in the
/// environment), the sphere-chart lane stops substituting for the generic scan's
/// parity count. `BREP_NO_SPHERE_CHARTS`, which turns every sphere-chart path
/// off, does the same here. Read per query.
pub const NO_SPHERE_CHART_TRIM_SWITCH: &str = "BREP_NO_SPHERE_CHART_TRIM";


/// Whether the wrapped-horizon lane sums each loop's parity over the query's
/// period images: always `true`.
pub fn horizon_cross_frame() -> bool {
    true
}

/// Whether the sphere-chart lane may substitute for the generic scan's parity
/// count: neither `BREP_NO_SPHERE_CHARTS` nor [`NO_SPHERE_CHART_TRIM_SWITCH`]
/// is set. Read on every call.
fn sphere_chart_trim_enabled() -> bool {
    env_read!("BREP_NO_SPHERE_CHARTS").is_none() && !no_sphere_chart_trim_set()
}

/// Whether [`NO_SPHERE_CHART_TRIM_SWITCH`] is set: read on every call (a probe sets it at run
/// time), or once per process under `BREP_SPHERE_CHART_TRIM_READ_ONCE` (default on; `=0` off).
/// The per-call read was 9% of the trim test on the conformance board's typical Boolean cases.
fn no_sphere_chart_trim_set() -> bool {
    if switch!("BREP_SPHERE_CHART_TRIM_READ_ONCE", true) {
        static SET: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        return *SET.get_or_init(|| brep_geometry::env_read::var(NO_SPHERE_CHART_TRIM_SWITCH).is_ok());
    }
    brep_geometry::env_read::var(NO_SPHERE_CHART_TRIM_SWITCH).is_ok()
}

fn point_segment_distance(point: Vec2, start: Vec2, end: Vec2) -> f64 {
    point.distance_to_segment(start, end, 1e-30)
}

pub use crate::polygon::PolygonClass;

pub fn point_in_polygon(point: Vec2, polygon: &[Vec2], tolerance: f64) -> PolygonClass {
    crate::polygon::classify(point, polygon, tolerance, 1e-30)
}

/// The even-odd half of [`point_in_polygon`]: whether a ray from `point`
/// towards +x crosses `polygon` an odd number of times.
fn polygon_parity_inside(point: Vec2, polygon: &[Vec2]) -> bool {
    crate::polygon::parity_inside([point.x, point.y], polygon.len(), |i| [polygon[i].x, polygon[i].y])
}


/// One chord of a trim loop as the generic scan samples it: the loop and
/// coedge it belongs to (the pcurve is looked up on the face at query time —
/// the prepared data is cached across faces and must own nothing borrowed)
/// and the pcurve parameters at its ends.
#[derive(Clone, Copy)]
struct SegmentPrep {
    coedge_index: usize,
    parameter_start: f64,
    parameter_end: f64,
}

/// Doubly-periodic seam-band lane, prepared.
enum SeamBandPrep {
    /// The surface is not closed in both directions: the lane declines.
    NotApplicable,
    /// Every loop is a collapsed puncture: the whole torus is material.
    AlwaysInside,
    /// One seam-crossing loop unwrapped onto the covering plane.
    Merged { polygon: Vec<Vec2>, u_span: f64, v_span: f64 },
    /// Two loops the seam-band analysis reassembled into one polygon.
    Analyzed { polygon: Vec<Vec2> },
    /// The actual lifted pcurves of two complete, separated rims.
    TrueRims(true_torus_band::TrueTorusBand),
    /// Two clean full-wrap rims at constant cross levels.
    Rings { p_is_u: bool, q_lo: f64, q_hi: f64, complement: bool },
    /// None of the shapes above: keep the general path.
    Declined,
}

/// Winding sphere-cap lane, prepared: `None` when the face is not a cap.
struct SphereCapPrep {
    rim: Vec<Vec2>,
    pole_v: f64,
    period: f64,
}

/// Wrapped-horizon lane, prepared: `None` when no loop straddles the seam.
struct HorizonPrep {
    loops: Vec<Vec<Vec2>>,
    u_period: f64,
    /// The least and the greatest u of `loops`.
    reach: [f64; 2],
    /// The loops' chords, indexed the first time a query asks.
    index: std::cell::OnceCell<Option<ChordIndex>>,
}

/// Covering rim-strip lane, prepared: `None` when the face is not a strip.
struct RimStripPrep {
    lower: Vec<Vec2>,
    upper: Vec<Vec2>,
    period: f64,
    /// With [`rim_strip_windows`] on: the loops between the rims, and what a point is
    /// tested against besides. `None` is the lane as it is with the switch off.
    more: Option<RimStripMore>,
}

struct RimStripMore {
    /// Closed loops between the rims, each unwrapped, proven inside the strip and apart
    /// from one another ([`windows_apart`]).
    windows: Vec<Vec<Vec2>>,
    /// The seam edge's two trims, on a wall that has one: `Boundary`, never counted.
    seams: Vec<Vec<Vec2>>,
    /// The surface is closed in v: every sample, and so the query, has its u and v
    /// exchanged.
    swapped: bool,
}

/// Default off. The two-rim lane also takes a face with windows between its rims,
/// and one on a surface closed in v: see [`prepare_covering_rim_strip`].
fn rim_strip_windows() -> bool {
    crate::switch!("BREP_RIM_STRIP_WINDOWS", false)
}

/// The generic scan's samples: per loop the parity polygon, the chord
/// parameters behind it and the per-coedge runs the spherical lane reads.
pub struct GenericPrep {
    pub loops: Vec<LoopSamples>,
    segments: Vec<Vec<SegmentPrep>>,
    /// Every loop's chords, counted.
    chord_count: usize,
    /// The chords indexed ([`ChordIndex`]), built the first time a query asks
    /// for the index; `None` inside when a sample is too large or not finite.
    index: std::cell::OnceCell<Option<ChordIndex>>,
    /// The distance bound uses the same prepared samples as the index.
    distance_cutoff: std::cell::OnceCell<Option<Box<PreparedDistanceCutoff>>>,
    /// How far the stored trims can stand off the chords, prepared the first time it is asked for.
    reaches: std::cell::OnceCell<Option<Box<by_curve::Reaches>>>,
}

/// The fewest chords a lane must carry before a query goes through its
/// [`ChordIndex`] rather than scanning every chord: below it the scan costs
/// about what a descent does. Either answers the same.
const CHORD_INDEX_MIN_CHORDS: usize = 64;

/// Chords per leaf of a [`ChordIndex`].
const CHORD_INDEX_LEAF: usize = 6;

/// The largest coordinate, of a chord end or of a query point, the index is
/// used for. Squares of anything smaller stay finite, so every distance the
/// scan computes is a finite number the index can bound; beyond it the scan
/// answers.
const CHORD_INDEX_MAX_COORDINATE: f64 = 1e100;

/// A node of a [`ChordIndex`]: the exact box (the min and max of the samples,
/// not a computed value) of a run of consecutive chords of one loop, chords
/// `first..last` of loop `loop_index`, chord `i` running from `polygon[i]` to
/// `polygon[(i + 1) % len]`. A leaf reads its chords; an inner node has two
/// children, the runs before and after its middle.
#[derive(Clone, Copy)]
struct ChordNode {
    low: Vec2,
    high: Vec2,
    loop_index: u32,
    first: u32,
    last: u32,
    children: Option<(u32, u32)>,
}

/// A hierarchy of boxes over every chord of a face's generic scan, or of its
/// wrapped-horizon lane's unwrapped loops, so a query reads the chords near it
/// rather than all of them — and gives the scan's answer to the bit.
///
/// Consecutive chords of a trim lie together, so each loop's chords are cut
/// into runs of [`CHORD_INDEX_LEAF`] and the runs paired, and paired again, up
/// to one box per loop: built in one pass over the samples, holding no copy of
/// them. (A median-split tree over the chords of `gear-hex-bore-push`'s face
/// 8307, 557 504 of them, took 200 ms to build — more than the questions it
/// answered saved.)
///
/// The scan asks three things of its chords, and the index asks each of the
/// same chords with the same arithmetic (the wrapped horizon asks the second
/// and third, at each of its period images):
///
/// - the NEAREST chord, `point_segment_distance` to every chord with a strict
///   `<` in loop-then-chord order, so the first minimum is kept. The index
///   keeps the least `(distance, loop, chord)`, which is that chord, and skips a
///   box only when its distance exceeds the best by more than `slack`;
/// - whether any chord is within the tolerance (`Boundary`): exactly when the
///   nearest chord's distance is, both being that same float;
/// - each loop's even-odd count along +x, the test `(a.y > p.y) != (b.y > p.y)`
///   and `crossing > p.x`. A chord that passes the first has one sample above
///   `p.y` and one at or below it, which its box holds exactly, and its
///   crossing is within rounding of its samples' largest `x`; a box is skipped
///   only when its `y` range cannot straddle `p.y` or its largest `x` is short
///   of `p.x` by more than `slack`.
///
/// `slack` is `1e-12` of the largest coordinate in play, some four thousand
/// times the few units in the last place a computed foot or crossing can stray
/// outside its chord's box. Distances and crossings are only COMPARED against
/// boxes with that slack; every value that decides an answer is the scan's own.
struct ChordIndex {
    nodes: Vec<ChordNode>,
    /// One per loop with chords.
    roots: Vec<u32>,
    /// `1e-12 × (1 + the largest |coordinate| of a sample)`.
    slack: f64,
}

/// The closed polygons a [`ChordIndex`] is built over and read against: the
/// generic scan's loops, or the wrapped-horizon lane's unwrapped ones.
trait ChordLoops {
    fn loop_count(&self) -> usize;
    fn polygon(&self, index: usize) -> &[Vec2];
}

impl ChordLoops for [LoopSamples] {
    fn loop_count(&self) -> usize {
        self.len()
    }

    fn polygon(&self, index: usize) -> &[Vec2] {
        &self[index].polygon
    }
}

impl ChordLoops for [Vec<Vec2>] {
    fn loop_count(&self) -> usize {
        self.len()
    }

    fn polygon(&self, index: usize) -> &[Vec2] {
        &self[index]
    }
}

impl ChordIndex {
    /// The index over `loops`, or `None` when a sample is not finite, a
    /// coordinate exceeds [`CHORD_INDEX_MAX_COORDINATE`], a count does not fit
    /// in `u32`, or there is no chord.
    fn build<L: ChordLoops + ?Sized>(loops: &L) -> Option<ChordIndex> {
        let mut nodes: Vec<ChordNode> = Vec::new();
        let mut roots = Vec::new();
        let mut largest: f64 = 0.0;
        for loop_index in 0..loops.loop_count() {
            let polygon = loops.polygon(loop_index);
            let len = polygon.len();
            if len == 0 {
                continue;
            }
            u32::try_from(len).ok()?;
            for sample in polygon {
                if !(sample.x.abs() <= CHORD_INDEX_MAX_COORDINATE && sample.y.abs() <= CHORD_INDEX_MAX_COORDINATE) {
                    return None;
                }
                largest = largest.max(sample.x.abs()).max(sample.y.abs());
            }
            let loop_index = u32::try_from(loop_index).ok()?;
            let mut level: Vec<u32> = Vec::with_capacity(len / CHORD_INDEX_LEAF + 1);
            for first in (0..len).step_by(CHORD_INDEX_LEAF) {
                let last = (first + CHORD_INDEX_LEAF).min(len);
                let (mut low, mut high) = (polygon[first], polygon[first]);
                for index in first..last {
                    let end = polygon[(index + 1) % len];
                    low = Vec2 { x: low.x.min(end.x), y: low.y.min(end.y) };
                    high = Vec2 { x: high.x.max(end.x), y: high.y.max(end.y) };
                    let start = polygon[index];
                    low = Vec2 { x: low.x.min(start.x), y: low.y.min(start.y) };
                    high = Vec2 { x: high.x.max(start.x), y: high.y.max(start.y) };
                }
                level.push(u32::try_from(nodes.len()).ok()?);
                nodes.push(ChordNode {
                    low,
                    high,
                    loop_index,
                    first: first as u32,
                    last: last as u32,
                    children: None,
                });
            }
            while level.len() > 1 {
                let mut next = Vec::with_capacity(level.len() / 2 + 1);
                for pair in level.chunks(2) {
                    let &[left, right] = pair else {
                        next.push(pair[0]);
                        continue;
                    };
                    let (a, b) = (nodes[left as usize], nodes[right as usize]);
                    next.push(u32::try_from(nodes.len()).ok()?);
                    nodes.push(ChordNode {
                        low: Vec2 { x: a.low.x.min(b.low.x), y: a.low.y.min(b.low.y) },
                        high: Vec2 { x: a.high.x.max(b.high.x), y: a.high.y.max(b.high.y) },
                        loop_index,
                        first: a.first,
                        last: b.last,
                        children: Some((left, right)),
                    });
                }
                level = next;
            }
            roots.push(level[0]);
        }
        if roots.is_empty() {
            return None;
        }
        Some(ChordIndex {
            nodes,
            roots,
            slack: 1e-12 * (1.0 + largest),
        })
    }

    /// The slack for a query at `point`: the index's own plus `1e-12` of the
    /// point's largest coordinate.
    fn slack_at(&self, point: Vec2) -> f64 {
        self.slack + 1e-12 * point.x.abs().max(point.y.abs())
    }

    fn box_distance(node: &ChordNode, point: Vec2) -> f64 {
        let dx = (node.low.x - point.x).max(point.x - node.high.x).max(0.0);
        let dy = (node.low.y - point.y).max(point.y - node.high.y).max(0.0);
        (dx * dx + dy * dy).sqrt()
    }

    /// The scan's nearest chord of `loops` to `point` as `(loop, chord,
    /// distance)`: the least distance, and of equal distances the first in
    /// loop-then-chord order.
    fn nearest<L: ChordLoops + ?Sized>(
        &self,
        loops: &L,
        point: Vec2,
        cutoff: Option<&TrimDistanceCutoff<'_>>,
    ) -> Option<(usize, usize, f64)> {
        let slack = self.slack_at(point);
        let mut best: Option<(f64, u32, u32)> = None;
        let mut stack: Vec<(u32, f64)> = Vec::with_capacity(64);
        for &root in &self.roots {
            stack.push((root, Self::box_distance(&self.nodes[root as usize], point)));
        }
        while let Some((node_index, bound)) = stack.pop() {
            if best.is_some_and(|(distance, _, _)| bound > distance + slack + 1e-12 * distance) {
                continue;
            }
            let node = self.nodes[node_index as usize];
            if let Some(cutoff) = cutoff.filter(|cutoff| cutoff.excludes(bound)) {
                cutoff.audit_prune(
                    loops.polygon(node.loop_index as usize),
                    point,
                    node.first as usize,
                    node.last as usize,
                );
                continue;
            }
            match node.children {
                None => {
                    let polygon = loops.polygon(node.loop_index as usize);
                    for index in node.first..node.last {
                        let start = polygon[index as usize];
                        let end = polygon[(index as usize + 1) % polygon.len()];
                        let distance = point_segment_distance(point, start, end);
                        let better = best.is_none_or(|(least, loop_index, chord_index)| {
                            distance < least
                                || (distance == least && (node.loop_index, index) < (loop_index, chord_index))
                        });
                        if better {
                            best = Some((distance, node.loop_index, index));
                        }
                    }
                }
                Some((left, right)) => {
                    let left_bound = Self::box_distance(&self.nodes[left as usize], point);
                    let right_bound = Self::box_distance(&self.nodes[right as usize], point);
                    // The nearer box is read first, so the best tightens early.
                    if left_bound <= right_bound {
                        stack.push((right, right_bound));
                        stack.push((left, left_bound));
                    } else {
                        stack.push((left, left_bound));
                        stack.push((right, right_bound));
                    }
                }
            }
        }
        best.map(|(distance, loop_index, chord_index)| {
            (loop_index as usize, chord_index as usize, distance)
        })
    }

    /// Whether a chord of `loops` lies within `tolerance` of `point`, by
    /// `point_segment_distance`, the scan's own test.
    fn any_within<L: ChordLoops + ?Sized>(&self, loops: &L, point: Vec2, tolerance: f64) -> bool {
        let reach = tolerance + self.slack_at(point) + 1e-12 * tolerance.abs();
        let mut stack: Vec<u32> = self.roots.clone();
        while let Some(node_index) = stack.pop() {
            let node = self.nodes[node_index as usize];
            if Self::box_distance(&node, point) > reach {
                continue;
            }
            match node.children {
                None => {
                    let polygon = loops.polygon(node.loop_index as usize);
                    for index in node.first as usize..node.last as usize {
                        let (start, end) = (polygon[index], polygon[(index + 1) % polygon.len()]);
                        if point_segment_distance(point, start, end) <= tolerance {
                            return true;
                        }
                    }
                }
                Some((left, right)) => {
                    stack.push(right);
                    stack.push(left);
                }
            }
        }
        false
    }

    /// Every chord that may lie within `reach` of the box from `low` to `high`, or that the +x ray from `p` may cross,
    /// until `visit` answers `true`. A chord left out is farther than `reach` from the box and off the ray.
    fn visit_near_or_level(&self, low: Vec2, high: Vec2, reach: f64, p: Vec2, visit: &mut impl FnMut(usize, usize) -> bool) {
        let slack = self.slack_at(low) + self.slack_at(high);
        let near = reach * (1.0 + 1e-9) + slack;
        let mut stack: Vec<u32> = self.roots.clone();
        while let Some(node_index) = stack.pop() {
            let node = self.nodes[node_index as usize];
            let dx = (node.low.x - high.x).max(low.x - node.high.x).max(0.0);
            let dy = (node.low.y - high.y).max(low.y - node.high.y).max(0.0);
            let level = node.low.y <= p.y && node.high.y > p.y && node.high.x + slack >= p.x;
            if !level && dx.max(dy) > near {
                continue;
            }
            match node.children {
                None => {
                    for index in node.first as usize..node.last as usize {
                        if visit(node.loop_index as usize, index) {
                            return;
                        }
                    }
                }
                Some((left, right)) => {
                    stack.push(right);
                    stack.push(left);
                }
            }
        }
    }

    /// Flips `odd[loop]` once for every chord of that loop the +x ray from
    /// `point` crosses, with `point_in_polygon`'s crossing test.
    fn flip_crossings<L: ChordLoops + ?Sized>(&self, loops: &L, point: Vec2, odd: &mut [bool]) {
        let slack = self.slack_at(point);
        let mut stack: Vec<u32> = self.roots.clone();
        while let Some(node_index) = stack.pop() {
            let node = self.nodes[node_index as usize];
            if !(node.low.y <= point.y && node.high.y > point.y) || node.high.x + slack < point.x {
                continue;
            }
            match node.children {
                None => {
                    let polygon = loops.polygon(node.loop_index as usize);
                    for index in node.first as usize..node.last as usize {
                        let a = polygon[index];
                        let b = polygon[(index + 1) % polygon.len()];
                        if crate::polygon::crosses_ray([point.x, point.y], [a.x, a.y], [b.x, b.y]) {
                            let parity = &mut odd[node.loop_index as usize];
                            *parity = !*parity;
                        }
                    }
                }
                Some((left, right)) => {
                    stack.push(right);
                    stack.push(left);
                }
            }
        }
    }
}

/// How a query reads a lane's chords: the generic scan's, or the wrapped
/// horizon's.
#[derive(Clone, Copy, PartialEq, Eq)]
enum ChordScan {
    /// Through the index on a face of [`CHORD_INDEX_MIN_CHORDS`] or more.
    Auto,
    /// Through the index whenever it can be built.
    Indexed,
    /// Every chord.
    Linear,
}

impl ChordScan {
    /// Whether a lane of `chords` chords is read through its index.
    fn indexes(self, chords: usize) -> bool {
        match self {
            ChordScan::Linear => false,
            ChordScan::Indexed => true,
            ChordScan::Auto => chords >= CHORD_INDEX_MIN_CHORDS,
        }
    }
}

/// Whether a query point is one the index is used for
/// ([`CHORD_INDEX_MAX_COORDINATE`]).
fn in_index_range(point: Vec2) -> bool {
    point.x.abs() <= CHORD_INDEX_MAX_COORDINATE && point.y.abs() <= CHORD_INDEX_MAX_COORDINATE
}

/// The generic scan over every chord: `(odd loops, boundary, nearest chord as
/// (loop, chord, distance))`. The reference the index answers as. Each chord's
/// distance is computed once and feeds both the boundary test and the nearest
/// chord; parity is counted only off the boundary, as [`point_in_polygon`]
/// does.
fn linear_scan(
    generic: &GenericPrep,
    point: Vec2,
    tolerance: f64,
    cutoff: Option<&TrimDistanceCutoff<'_>>,
) -> (usize, bool, Option<(usize, usize, f64)>) {
    let mut crossings = 0;
    let mut boundary = false;
    // `(loop index, chord index, distance)` of the nearest chord, scanned in
    // loop order then chord order so a tie resolves as it always has.
    let mut nearest: Option<(usize, usize, f64)> = None;
    for (loop_index, (samples, chords)) in generic.loops.iter().zip(&generic.segments).enumerate() {
        let polygon = &samples.polygon;
        // One distance per chord serves the boundary test and the nearest
        // chord; `chords` holds one entry per polygon sample.
        let mut on_boundary = false;
        let visit = |index| {
            let distance = point_segment_distance(point, polygon[index], polygon[(index + 1) % polygon.len()]);
            if distance <= tolerance {
                on_boundary = true;
            }
            if index < chords.len()
                && nearest
                    .as_ref()
                    .is_none_or(|(_, _, nearest_distance)| distance < *nearest_distance)
            {
                nearest = Some((loop_index, index, distance));
            }
        };
        if let Some(cutoff) = cutoff {
            cutoff.visit_linear(loop_index, polygon, point, visit);
        } else {
            (0..polygon.len()).for_each(visit);
        }
        if on_boundary {
            boundary = true;
        } else if polygon_parity_inside(point, polygon) {
            crossings += 1;
        }
    }
    (crossings, boundary, nearest)
}

/// The face's chord index, built the first time it is asked for.
fn chord_index(generic: &GenericPrep) -> Option<&ChordIndex> {
    let build = || {
        let started = containment_profile_started();
        let built = ChordIndex::build(generic.loops.as_slice());
        let ms = containment_elapsed_ms(started);
        containment_profile(|p| {
            p.index_builds += 1;
            p.index_ms += ms;
        });
        built
    };
    generic.index.get_or_init(build).as_ref()
}

/// The generic scan's `(odd loops, boundary, nearest chord)` for `point`, read
/// as `scan` says. When the index answers, `odd loops` is not counted on a
/// boundary point, where nothing reads it.
fn generic_scan(
    generic: &GenericPrep,
    point: Vec2,
    tolerance: f64,
    scan: ChordScan,
    cutoff: Option<&TrimDistanceCutoff<'_>>,
) -> (usize, bool, Option<(usize, usize, f64)>) {
    if scan.indexes(generic.chord_count) && in_index_range(point) {
        if let Some(index) = chord_index(generic) {
            let loops = generic.loops.as_slice();
            let nearest = index.nearest(loops, point, cutoff);
            let boundary = nearest.is_some_and(|(_, _, distance)| distance <= tolerance);
            let crossings = if boundary {
                0
            } else {
                let mut odd = vec![false; loops.len()];
                index.flip_crossings(loops, point, &mut odd);
                odd.into_iter().filter(|&parity| parity).count()
            };
            return (crossings, boundary, nearest);
        }
    }
    linear_scan(generic, point, tolerance, cutoff)
}

/// Ignore a distant nearest chord only on the containment path that can
/// consume the far-field answer. Explicit scan controls and traces retain
/// the uncapped nearest tuple.
fn containment_scan(
    face: &FaceRecord,
    generic: &GenericPrep,
    point: Vec2,
    tolerance: f64,
    scan: ChordScan,
) -> (usize, bool, Option<(usize, usize, f64)>) {
    use crate::env_read::Mode;
    let mode = crate::mode_switch!("BREP_CONTAINMENT_DISTANCE_CAP", true);
    if mode == Mode::Off || scan != ChordScan::Auto || containment_trace_enabled() {
        return generic_scan(generic, point, tolerance, scan, None);
    }
    let check = mode == Mode::Check;
    let Some(cutoff) = generic.distance_cutoff
        .get_or_init(|| PreparedDistanceCutoff::new(generic).map(Box::new))
        .as_deref()
        .and_then(|prepared| prepared.query(point, tolerance, check))
    else {
        return generic_scan(generic, point, tolerance, scan, None);
    };
    let (crossings, boundary, nearest) = generic_scan(generic, point, tolerance, scan, Some(&cutoff));
    let candidate = (crossings, boundary, cutoff.keep_nearest(nearest));
    if check {
        static REPORTED: std::sync::Once = std::sync::Once::new();
        REPORTED.call_once(|| eprintln!("containment.distance_cap check active"));
        let reference = generic_scan(generic, point, tolerance, scan, None);
        let bits = |nearest: Option<(usize, usize, f64)>| {
            nearest.map(|(loop_index, index, distance)| (loop_index, index, distance.to_bits()))
        };
        if cutoff.observed_bad_prune() || candidate.0 != reference.0 || candidate.1 != reference.1
            || bits(candidate.2) != bits(cutoff.keep_nearest(reference.2))
        {
            eprintln!(
                "containment.distance_cap MISMATCH face={} point={point:?} tolerance={tolerance:?} capped={candidate:?} full={reference:?} bad_prune={}",
                face.id, cutoff.observed_bad_prune(),
            );
        }
        return reference;
    }
    candidate
}

/// Everything [`parameter_point_in_face`] derives from the FACE alone, so a
/// face queried many times — the imprint clip asks once per marched sample,
/// the fragment builder and the classifier's rays once per crossing — samples
/// its trim once. Each lane is prepared the first time a query REACHES it, so
/// an error in a lane's sampling surfaces on exactly the faces and queries it
/// did when the lanes sampled inline.
pub struct PreparedFace {
    seam_band: std::cell::OnceCell<Result<SeamBandPrep, String>>,
    true_seam_band: std::cell::OnceCell<Result<SeamBandPrep, String>>,
    sphere_cap: std::cell::OnceCell<Result<Option<SphereCapPrep>, String>>,
    horizon: std::cell::OnceCell<Result<Option<HorizonPrep>, String>>,
    rim_strip: std::cell::OnceCell<Result<Option<RimStripPrep>, String>>,
    generic: std::cell::OnceCell<Result<GenericPrep, String>>,
    /// The spherical trim lane's region, built from `generic`'s samples.
    sphere_region: std::cell::OnceCell<Result<crate::sphere_chart::SphericalRegion, String>>,
    /// The same region from a reduced boundary, with the margin within which it
    /// may differ from `sphere_region` ([`build_sphere_region_reduced`]); `None`
    /// for a trim too small to reduce.
    sphere_region_reduced: std::cell::OnceCell<Result<Option<(crate::sphere_chart::SphericalRegion, f64)>, String>>,
    /// Each loop's trim samples at [`trim_station`] `0..count` per pcurve, in
    /// coedge order, taken once and shared by the sphere-cap, wrapped-horizon
    /// and generic lanes ([`loop_samples`]); one entry per loop, filled the
    /// first time a lane reaches that loop.
    loop_samples: std::cell::RefCell<Vec<Option<Result<std::rc::Rc<Vec<Vec2>>, String>>>>,
}

impl PreparedFace {
    fn new() -> Self {
        Self {
            seam_band: std::cell::OnceCell::new(),
            true_seam_band: std::cell::OnceCell::new(),
            sphere_cap: std::cell::OnceCell::new(),
            horizon: std::cell::OnceCell::new(),
            rim_strip: std::cell::OnceCell::new(),
            generic: std::cell::OnceCell::new(),
            sphere_region: std::cell::OnceCell::new(),
            sphere_region_reduced: std::cell::OnceCell::new(),
            loop_samples: std::cell::RefCell::new(Vec::new()),
        }
    }
}

/// Loop `loop_index` of `face` sampled as the lanes sample it: every pcurve
/// at [`trim_sample_count`] chords, [`trim_station`] `0..count`, in coedge
/// order. The three lanes that read exactly these samples (the sphere cap,
/// the wrapped horizon, the generic scan) used to each evaluate them again,
/// 2 500 pcurve evaluations per pass on a box-fillet corner patch; the
/// samples are taken the first time any lane reaches the loop and shared
/// from then on, loop by loop, so a loop a lane never reaches (it declined
/// on an earlier loop) is never sampled, and a sampling error surfaces at
/// the loop and the query it did when each lane sampled for itself.
fn loop_samples(prepared: &PreparedFace, face: &FaceRecord, loop_index: usize) -> Result<std::rc::Rc<Vec<Vec2>>, String> {
    if let Some(Some(sampled)) = prepared.loop_samples.borrow().get(loop_index) {
        return sampled.clone();
    }
    let sampled = shared_loop_samples(&face.loops[loop_index]);
    let mut cells = prepared.loop_samples.borrow_mut();
    if cells.len() < face.loops.len() {
        cells.resize(face.loops.len(), None);
    }
    cells[loop_index] = Some(sampled.clone());
    sampled
}

/// Loops this thread sampled most recently, keyed by everything sampling
/// reads: per coedge, in order, the pcurve's degree, knots and control points
/// (each value by its bits, never a NaN). The prepared-face cache is keyed by
/// the whole face, so a face that gained one loop (a cut's new hole) was a
/// miss that sampled every unchanged loop again: a ball cut by 62 dimples one
/// after another re-evaluated every earlier rim at each cut, 7.8% of the run.
/// The samples are a function of the pcurves alone, so serving them from here
/// gives the lanes the same floats.
struct LoopSampleMemo {
    /// `(hash, signature, samples)`, the most recently used first.
    entries: Vec<(u64, Vec<f64>, std::rc::Rc<Vec<Vec2>>)>,
    /// Sum of the entries' sample counts.
    points: usize,
}

/// Most entries [`LOOP_SAMPLE_MEMO`] keeps.
const LOOP_SAMPLE_MEMO_ENTRIES: usize = 256;
/// Most samples [`LOOP_SAMPLE_MEMO`] keeps over all its entries (16 bytes
/// each), past which the least recently used entries go.
const LOOP_SAMPLE_MEMO_POINTS: usize = 1 << 21;

thread_local! {
    static LOOP_SAMPLE_MEMO: std::cell::RefCell<LoopSampleMemo> =
        const { std::cell::RefCell::new(LoopSampleMemo { entries: Vec::new(), points: 0 }) };
}

fn loop_signature_len(record: &LoopRecord) -> usize {
    1 + record.coedges.iter()
        .map(|coedge| {
            let curve = &coedge.pcurve;
            // Degree, knot count and control count each occupy one value.
            3 + curve.knots.len() + 4 * curve.control_points.len()
        })
        .sum::<usize>()
}

/// Walks what [`sample_loop`] reads of `record`, every count before the
/// values it counts, handing each value to `visit` until it returns false.
/// Returns whether every value was visited.
fn walk_loop_signature<F: FnMut(f64) -> bool>(record: &LoopRecord, visit: &mut F) -> bool {
    if !visit(record.coedges.len() as f64) {
        return false;
    }
    for coedge in &record.coedges {
        let curve = &coedge.pcurve;
        if !(visit(curve.degree as f64) && visit(curve.knots.len() as f64)) {
            return false;
        }
        if !(curve.knots.iter().all(|&knot| visit(knot)) && visit(curve.control_points.len() as f64)) {
            return false;
        }
        if !curve.control_points.iter().all(|p| visit(p.x) && visit(p.y) && visit(p.z) && visit(p.w)) {
            return false;
        }
    }
    true
}

/// Every pcurve of `record` at [`trim_sample_count`] chords, [`trim_station`]
/// `0..count`, in coedge order.
fn sample_loop(record: &LoopRecord) -> Result<Vec<Vec2>, String> {
    let mut points: Vec<Vec2> = Vec::new();
    for coedge in &record.coedges {
        let curve = &coedge.pcurve;
        let [start, end] = curve.domain()?;
        let sample_count = trim_sample_count(curve);
        points.reserve(sample_count);
        for index in 0..sample_count {
            let parameter = trim_station(start, end, index, sample_count);
            let evaluated = curve.evaluate(parameter)?;
            points.push(Vec2 {
                x: evaluated.x,
                y: evaluated.y,
            });
        }
    }
    Ok(points)
}

/// [`sample_loop`] of `record`, served from [`LOOP_SAMPLE_MEMO`] when this
/// thread sampled a loop with the same signature to the bit. An error is
/// returned and not kept.
fn shared_loop_samples(record: &LoopRecord) -> Result<std::rc::Rc<Vec<Vec2>>, String> {
    use std::hash::Hasher;
    let mut hasher = rustc_hash::FxHasher::default();
    walk_loop_signature(record, &mut |value: f64| {
        hasher.write_u64(value.to_bits());
        true
    });
    let hash = hasher.finish();
    let found = LOOP_SAMPLE_MEMO.with(|memo| {
        let mut memo = memo.borrow_mut();
        let at = memo.entries.iter().position(|(entry_hash, signature, _)| {
            if *entry_hash != hash {
                return false;
            }
            let mut index = 0;
            let walked = walk_loop_signature(record, &mut |value: f64| {
                let same = signature
                    .get(index)
                    .is_some_and(|stored| stored.to_bits() == value.to_bits() && !value.is_nan());
                index += 1;
                same
            });
            walked && index == signature.len()
        })?;
        let entry = memo.entries.remove(at);
        let samples = entry.2.clone();
        memo.entries.insert(0, entry);
        Some(samples)
    });
    if let Some(samples) = found {
        // Whether sampling succeeds also depends on each pcurve instance's
        // validation, which the key does not hold (an instance validated
        // before its fields changed evaluates content a fresh one rejects).
        // Sampling validates each pcurve first, in coedge order, and every
        // evaluation of content served here succeeded, so validating in the
        // same order returns exactly the error a fresh sampling would.
        for coedge in &record.coedges {
            coedge.pcurve.domain()?;
        }
        containment_profile(|p| p.loop_sample_hits += 1);
        return Ok(samples);
    }
    let samples = std::rc::Rc::new(sample_loop(record)?);
    containment_profile(|p| p.loop_sample_misses += 1);
    if samples.len() > LOOP_SAMPLE_MEMO_POINTS {
        return Ok(samples);
    }
    let signature_len = loop_signature_len(record);
    let mut signature = Vec::with_capacity(signature_len);
    walk_loop_signature(record, &mut |value: f64| {
        signature.push(value);
        true
    });
    debug_assert_eq!(signature.len(), signature_len);
    LOOP_SAMPLE_MEMO.with(|memo| {
        let mut memo = memo.borrow_mut();
        memo.points += samples.len();
        memo.entries.insert(0, (hash, signature, samples.clone()));
        while memo.entries.len() > LOOP_SAMPLE_MEMO_ENTRIES || memo.points > LOOP_SAMPLE_MEMO_POINTS {
            let Some((_, _, dropped)) = memo.entries.pop() else { break };
            memo.points -= dropped.len();
        }
    });
    Ok(samples)
}

/// Per-thread split of what a face's FIRST query pays to prepare it, printed
/// by [`containment_profile_report`] when `BREP_PROFILE` is set (the
/// restriction lane and the interference scan report it beside the
/// classifier's `classify.profile`): how many faces missed the prepared-face
/// cache, how many of each lane's preparations ran and their wall time, the
/// generic scan's chord index builds, and the spherical lane's region builds
/// split into the surface evaluations, the canonicalization and the region's
/// own construction (`from_segments`, its seed included). When the switch is
/// off every counter is one thread-local flag test.
#[derive(Default, Clone, Copy)]
struct ContainmentProfile {
    enabled: bool,
    cache_misses: u64,
    seam_band_preps: u64,
    seam_band_ms: f64,
    sphere_cap_preps: u64,
    sphere_cap_ms: f64,
    horizon_preps: u64,
    horizon_ms: f64,
    rim_strip_preps: u64,
    rim_strip_ms: f64,
    generic_preps: u64,
    generic_ms: f64,
    generic_chords: u64,
    index_builds: u64,
    index_ms: f64,
    region_builds: u64,
    region_evaluate_ms: f64,
    region_canonical_ms: f64,
    region_segments_ms: f64,
    loop_sample_hits: u64,
    loop_sample_misses: u64,
    true_rims_left_open: u64,
    /// `BREP_FACE_COUNT_BY_CURVE`: questions read, those left unproved (they keep the older answer), those proved
    /// on a trim, those proved to another class than the older answer, and those proved where the older answer is an
    /// error. `unread`: questions, near or far, on faces whose trims the proof does not read.
    by_curve_asked: u64,
    by_curve_unproved: u64,
    by_curve_boundary: u64,
    by_curve_moved: u64,
    by_curve_older_failed: u64,
    by_curve_unread: u64,
}

thread_local! {
    static CONTAINMENT_PROFILE: std::cell::Cell<ContainmentProfile> =
        const { std::cell::Cell::new(ContainmentProfile {
            enabled: false, cache_misses: 0, seam_band_preps: 0, seam_band_ms: 0.0,
            sphere_cap_preps: 0, sphere_cap_ms: 0.0, horizon_preps: 0, horizon_ms: 0.0,
            rim_strip_preps: 0, rim_strip_ms: 0.0, generic_preps: 0, generic_ms: 0.0,
            generic_chords: 0, index_builds: 0, index_ms: 0.0, region_builds: 0,
            region_evaluate_ms: 0.0, region_canonical_ms: 0.0, region_segments_ms: 0.0,
            loop_sample_hits: 0, loop_sample_misses: 0, true_rims_left_open: 0,
            by_curve_asked: 0, by_curve_unproved: 0, by_curve_boundary: 0, by_curve_moved: 0,
            by_curve_older_failed: 0, by_curve_unread: 0,
        }) };
}

impl crate::profile::Counters for ContainmentProfile {
    fn armed(&self) -> bool {
        self.enabled
    }
}

fn containment_profile(update: impl FnOnce(&mut ContainmentProfile)) {
    crate::profile::update(&CONTAINMENT_PROFILE, update)
}

fn containment_profile_started() -> Option<web_time::Instant> {
    crate::profile::started(&CONTAINMENT_PROFILE)
}

use crate::profile::elapsed_ms as containment_elapsed_ms;

/// Arm the preparation counters (reset to zero) when `BREP_PROFILE` is set.
pub fn containment_profile_begin() {
    let enabled = crate::profile::profile_enabled();
    CONTAINMENT_PROFILE.with(|cell| {
        cell.set(ContainmentProfile {
            enabled,
            ..ContainmentProfile::default()
        })
    });
}

/// Print the counters gathered since [`containment_profile_begin`] under
/// `label` and disarm them. Silent when profiling is off.
pub fn containment_profile_report(label: &str) {
    let p = CONTAINMENT_PROFILE.with(|cell| cell.get());
    if !p.enabled {
        return;
    }
    profile_line!(
        "containment.profile {label} cache_misses={} seam_band: preps={} ms={:.2} sphere_cap: preps={} ms={:.2} horizon: preps={} ms={:.2} rim_strip: preps={} ms={:.2} generic: preps={} ms={:.2} chords={} index: builds={} ms={:.2} region: builds={} evaluate_ms={:.2} canonical_ms={:.2} segments_ms={:.2} loop_samples: memo_hits={} memo_misses={} true_rims_left_open={} by_curve: asked={} unproved={} boundary={} moved={} older_failed={} unread={}",
        p.cache_misses, p.seam_band_preps, p.seam_band_ms, p.sphere_cap_preps, p.sphere_cap_ms,
        p.horizon_preps, p.horizon_ms, p.rim_strip_preps, p.rim_strip_ms, p.generic_preps,
        p.generic_ms, p.generic_chords, p.index_builds, p.index_ms, p.region_builds,
        p.region_evaluate_ms, p.region_canonical_ms, p.region_segments_ms,
        p.loop_sample_hits, p.loop_sample_misses, p.true_rims_left_open,
        p.by_curve_asked, p.by_curve_unproved, p.by_curve_boundary, p.by_curve_moved,
        p.by_curve_older_failed, p.by_curve_unread,
    );
    CONTAINMENT_PROFILE.with(|cell| cell.set(ContainmentProfile::default()));
}

/// A lane's preparation, timed into the profile's `(count, ms)` pair when it
/// is on.
fn timed_lane<'a, T>(
    cell: &'a std::cell::OnceCell<Result<T, String>>,
    build: impl FnOnce() -> Result<T, String>,
    record: fn(&mut ContainmentProfile, f64),
) -> Result<&'a T, String> {
    lane(cell, || {
        let started = containment_profile_started();
        let built = build();
        let ms = containment_elapsed_ms(started);
        containment_profile(|p| record(p, ms));
        built
    })
}

fn lane<'a, T>(
    cell: &'a std::cell::OnceCell<Result<T, String>>,
    build: impl FnOnce() -> Result<T, String>,
) -> Result<&'a T, String> {
    match cell.get_or_init(build) {
        Ok(value) => Ok(value),
        Err(error) => Err(error.clone()),
    }
}

/// The prepared faces this thread queried most recently, keyed by the EXACT
/// data the lanes read: the face sense, the surface's
/// degrees, knots and control points, and per loop each coedge's edge id,
/// direction, pcurve degree, knots and control points. A hit compares the whole
/// signature, value by value to the bit (and never a NaN); the hash only
/// chooses which entries to compare. It also holds the spherical lane's region
/// (`PreparedFace::sphere_region`, [`build_sphere_region`]). Sampling a
/// 16-coedge sphere trim at 2 600 chords per coedge four times per query was 1.5 s of
/// `anotherBooleanFail`'s imprint clip and most of its fragment selection, for
/// samples that never change between one query and the next.
///
/// The lookup is paid on every query, so it walks the face once against the
/// stored signature and copies nothing: the hash reads the signature's shape
/// and a few values, not all of it. Building, hashing and comparing the whole
/// signature per query was 0.68 ms on `gear-hex-bore-push`'s face 8307 (562
/// pcurves, 36 530 control points), which is all a query there costs once its
/// chords are indexed.
pub struct PreparedFaceCache {
    entries: Vec<(u64, Vec<f64>, std::rc::Rc<PreparedFace>)>,
}

const PREPARED_FACE_CACHE_ENTRIES: usize = 64;

thread_local! {
    static PREPARED_FACES: std::cell::RefCell<PreparedFaceCache> = const {
        std::cell::RefCell::new(PreparedFaceCache {
            entries: Vec::new(),
        })
    };
}

fn coedge_ids(face: &FaceRecord) -> impl Iterator<Item = u64> + '_ {
    face.loops.iter().flat_map(|record| record.coedges.iter().map(|coedge| coedge.edge_id))
}

/// Each coedge's SLOT: the flat index (loops in order, coedges in order) of
/// the first coedge of this face that names the same edge. The prepared face
/// reads an edge id only to see whether one face uses an edge twice (a slit,
/// `build_sphere_region`), which is this pattern and not the id's value; the
/// assembler renumbers every result's edges (`next_edge_id: 1`), so a key on
/// the ids missed for every geometrically unchanged face of a running body
/// (the elephant's fold: 167 misses of 167 uncut probes, 1.47 s of region
/// builds, 2026-11-02). Keying and storing the slot instead
/// serves the same prepared face, whose every lane reads the same pattern.
fn coedge_slot(face: &FaceRecord, index: usize, edge_id: u64) -> usize {
    coedge_ids(face).take(index).position(|earlier| earlier == edge_id).unwrap_or(index)
}

fn coedge_slots(face: &FaceRecord) -> impl Iterator<Item = usize> + '_ {
    coedge_ids(face).enumerate().map(move |(index, id)| coedge_slot(face, index, id))
}

fn face_signature_len(face: &FaceRecord) -> usize {
    let surface = &face.surface;
    let net = surface.control_points.iter().map(|row| 1 + 4 * row.len()).sum::<usize>();
    // Each face coedge also contributes its slot and traversal direction.
    let trims = face.loops.iter()
        .map(|record| loop_signature_len(record) + 2 * record.coedges.len())
        .sum::<usize>();
    7 + surface.knots_u.len() + surface.knots_v.len() + net + trims
}

/// Walks a face's signature — the face's data in a fixed order, every count
/// before the values it counts — handing each value to `visit` until it
/// returns false. Returns whether every value was visited.
fn walk_face_signature<F: FnMut(f64) -> bool>(face: &FaceRecord, visit: &mut F) -> bool {
    let mut flat = 0usize;
    let surface = &face.surface;
    let point = |visit: &mut F, p: &crate::Vec4| visit(p.x) && visit(p.y) && visit(p.z) && visit(p.w);
    if !(visit(if face.same_sense { 1.0 } else { 0.0 })
        && visit(surface.degree_u as f64)
        && visit(surface.degree_v as f64)
        && visit(surface.knots_u.len() as f64))
    {
        return false;
    }
    if !(surface.knots_u.iter().all(|&knot| visit(knot)) && visit(surface.knots_v.len() as f64)) {
        return false;
    }
    if !(surface.knots_v.iter().all(|&knot| visit(knot)) && visit(surface.control_points.len() as f64)) {
        return false;
    }
    for row in &surface.control_points {
        if !(visit(row.len() as f64) && row.iter().all(|p| point(visit, p))) {
            return false;
        }
    }
    if !visit(face.loops.len() as f64) {
        return false;
    }
    for loop_record in &face.loops {
        if !visit(loop_record.coedges.len() as f64) {
            return false;
        }
        for coedge in &loop_record.coedges {
            let curve = &coedge.pcurve;
            let slot = coedge_slot(face, flat, coedge.edge_id);
            flat += 1;
            if !(visit(slot as f64)
                && visit(if coedge.forward { 1.0 } else { 0.0 })
                && visit(curve.degree as f64)
                && visit(curve.knots.len() as f64))
            {
                return false;
            }
            if !(curve.knots.iter().all(|&knot| visit(knot)) && visit(curve.control_points.len() as f64)) {
                return false;
            }
            if !curve.control_points.iter().all(|p| point(visit, p)) {
                return false;
            }
        }
    }
    true
}

/// The cache's hash of a face: its signature's every count, the face's
/// sense, the surface's first and last control point, and each pcurve's
/// first and last knot and control point, each value by its bits. Two faces
/// whose signatures agree to the bit hash the same.
fn face_key_hash(face: &FaceRecord) -> u64 {
    use std::hash::Hasher;
    let mut flat = 0usize;
    let mut hasher = rustc_hash::FxHasher::default();
    let mut write = |value: f64| hasher.write_u64(value.to_bits());
    let surface = &face.surface;
    write(if face.same_sense { 1.0 } else { 0.0 });
    write(surface.degree_u as f64);
    write(surface.degree_v as f64);
    write(surface.knots_u.len() as f64);
    write(surface.knots_v.len() as f64);
    write(surface.control_points.len() as f64);
    let corners = [surface.control_points.first().and_then(|row| row.first()), surface.control_points.last().and_then(|row| row.last())];
    for p in corners.into_iter().flatten() {
        [p.x, p.y, p.z, p.w].into_iter().for_each(&mut write);
    }
    write(face.loops.len() as f64);
    for loop_record in &face.loops {
        write(loop_record.coedges.len() as f64);
        for coedge in &loop_record.coedges {
            let curve = &coedge.pcurve;
            write(coedge_slot(face, flat, coedge.edge_id) as f64);
            flat += 1;
            write(if coedge.forward { 1.0 } else { 0.0 });
            write(curve.degree as f64);
            write(curve.knots.len() as f64);
            write(curve.control_points.len() as f64);
            for knot in [curve.knots.first(), curve.knots.last()].into_iter().flatten() {
                write(*knot);
            }
            for p in [curve.control_points.first(), curve.control_points.last()].into_iter().flatten() {
                [p.x, p.y, p.z, p.w].into_iter().for_each(&mut write);
            }
        }
    }
    hasher.finish()
}

/// Where `face` is in the cache's `entries`, compared exactly.
fn cached_entry(
    entries: &[(u64, Vec<f64>, std::rc::Rc<PreparedFace>)],
    face: &FaceRecord,
    hash: u64,
) -> Option<usize> {
    entries.iter().position(|(entry_hash, signature, _)| {
        if *entry_hash != hash {
            return false;
        }
        let mut at = 0;
        let walked = walk_face_signature(face, &mut |value: f64| {
            let same = signature
                .get(at)
                .is_some_and(|stored| stored.to_bits() == value.to_bits() && !value.is_nan());
            at += 1;
            same
        });
        walked && at == signature.len()
    })
}

/// Empties this thread's prepared-face cache, spherical regions included, and
/// its loop-sample memo. For the boolean's operand-state instrument
/// (`BREP_DEBUG_OPERAND_STATE=tls`) only.
pub fn forget_prepared_faces() {
    PREPARED_FACES.with(|cache| cache.borrow_mut().entries.clear());
    LOOP_SAMPLE_MEMO.with(|memo| {
        let mut memo = memo.borrow_mut();
        memo.entries.clear();
        memo.points = 0;
    });
}


/// `face`'s prepared data if a query on this thread prepared it and it is
/// still cached, without touching the cache: a caller that only wants the
/// lane ([`containment_lane`]) must not push out the faces queries are using.
fn cached_prepared_face(face: &FaceRecord) -> Option<std::rc::Rc<PreparedFace>> {
    PREPARED_FACES.with(|cache| {
        let PreparedFaceCache { entries } = &*cache.borrow();
        let hash = face_key_hash(face);
        cached_entry(entries, face, hash).map(|index| entries[index].2.clone())
    })
}

pub fn prepared_face(face: &FaceRecord) -> std::rc::Rc<PreparedFace> {
    PREPARED_FACES.with(|cache| {
        let PreparedFaceCache { entries } = &mut *cache.borrow_mut();
        let hash = face_key_hash(face);
        if let Some(index) = cached_entry(entries, face, hash) {
            if index != 0 {
                let entry = entries.remove(index);
                entries.insert(0, entry);
            }
            return entries[0].2.clone();
        }
        let signature_len = face_signature_len(face);
        let mut signature = Vec::with_capacity(signature_len);
        walk_face_signature(face, &mut |value: f64| {
            signature.push(value);
            true
        });
        debug_assert_eq!(signature.len(), signature_len);
        let prepared = std::rc::Rc::new(PreparedFace::new());
        entries.insert(0, (hash, signature, prepared.clone()));
        entries.truncate(PREPARED_FACE_CACHE_ENTRIES);
        containment_profile(|p| p.cache_misses += 1);
        prepared
    })
}

/// Point-in-face for a DOUBLY-periodic (torus) seam-band face, whose material
/// region the raw even-odd/tangent test below gets wrong: the constant-level
/// seam rim is a zero-area iso line and the wavy cut's own polygon encloses only
/// the thin strip it bounds, so a point in the band reads Outside (or flips on
/// the fragile nearest-tangent refinement). Reconstruct the band as one simple
/// (u,v) polygon — identical topology to the mass integrator and tessellator —
/// and test the point against it, so all three subsystems agree on the material
/// side. Returns None (keep the general path) for every other face.
const TRUE_TORUS_RIMS_SWITCH: &str = "BREP_TORUS_TRUE_RIMS";

fn prepare_seam_band_with_policy(face: &FaceRecord, true_rims: bool) -> Result<SeamBandPrep, String> {
    if face.surface.closed_directions()? != (true, true) {
        return Ok(SeamBandPrep::NotApplicable);
    }
    let [u0, u1] = face.surface.domain_u()?;
    let [v0, v1] = face.surface.domain_v()?;
    if true_rims {
        if !face.loops.is_empty() && face.loops.iter().all(level_rim::point_loop) {
            return Ok(SeamBandPrep::AlwaysInside);
        }
    } else if crate::topology::doubly_periodic_has_only_collapsed_loops(face)? {
        return Ok(SeamBandPrep::AlwaysInside);
    }
    let u_span = (u1 - u0).abs().max(1e-30);
    let v_span = (v1 - v0).abs().max(1e-30);
    let mut loops_uv: Vec<Vec<[f64; 2]>> = Vec::with_capacity(face.loops.len());
    // Which face loop each retained entry came from: the collapsed punctures
    // dropped below make the two lists disagree, and the merged-band lane needs
    // the ORIGINAL coedges of the loop it is about to unwrap.
    let mut retained: Vec<usize> = Vec::with_capacity(face.loops.len());
    for (loop_index, loop_record) in face.loops.iter().enumerate() {
        if true_rims && level_rim::point_loop(loop_record) {
            continue;
        }
        let points = match sample_legacy_seam_band_rim(loop_record) {
            Ok(points) => points,
            Err(_) if true_rims => return Ok(SeamBandPrep::Declined),
            Err(error) => return Err(error),
        };
        let (mut umin, mut umax, mut vmin, mut vmax) = (
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        );
        for p in &points {
            umin = umin.min(p[0]);
            umax = umax.max(p[0]);
            vmin = vmin.min(p[1]);
            vmax = vmax.max(p[1]);
        }
        // Mirror `mass_properties::biperiodic_band_range`: a torus has no
        // geometric pole, so a VERTEX_LOOP whose whole pcurve trace collapses
        // to one parameter point is a zero-area puncture, not a band boundary.
        //
        // This used to drop the puncture only on faces with MORE than two loops,
        // to leave "ordinary two-loop torus classification" alone. That gate was
        // wrong, and mass integration never had it: one merged seam-carrying band
        // plus one puncture IS a two-loop face, and keeping the puncture put it at
        // `loops_uv.len() == 2`, where the two-loop analyses both decline (a
        // collapsed loop never full-wraps) and the face fell through to the plain
        // even-odd — whose verdict across a seam-wrapped band is the COMPLEMENT.
        // Measured on `anotherBooleanFail`'s imported body: face 280 read its
        // material band as v ∈ [0.125, 0.875] where its puncture-free twin face
        // 166 reads v ∈ [0.875, 1] ∪ [0, 0.125], and a ray crossing there was
        // silently lost, so interior points classified `Out`.
        // A zero-area point removes no material from any face, so drop it
        // wherever it appears; the all-collapsed case (an untrimmed torus written
        // as a sole VERTEX_LOOP) is already answered above, so at least one real
        // loop always survives.
        if !true_rims && (umax - umin) <= 1e-3 * u_span && (vmax - vmin) <= 1e-3 * v_span {
            continue;
        }
        retained.push(loop_index);
        loops_uv.push(points);
    }
    // MERGED SEAM-CARRYING BAND (single loop): `insert_periodic_band_seam_edges`
    // fuses a wrapped band's two rims into ONE loop joined by seam columns, so
    // the two-loop paths below never see it, and the plain even-odd polygon
    // carries a period-magnitude hop at each rim→column junction (a phantom
    // diagonal across the domain) that misclassifies the whole middle zone.
    // Unwrap the loop onto the covering plane (`loop_seam_offsets`, the same
    // fold mass integration and tessellation use), where it IS a simple
    // polygon, and even-odd the query's period images against it. Gated on a
    // genuinely seam-crossing single loop on a doubly-periodic surface; every
    // other face falls through unchanged.
    if loops_uv.len() == 1 {
        let coedges = &face.loops[retained[0]].coedges;
        let offsets = crate::topology::loop_seam_offsets(coedges, true, true, u_span, v_span)?;
        if offsets.iter().any(|o| o[0] != 0.0 || o[1] != 0.0) {
            let mut polygon: Vec<Vec2> = Vec::new();
            for (coedge_index, coedge) in coedges.iter().enumerate() {
                let [d0, d1] = coedge.pcurve.domain()?;
                let samples = 24;
                for k in 0..samples {
                    let t = trim_station(d0, d1, k, samples);
                    let p = coedge.pcurve.evaluate(t)?;
                    polygon.push(Vec2 {
                        x: p.x + offsets[coedge_index][0],
                        y: p.y + offsets[coedge_index][1],
                    });
                }
            }
            return Ok(SeamBandPrep::Merged { polygon, u_span, v_span });
        }
    }
    if loops_uv.len() != 2 {
        return Ok(SeamBandPrep::Declined);
    }
    let domain = [u0, u1, v0, v1];
    let retained = [retained[0], retained[1]];
    let levels = true_rims.then(|| {
        level_rim::certified_levels(face, retained, [u_span, v_span])
    });
    if let Some(levels) = levels {
        for p_is_u in [true, false] {
            if levels[usize::from(p_is_u)].into_iter().all(|level| level) {
                continue;
            }
            if let Some(band) = true_torus_band::TrueTorusBand::prepare(
                face,
                retained,
                Vec2 { x: u0, y: v0 },
                Vec2 { x: u1 - u0, y: v1 - v0 },
                p_is_u,
            ) {
                return Ok(SeamBandPrep::TrueRims(band));
            }
        }
    } else if let Some(band) =
        crate::topology::analyze_doubly_periodic_seam_band(&loops_uv, domain, face.same_sense)
    {
        let polygon = crate::topology::seam_band_uv_polygon(&loops_uv, domain, &band)
            .into_iter()
            .map(|p| Vec2 { x: p[0], y: p[1] })
            .collect();
        return Ok(SeamBandPrep::Analyzed { polygon });
    }
    // TWO clean full-wrap rims are the companion `biperiodic_band_range` case,
    // with or without an extra collapsed puncture. Classify only the cross
    // parameter: the material is either the strip between the rims or its
    // periodic complement. The exact two-loop/full-wrap/constant-cross-level
    // gates below mirror mass integration and tessellation; every other torus
    // face retains the general classifier.
    for p_is_u in [true, false] {
        if levels.is_some_and(|levels| !levels[usize::from(p_is_u)].into_iter().all(|level| level)) {
            continue;
        }
        let (period, q_extent) = if p_is_u {
            (u1 - u0, v_span)
        } else {
            (v1 - v0, u_span)
        };
        if !(period > 0.0) {
            continue;
        }
        let coord = |p: &[f64; 2]| if p_is_u { (p[0], p[1]) } else { (p[1], p[0]) };
        let mut rings = Vec::with_capacity(2);
        for points in &loops_uv {
            let (mut pmin, mut pmax, mut qmin, mut qmax) = (
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
            );
            for p in points {
                let (periodic, cross) = coord(p);
                pmin = pmin.min(periodic);
                pmax = pmax.max(periodic);
                qmin = qmin.min(cross);
                qmax = qmax.max(cross);
            }
            if (pmax - pmin) < 0.6 * period || (qmax - qmin) > 0.05 * q_extent {
                rings.clear();
                break;
            }
            let mut net = 0.0;
            for pair in points.windows(2) {
                let mut delta = coord(&pair[1]).0 - coord(&pair[0]).0;
                if delta > 0.5 * period {
                    delta -= period;
                } else if delta < -0.5 * period {
                    delta += period;
                }
                net += delta;
            }
            let direction = if net > 0.25 * period {
                1
            } else if net < -0.25 * period {
                -1
            } else {
                0
            };
            rings.push((0.5 * (qmin + qmax), direction));
        }
        if rings.len() != 2 {
            continue;
        }
        rings.sort_by(|a, b| a.0.total_cmp(&b.0));
        let [(q_lo, lower_direction), (q_hi, upper_direction)] = rings.as_slice() else {
            unreachable!()
        };
        let separation = *q_hi - *q_lo;
        if true_rims && (separation <= 1e-9 * q_extent || separation >= (1.0 - 1e-9) * q_extent) {
            continue;
        }
        let inconclusive =
            *lower_direction == 0 || *upper_direction == 0 || lower_direction == upper_direction;
        let between_is_ccw_uv = if p_is_u {
            *lower_direction > 0
        } else {
            *lower_direction < 0
        };
        let complement = !inconclusive && between_is_ccw_uv != face.same_sense;
        return Ok(SeamBandPrep::Rings {
            p_is_u,
            q_lo: *q_lo,
            q_hi: *q_hi,
            complement,
        });
    }
    Ok(SeamBandPrep::Declined)
}

fn sample_legacy_seam_band_rim(rim: &LoopRecord) -> Result<Vec<[f64; 2]>, String> {
    let mut points = Vec::new();
    for coedge in &rim.coedges {
        let [start, end] = coedge.pcurve.domain()?;
        let samples = 24;
        for step in 0..=samples {
            let point = coedge.pcurve.evaluate(trim_station(start, end, step, samples))?;
            points.push([point.x, point.y]);
        }
    }
    Ok(points)
}

fn seam_band_point_in_face(
    prepared: &SeamBandPrep,
    point: Vec2,
    tolerance: f64,
) -> Option<PolygonClass> {
    match prepared {
        SeamBandPrep::NotApplicable | SeamBandPrep::Declined => None,
        SeamBandPrep::AlwaysInside => Some(PolygonClass::Inside),
        SeamBandPrep::Merged { polygon, u_span, v_span } => {
            let mut best = PolygonClass::Outside;
            'images: for du in [-1.0, 0.0, 1.0] {
                for dv in [-1.0, 0.0, 1.0] {
                    let image = Vec2 {
                        x: point.x + du * u_span,
                        y: point.y + dv * v_span,
                    };
                    match point_in_polygon(image, polygon, tolerance) {
                        PolygonClass::Boundary => {
                            best = PolygonClass::Boundary;
                            break 'images;
                        }
                        PolygonClass::Inside => best = PolygonClass::Inside,
                        PolygonClass::Outside => {}
                    }
                }
            }
            Some(best)
        }
        SeamBandPrep::Analyzed { polygon } => Some(point_in_polygon(point, polygon, tolerance)),
        SeamBandPrep::TrueRims(band) => band.classify(point, tolerance),
        SeamBandPrep::Rings { p_is_u, q_lo, q_hi, complement } => {
            let q = if *p_is_u { point.y } else { point.x };
            if (q - q_lo).abs() <= tolerance || (q - q_hi).abs() <= tolerance {
                return Some(PolygonClass::Boundary);
            }
            let between = q > *q_lo && q < *q_hi;
            Some(if between != *complement {
                PolygonClass::Inside
            } else {
                PolygonClass::Outside
            })
        }
    }
}

/// Point-in-face for a SINGLY-PERIODIC face with a SEAM-STRADDLING loop: a
/// trim loop crossing the u seam is stored with its samples folded into the
/// domain, so its flat polygon is TORN at the seam and plain even-odd
/// misclassifies near the tear (STEP 00000585-family: face 519's big inner
/// loop straddles the seam and a REAL section sub-segment between two accepted
/// pieces read Outside in `process_curve`'s midpoint gate — trial 174's
/// missing middle segment). Mirror fragment.rs's proven seam-straddling
/// fallback: UNWRAP every loop by accumulating period-folded deltas (a
/// zero-winding loop closes in the covering plane), then even-odd the query at
/// its whole-turn period images across all unwrapped loops. Fires only when the
/// face is closed in exactly u, has >2 loops, and at least one loop straddles
/// the seam (≥1 fold jump); every other face returns None and keeps the plain
/// classifier bit-identically. Loops that WIND the period (net winding ≠ 0)
/// do not close under unwrapping — bail to the plain path rather than guess.
fn prepare_wrapped_horizon(face: &FaceRecord, prepared: &PreparedFace) -> Result<Option<HorizonPrep>, String> {
    if face.surface.closed_directions()? != (true, false) || face.loops.is_empty() {
        return Ok(None);
    }
    // SINGLE/DOUBLE-LOOP straddlers (t91's face 675: ONE loop drawn in-domain
    // that hops the u-seam twice, trimming a sliver strip AT the seam) used
    // to be excluded by a `loops.len() <= 2` gate and fell to the plain
    // even-odd, whose verdict on the hopped polygon is INVERTED (the strip
    // interior read Outside, far azimuths read Inside) — minting bogus
    // far-azimuth section pieces and discarding the real ones. The unwrap +
    // period-image even-odd below is loop-count-agnostic, so the gate now
    // only requires a non-empty loop set; non-straddling loops still bail to
    // the plain path unchanged.
    let [u0, u1] = face.surface.domain_u()?;
    let u_period = u1 - u0;
    if u_period <= 0.0 {
        return Ok(None);
    }
    let debug = brep_geometry::env_read::var("BREP_DEBUG_HORIZON").is_ok();
    let mut loops: Vec<Vec<Vec2>> = Vec::new();
    let mut straddling = false;
    let mut reach = [f64::INFINITY, f64::NEG_INFINITY];
    for loop_index in 0..face.loops.len() {
        let points = loop_samples(prepared, face, loop_index)?;
        if points.len() < 3 {
            continue;
        }
        // Unwrap into the covering plane: place each sample at the previous
        // one plus the period-folded delta. A seam-straddling loop becomes a
        // continuous closed polygon; a WINDING loop does not close — bail.
        let mut unwrapped = Vec::with_capacity(points.len());
        let mut jumps = 0usize;
        let mut cursor = points[0];
        unwrapped.push(cursor);
        for pair in points.windows(2) {
            let mut du = pair[1].x - pair[0].x;
            let folded = du - u_period * (du / u_period).round();
            if (du - folded).abs() > 0.25 * u_period {
                jumps += 1;
            }
            du = folded;
            cursor = Vec2 {
                x: cursor.x + du,
                y: pair[1].y,
            };
            unwrapped.push(cursor);
        }
        let closure = (unwrapped[0].x - unwrapped[unwrapped.len() - 1].x).abs();
        if closure > 0.25 * u_period {
            if debug {
                eprintln!(
                    "horizon: face {} loop winds the period (closure {closure:.3}) — bail",
                    face.id
                );
            }
            return Ok(None); // winding loop: unwrapping cannot close it
        }
        if jumps > 0 {
            straddling = true;
        }
        for point in &unwrapped {
            reach = [reach[0].min(point.x), reach[1].max(point.x)];
        }
        loops.push(unwrapped);
    }
    if !straddling || loops.is_empty() {
        return Ok(None);
    }
    Ok(Some(HorizonPrep {
        loops,
        u_period,
        reach,
        index: std::cell::OnceCell::new(),
    }))
}

/// The most turns a query is counted at; a loop that needs more is refused, for
/// one turn to each side is known to answer it wrongly.
const HORIZON_MOST_TURNS: i64 = 4096;
/// The farthest turn counted. A shift by more is refused: its rounding would
/// come near the tolerances asked, and in the end one turn would be another.
const HORIZON_FARTHEST_TURN: f64 = 8192.0;

/// Whether a loop that winds on past one turn to each side is counted at all
/// its turns. A thread's wall in one face has such a rim (ABC 00009480 face
/// #38, seven turns). Read per query, so the prepared face holds no answer to it.
pub fn horizon_every_turn() -> bool {
    switch!("BREP_HORIZON_EVERY_TURN", false)
}

/// The whole turns, first and last, by which `u` can be shifted and still lie
/// beside or within `tolerance` of a loop whose chords reach over `reach` in u.
/// Any other image counts nothing: a ray along +u from beyond the loop's far
/// side meets no chord, from before its near side it meets the closed loop
/// evenly. First above last: none. `None` past the limits.
pub fn horizon_turns(u: f64, reach: [f64; 2], u_period: f64, tolerance: f64) -> Option<[i64; 2]> {
    // A millionth of a turn covers the rounding of a shift.
    let first = ((reach[0] - tolerance - u) / u_period - 1e-6).ceil();
    let last = ((reach[1] + tolerance - u) / u_period + 1e-6).floor();
    let near = -HORIZON_FARTHEST_TURN..=HORIZON_FARTHEST_TURN;
    // A value that is not a number is in no range.
    if !near.contains(&first) || !near.contains(&last) {
        return None;
    }
    let (first, last) = (first as i64, last as i64);
    (last - first + 1 <= HORIZON_MOST_TURNS).then_some([first, last])
}

fn wrapped_horizon_point_in_face(
    face: &FaceRecord,
    prepared: &HorizonPrep,
    point: Vec2,
    tolerance: f64,
    scan: ChordScan,
) -> Result<PolygonClass, String> {
    let HorizonPrep { loops, u_period, reach, index } = prepared;
    let u_period = *u_period;
    let debug = brep_geometry::env_read::var("BREP_DEBUG_HORIZON").is_ok();
    // Even-odd on the QUOTIENT cylinder: each unwrapped loop is tested at
    // every period image of the query and contributes its own parity. The old
    // combining ("any single image with an odd crossing count ⇒ Inside") is
    // wrong whenever two loops live in DIFFERENT period frames after
    // unwrapping — t181/00000312#p7: face 519's seam-straddling HOLE unwraps
    // to u∈[−0.039, 0.039] while the outer rectangle spans [0, 1], so a query
    // inside the hole at u≈0.986 is contained by the outer loop at shift 0
    // (odd ⇒ Inside) and by the hole at shift −P (odd ⇒ Inside again); the
    // true even count (outer + hole = 2 ⇒ Outside) is never assembled at any
    // single image. Fragment selection then kept a PHANTOM half-hole region
    // whose boundary (half the hole loop + a derived chord) minted same-sense
    // coedges at assembly. Summing per-loop parities across images restores
    // the covering-space even-odd.
    let images = [-u_period, 0.0, u_period].map(|shift| Vec2 {
        x: point.x + shift,
        y: point.y,
    });
    // The turns past those, on a loop that winds on. No allocation without them.
    let mut further: Vec<Vec2> = Vec::new();
    if horizon_every_turn() {
        let [first, last] = horizon_turns(point.x, *reach, u_period, tolerance).ok_or_else(|| {
            format!("face {}: a trim winds on for more than {HORIZON_MOST_TURNS} turns, or a point has no place in it", face.id)
        })?;
        further.extend((first..=last).filter(|turn| !(-1..=1).contains(turn)).map(|turn| Vec2 { x: point.x + turn as f64 * u_period, y: point.y }));
    }
    let images = || images.iter().chain(&further).copied();
    let chords: usize = loops.iter().map(Vec::len).sum();
    let indexed = (scan.indexes(chords) && images().all(in_index_range))
        .then(|| index.get_or_init(|| ChordIndex::build(loops.as_slice())).as_ref())
        .flatten();
    let mut crossings = 0usize;
    if let Some(index) = indexed {
        // The per-loop parities summed over the images, as the scan below
        // sums them: `Boundary` if any image is within the band of any chord,
        // otherwise each loop's crossings flipped across all the images.
        let loops = loops.as_slice();
        if images().any(|image| index.any_within(loops, image, tolerance)) {
            return Ok(PolygonClass::Boundary);
        }
        let mut odd = vec![false; loops.len()];
        for image in images() {
            index.flip_crossings(loops, image, &mut odd);
        }
        crossings = odd.into_iter().filter(|&parity| parity).count();
    } else {
        for polygon in loops {
            let mut image_hits = 0usize;
            for image in images() {
                match point_in_polygon(image, polygon, tolerance) {
                    PolygonClass::Boundary => return Ok(PolygonClass::Boundary),
                    PolygonClass::Inside => image_hits += 1,
                    PolygonClass::Outside => {}
                }
            }
            crossings += image_hits % 2;
        }
    }
    let class = if crossings % 2 == 1 {
        PolygonClass::Inside
    } else {
        PolygonClass::Outside
    };
    if debug {
        eprintln!(
            "horizon: face {} loops={} straddling -> {:?}",
            face.id,
            loops.len(),
            class
        );
    }
    Ok(class)
}


/// Classify a spherical cap represented by a varying full-wrap contact rim and
/// the oppositely wound collapsed rim at one sphere pole.  This is the natural
/// topology when a circle about an oblique axis encloses a pole of the sphere's
/// stored parameter frame.
fn prepare_winding_sphere_cap(face: &FaceRecord, prepared: &PreparedFace) -> Result<Option<SphereCapPrep>, String> {
    if !matches!(
        face.surface.analytic(),
        Some(crate::AnalyticSurface::Sphere { .. })
    ) || face.surface.closed_directions()? != (true, false)
        || face.loops.len() != 2
    {
        return Ok(None);
    }
    let [u0, u1] = face.surface.domain_u()?;
    let [v0, v1] = face.surface.domain_v()?;
    let period = u1 - u0;
    let v_span = v1 - v0;
    if !(period > 0.0 && v_span > 0.0) {
        return Ok(None);
    }
    struct WindingLoop {
        points: Vec<Vec2>,
        winding: f64,
        vmin: f64,
        vmax: f64,
    }
    let mut loops = Vec::with_capacity(2);
    for loop_index in 0..face.loops.len() {
        let points = loop_samples(prepared, face, loop_index)?;
        if points.len() < 2 {
            return Ok(None);
        }
        let first = points[0];
        let mut cursor = first;
        let mut unwrapped = vec![cursor];
        for next in points.iter().skip(1) {
            let du = next.x - cursor.x;
            let folded = du - period * (du / period).round();
            cursor = Vec2 {
                x: cursor.x + folded,
                y: next.y,
            };
            unwrapped.push(cursor);
        }
        let last_raw = *points.last().unwrap();
        let closing_du = first.x - last_raw.x;
        let closing_folded = closing_du - period * (closing_du / period).round();
        let winding = cursor.x + closing_folded - first.x;
        let (mut vmin, mut vmax) = (f64::INFINITY, f64::NEG_INFINITY);
        for p in &unwrapped {
            vmin = vmin.min(p.y);
            vmax = vmax.max(p.y);
        }
        loops.push(WindingLoop {
            points: unwrapped,
            winding,
            vmin,
            vmax,
        });
    }
    if loops
        .iter()
        .any(|loop_data| (loop_data.winding.abs() - period).abs() > 0.05 * period)
        || loops[0].winding * loops[1].winding >= 0.0
    {
        return Ok(None);
    }
    let flat = |loop_data: &WindingLoop| loop_data.vmax - loop_data.vmin <= 1e-6 * v_span;
    let (pole, rim) = match (flat(&loops[0]), flat(&loops[1])) {
        (true, false) => (&loops[0], &loops[1]),
        (false, true) => (&loops[1], &loops[0]),
        _ => return Ok(None),
    };
    let pole_v = 0.5 * (pole.vmin + pole.vmax);
    if (pole_v - v0).abs() > 1e-6 * v_span && (pole_v - v1).abs() > 1e-6 * v_span {
        return Ok(None);
    }
    Ok(Some(SphereCapPrep {
        rim: rim.points.clone(),
        pole_v,
        period,
    }))
}

fn winding_sphere_cap_point_in_face(
    prepared: &SphereCapPrep,
    point: Vec2,
    tolerance: f64,
) -> Option<PolygonClass> {
    let SphereCapPrep { rim, pole_v, period } = prepared;
    let (pole_v, period) = (*pole_v, *period);
    let window_start = rim[0].x.min(rim[rim.len() - 1].x);
    let query_u = window_start + (point.x - window_start).rem_euclid(period);
    let mut crossings = Vec::new();
    for pair in rim.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if (a.x > query_u) != (b.x > query_u) {
            crossings.push(a.y + (query_u - a.x) / (b.x - a.x) * (b.y - a.y));
        }
        for image in [-period, 0.0, period] {
            if point_segment_distance(
                Vec2 {
                    x: point.x + image,
                    y: point.y,
                },
                a,
                b,
            ) <= tolerance
            {
                return Some(PolygonClass::Boundary);
            }
        }
    }
    let rim_v = crossings
        .into_iter()
        .min_by(|a, b| (a - point.y).abs().total_cmp(&(b - point.y).abs()))?;
    let inside = if pole_v < rim_v {
        point.y <= rim_v + tolerance
    } else {
        point.y >= rim_v - tolerance
    };
    Some(if inside {
        PolygonClass::Inside
    } else {
        PolygonClass::Outside
    })
}

/// Point-in-face for a SINGLY-PERIODIC (closed-u) FULL-BAND STRIP whose two
/// full-wrap rim loops are drawn as COVERING-PLANE pcurves running OUT OF the
/// u-domain by up to a whole period (case 08:10-genus face 1513, the 4th seam
/// representation after helmet-unwrapped / band-complement / 675-hops): the
/// raw even-odd sees u-winding loop polygons whose parity is meaningless, so
/// nearly the whole material strip reads Outside, the marched clip crumbles
/// the section curves to sub-mm bits, and the neighbours strand one-use.
///
/// The material region is the strip BETWEEN the two rims: on an open-v
/// surface a 2-loop face whose loops both wrap the full period has no other
/// representable region. The verdict is a sampled per-u hull — each rim is a
/// single periodic polyline v = rim(u) in the covering plane, and the query
/// point is between the rims iff an upward (+v) vertical ray at the query's
/// u (folded modulo the period into each rim's own one-period window) crosses
/// the two rim polylines an odd number of times in total. NO flat-level
/// approximation is used (the rims are scalloped: 1513's upper rim is flat at
/// v=1 on parts of u but dips to v=0.745 elsewhere — a v-between-extremes
/// rule is provably wrong on it).
///
/// STRUCTURAL gates (all must hold; anything else returns None and keeps the
/// previous classification bit-identically):
///   - surface closed in exactly u; exactly 2 loops;
///   - at least one loop's samples run OUT of the u-domain by >1e-3 period
///     (the covering-plane discriminator — in-domain 2-rim bands keep their
///     current path);
///   - each loop's unwrapped net u-travel is exactly ±one period and its v
///     closes (a true full-wrap rim, not a partial arc);
///   - opposite travel directions, disjoint v-hulls, and the material-left
///     winding rule confirming the BETWEEN strip (a complement verdict cannot
///     be represented on an open-v surface — decline, never guess).
///
/// With [`rim_strip_windows`] on, three more shapes are taken, and only when nothing
/// about them is in doubt; every other face keeps its lane:
///   - further loops that close without going round, as windows, if each lies wholly
///     between the levels of the two rims and apart from the others;
///   - a surface closed in v instead (u and v are exchanged throughout);
///   - a wall that keeps its seam edge, if a loop is drawn past the seam or jumps
///     there: its outline is cut at the seam edge into its two rims.
/// For these a rim spans the period to within `1e-6`. A plain wall of two rims whose
/// rims do so is closed in the same way (no sample moves by more than `1e-6`) and asked
/// about each rim's own images; one whose rims do not keeps its answers.
/// Without them such a face falls to
/// the generic scan, where a rim that goes round is closed by a chord straight across
/// the chart and a point is counted against that chord (ABC 00001022 #243: 31 of 36
/// points beside its loops read on the wrong side).
fn prepare_covering_rim_strip(face: &FaceRecord) -> Result<Option<RimStripPrep>, String> {
    let with_windows = rim_strip_windows();
    let swapped = match face.surface.closed_directions()? {
        (true, false) => false,
        (false, true) if with_windows => true,
        _ => return Ok(None),
    };
    if face.loops.is_empty() || (face.loops.len() != 2 && !with_windows) {
        return Ok(None);
    }
    // From here u is the closed direction and v the open one.
    let (domain_u, domain_v) = (face.surface.domain_u()?, face.surface.domain_v()?);
    let ([u0, u1], [v0, v1]) = if swapped { (domain_v, domain_u) } else { (domain_u, domain_v) };
    let period = u1 - u0;
    if !(period > 0.0) {
        return Ok(None);
    }
    let v_span = (v1 - v0).abs().max(1e-30);
    // The chains of coedges to read: each loop whole, but an outline that runs along its
    // own seam edge, there and back a period apart, as the two rims that edge joins.
    let mut chains: Vec<Vec<&crate::CoedgeRecord>> = Vec::with_capacity(face.loops.len() + 1);
    let mut seams: Vec<Vec<Vec2>> = Vec::new();
    for loop_record in &face.loops {
        let coedges = &loop_record.coedges;
        let twice: Vec<usize> = if with_windows {
            (0..coedges.len()).filter(|&i| coedges.iter().filter(|other| other.edge_id == coedges[i].edge_id).count() > 1).collect()
        } else {
            Vec::new()
        };
        let sides = match twice[..] {
            [first, second] if seams.is_empty() && second > first + 1 && second - first + 1 < coedges.len() => {
                seam_sides(&coedges[first], &coedges[second], swapped, period, v_span)?.map(|sides| (first, second, sides))
            }
            _ => None,
        };
        if let Some((first, second, sides)) = sides {
            seams.extend(sides);
            chains.push(coedges[first + 1..second].iter().collect());
            chains.push(coedges[second + 1..].iter().chain(&coedges[..first]).collect());
        } else {
            chains.push(coedges.iter().collect());
        }
    }
    let seamed = !seams.is_empty();
    struct Rim {
        points: Vec<Vec2>,
        vmin: f64,
        vmax: f64,
        ascending: bool,
    }
    let mut rims: Vec<Rim> = Vec::with_capacity(2);
    let mut windows: Vec<Vec<Vec2>> = Vec::new();
    let mut out_of_domain = false;
    let mut across_seam = false;
    let (mut worst_net, mut worst_gap) = (0.0f64, 0.0f64);
    for chain in &chains {
        let mut points: Vec<Vec2> = Vec::new();
        for coedge in chain {
            let curve = &coedge.pcurve;
            let [start, end] = curve.domain()?;
            let sample_count = trim_sample_count(curve);
            for index in 0..=sample_count {
                let parameter = trim_station(start, end, index, sample_count);
                let evaluated = curve.evaluate(parameter)?;
                let (x, y) = if swapped { (evaluated.y, evaluated.x) } else { (evaluated.x, evaluated.y) };
                points.push(Vec2 { x, y });
            }
        }
        if points.len() < 3 {
            return Ok(None);
        }
        // Covering-plane discriminator: this lane exists for loops drawn PAST
        // the domain; everything in-domain keeps the existing classifiers.
        let past = points.iter().any(|p| p.x < u0 - 1e-3 * period || p.x > u1 + 1e-3 * period);
        // Unwrap into the covering plane (period-folded deltas — a no-op for
        // an already-continuous covering-plane representation, and the same
        // fold the horizon lane uses for in-domain seam hops).
        let mut unwrapped: Vec<Vec2> = Vec::with_capacity(points.len());
        let mut cursor = points[0];
        unwrapped.push(cursor);
        let mut jumps = false;
        for pair in points.windows(2) {
            let du = pair[1].x - pair[0].x;
            let folded = du - period * (du / period).round();
            jumps |= (du - folded).abs() > 0.25 * period;
            cursor = Vec2 {
                x: cursor.x + folded,
                y: pair[1].y,
            };
            unwrapped.push(cursor);
        }
        let net = unwrapped[unwrapped.len() - 1].x - unwrapped[0].x;
        let gap = (unwrapped[unwrapped.len() - 1].y - unwrapped[0].y).abs();
        across_seam |= past || jumps;
        if with_windows && net.abs() <= 1e-6 * period && gap <= 1e-6 * v_span {
            windows.push(unwrapped);
            continue;
        }
        out_of_domain |= past;
        if (net.abs() - period).abs() > 2e-2 * period {
            return Ok(None); // not a clean single full wrap
        }
        worst_net = worst_net.max((net.abs() - period).abs());
        worst_gap = worst_gap.max(gap);
        if gap > 1e-3 * v_span {
            return Ok(None); // rim does not close in v
        }
        let (mut vmin, mut vmax) = (f64::INFINITY, f64::NEG_INFINITY);
        for p in &unwrapped {
            vmin = vmin.min(p.y);
            vmax = vmax.max(p.y);
        }
        rims.push(Rim {
            points: unwrapped,
            vmin,
            vmax,
            ascending: net > 0.0,
        });
    }
    // A wall with its seam edge comes here only when the wrapped-horizon lane did not
    // have it, and is taken for the loop that crosses the seam; a wall without one, for
    // the rim drawn past it.
    if rims.len() != 2 || !(out_of_domain || (seamed && across_seam)) {
        return Ok(None);
    }
    // Past the lane's first shapes a rim must go round exactly once, end at the level it
    // began at, and keep between its two ends: one that turns back past an end lies over one place in two periods, and
    // is counted in one of them only.
    let once_round = worst_net <= 1e-6 * period && worst_gap <= 1e-6 * v_span && rims.iter().all(|rim| {
        let (first, last) = (rim.points[0].x, rim.points[rim.points.len() - 1].x);
        rim.points.iter().all(|p| p.x >= first.min(last) - 1e-9 * period && p.x <= first.max(last) + 1e-9 * period)
    });
    if !once_round && (seamed || swapped || !windows.is_empty()) {
        return Ok(None);
    }
    if rims[0].ascending == rims[1].ascending {
        return Ok(None); // rims must traverse opposite u directions
    }
    if once_round && with_windows {
        // The far end is the near one a period on, to the last digit in both directions,
        // so that no query falls between two repeats. Neither moves by more than 1e-6.
        for rim in &mut rims {
            let last = rim.points.len() - 1;
            let (near, far) = if rim.ascending { (0, last) } else { (last, 0) };
            let (from, to) = (rim.points[near].x, rim.points[near].x + period);
            rim.points[far] = Vec2 { x: to, y: rim.points[near].y };
            for point in &mut rim.points {
                point.x = point.x.clamp(from, to);
            }
        }
    }
    let (lower, upper) = if rims[0].vmax <= rims[1].vmin {
        (&rims[0], &rims[1])
    } else if rims[1].vmax <= rims[0].vmin {
        (&rims[1], &rims[0])
    } else {
        return Ok(None); // interleaved v-hulls: not a clean strip
    };
    if upper.vmin - lower.vmax <= 1e-6 * v_span {
        return Ok(None);
    }
    // Material-left rule (same convention as the doubly-periodic band lanes):
    // the between strip is CCW in uv iff the LOWER rim travels +u; that must
    // match the face sense, else the material would be the complement — which
    // an open-v surface cannot represent. Decline rather than guess.
    // Exchanging u and v turns the sense about.
    if lower.ascending != (face.same_sense != swapped) {
        return Ok(None);
    }
    if !windows_apart(&windows, (lower.vmax, upper.vmin), period) {
        return Ok(None);
    }
    Ok(Some(RimStripPrep {
        lower: lower.points.clone(),
        upper: upper.points.clone(),
        period,
        more: (with_windows && once_round).then_some(RimStripMore { windows, seams, swapped }),
    }))
}

/// Two uses of one edge as the two sides of a seam, the closed direction first: the
/// second runs back along the first, moved by one period, the open direction alike.
/// `None` when they do not, at any sample either trim is read at. What is returned is
/// what was compared, so a point is never tested against a side no one looked at.
fn seam_sides(first: &crate::CoedgeRecord, second: &crate::CoedgeRecord, swapped: bool, period: f64, v_span: f64) -> Result<Option<[Vec<Vec2>; 2]>, String> {
    if first.forward == second.forward {
        return Ok(None);
    }
    let counts = [trim_sample_count(&first.pcurve), trim_sample_count(&second.pcurve)];
    let ([a0, a1], [b0, b1]) = (first.pcurve.domain()?, second.pcurve.domain()?);
    let mut sides = [Vec::new(), Vec::new()];
    let mut shift = 0.0;
    // The finer grid last: it is the one kept.
    for count in [counts[0].min(counts[1]), counts[0].max(counts[1])] {
        sides = [Vec::with_capacity(count + 1), Vec::with_capacity(count + 1)];
        for index in 0..=count {
            let there = first.pcurve.evaluate(trim_station(a0, a1, index, count))?;
            let back = second.pcurve.evaluate(trim_station(b0, b1, count - index, count))?;
            let [there, back] = [there, back].map(|p| if swapped { Vec2 { x: p.y, y: p.x } } else { Vec2 { x: p.x, y: p.y } });
            if shift == 0.0 {
                shift = period.copysign(back.x - there.x);
            }
            if (back.x - there.x - shift).abs() > 1e-6 * period || (back.y - there.y).abs() > 1e-6 * v_span {
                return Ok(None);
            }
            sides[0].push(there);
            sides[1].push(back);
        }
    }
    Ok(Some(sides))
}

/// `x` moved by whole periods to the image in `[base, base + period)`.
fn image_from(base: f64, x: f64, period: f64) -> f64 {
    let image = base + (x - base).rem_euclid(period);
    // A point a rounding error short of `base` comes out a whole period on.
    if image < base + period { image } else { base }
}

fn least_x(points: &[Vec2]) -> f64 {
    points.iter().fold(f64::INFINITY, |least, point| least.min(point.x))
}

/// Whether every window lies strictly between the two levels, is narrower than the
/// period, and has a box apart from every other window's, whatever period each is
/// drawn in. Boxes, not outlines: windows that interlock are left to the other lanes.
/// This is said of the sampled polygons, the ones a point is counted against.
fn windows_apart(windows: &[Vec<Vec2>], (above, below): (f64, f64), period: f64) -> bool {
    let boxes: Vec<[f64; 4]> = windows
        .iter()
        .map(|window| {
            window.iter().fold([f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY], |b, p| {
                [b[0].min(p.x), b[1].max(p.x), b[2].min(p.y), b[3].max(p.y)]
            })
        })
        .collect();
    boxes.iter().enumerate().all(|(index, a)| {
        a[2] > above && a[3] < below && a[1] - a[0] < period
            && boxes[..index].iter().all(|b| {
                // The other's image that starts within a period after this one's start.
                let start = image_from(a[0], b[0], period);
                a[3] < b[2] || b[3] < a[2] || (start > a[1] && start + (b[1] - b[0]) < a[0] + period)
            })
    })
}

fn covering_rim_strip_point_in_face(
    prepared: &RimStripPrep,
    point: Vec2,
    tolerance: f64,
) -> Option<PolygonClass> {
    let RimStripPrep { lower, upper, period, more } = prepared;
    let period = *period;
    let point = if more.as_ref().is_some_and(|more| more.swapped) { Vec2 { x: point.y, y: point.x } } else { point };
    // Boundary: proximity to a loop's polyline at the query's period images; with the
    // switch on, at the images about that loop, in whatever period it is drawn.
    let near = |line: &[Vec2], about: f64| {
        [-period, 0.0, period].iter().any(|shift| {
            let image = Vec2 { x: about + shift, y: point.y };
            line.windows(2).any(|pair| point_segment_distance(image, pair[0], pair[1]) <= tolerance)
        })
    };
    for rim in [lower, upper] {
        let about = if more.is_some() { image_from(least_x(rim), point.x, period) } else { point.x };
        if near(rim, about) {
            return Some(PolygonClass::Boundary);
        }
    }
    if let Some(more) = more {
        for line in more.windows.iter().chain(&more.seams) {
            if near(line, image_from(least_x(line), point.x, period)) {
                return Some(PolygonClass::Boundary);
            }
        }
    }
    // Sampled per-u hull: fold the query into each rim's own one-period
    // window and count upward-ray crossings; odd total = between the rims.
    let mut crossings = 0usize;
    for rim in [lower, upper] {
        let window_base = rim[0].x.min(rim[rim.len() - 1].x);
        let x = if more.is_some() { image_from(window_base, point.x, period) } else { window_base + (point.x - window_base).rem_euclid(period) };
        for pair in rim.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            if (a.x > x) != (b.x > x) {
                let v_cross = a.y + (x - a.x) / (b.x - a.x) * (b.y - a.y);
                if v_cross > point.y {
                    crossings += 1;
                }
            }
        }
    }
    // A window, narrower than the period, takes away what it encloses at the one image
    // of the query that can lie in it.
    for window in more.iter().flat_map(|more| &more.windows) {
        let image = Vec2 { x: image_from(least_x(window), point.x, period), y: point.y };
        crossings += usize::from(polygon_parity_inside(image, window));
    }
    Some(if crossings % 2 == 1 {
        PolygonClass::Inside
    } else {
        PolygonClass::Outside
    })
}

/// The generic scan's trim samples: every pcurve at `(interior knots + 1) ×
/// (degree + 1) × 4` chords, the closed polygon per loop, and the chord
/// parameters behind every polygon edge.
pub fn prepare_generic(face: &FaceRecord, prepared: &PreparedFace) -> Result<GenericPrep, String> {
    let mut flat = 0usize;
    let mut loops: Vec<LoopSamples> = Vec::with_capacity(face.loops.len());
    let mut segments: Vec<Vec<SegmentPrep>> = Vec::with_capacity(face.loops.len());
    let mut chord_count = 0;
    for (loop_index, loop_record) in face.loops.iter().enumerate() {
        let polygon = loop_samples(prepared, face, loop_index)?;
        let mut chords = Vec::with_capacity(polygon.len());
        let mut coedges = Vec::with_capacity(loop_record.coedges.len());
        let mut first = 0;
        for (coedge_index, coedge) in loop_record.coedges.iter().enumerate() {
            let curve = &coedge.pcurve;
            let [start, end] = curve.domain()?;
            let sample_count = trim_sample_count(curve);
            for index in 0..sample_count {
                let parameter = trim_station(start, end, index, sample_count);
                let parameter_end = if index + 1 < sample_count {
                    trim_station(start, end, index + 1, sample_count)
                } else {
                    end
                };
                chords.push(SegmentPrep {
                    coedge_index,
                    parameter_start: parameter,
                    parameter_end,
                });
            }
            coedges.push((coedge_slot(face, flat, coedge.edge_id) as u64, first, sample_count));
            flat += 1;
            first += sample_count;
        }
        debug_assert_eq!(first, polygon.len());
        chord_count += chords.len();
        loops.push(LoopSamples { polygon, coedges });
        segments.push(chords);
    }
    containment_profile(|p| p.generic_chords += chord_count as u64);
    Ok(GenericPrep {
        loops,
        segments,
        chord_count,
        index: std::cell::OnceCell::new(),
        distance_cutoff: std::cell::OnceCell::new(),
        reaches: std::cell::OnceCell::new(),
    })
}

/// One trim loop as [`parameter_point_in_face`] already sampled it: the closed
/// polygon it counts parity against, plus `(edge slot, first sample, sample count)`
/// per coedge in loop order (`coedge_slots`), which is all the spherical lane needs to drop a slit
/// and to rebuild the boundary as SEGMENTS rather than as one ring.
pub struct LoopSamples {
    polygon: std::rc::Rc<Vec<Vec2>>,
    coedges: Vec<(u64, usize, usize)>,
}

/// Point-in-face for a SPHERICAL carrier, decided on the ball itself instead of
/// in its polar parameter domain — but ONLY in the far field, where the generic
/// path has nothing better than a parity count.
///
/// The generic classifier below does not really answer by parity.  Whenever the
/// query has a nearest trim segment whose foot is interior to that pcurve, it
/// answers by which SIDE of that curve the point is on, which is locally exact
/// and is what the imprint and the fragment builder are tuned against.  Parity is
/// its fallback for points further from every trim segment than that segment is
/// long — and parity is exactly what the polar domain breaks: a loop enclosing a
/// pole does not enclose it in `uv` (it wraps the domain instead), and a region
/// straddling the seam is not one polygon there at all.  Three separate special
/// cases in this file exist because of that.
///
/// So this lane engages on the complement of the refinement's condition: it
/// replaces the parity count and nothing else.  Material is the intersection of
/// the regions to the LEFT of each trim loop, and the side a point falls on is
/// the sign of the signed solid angle that loop subtends there — a question with
/// no parameter domain in it, so pole and seam need no mention.  A collapsed pole
/// loop has no area and a seam is traversed once each way; both cancel exactly.
///
/// [`crate::sphere_chart::SphericalRegion`] is the same classifier the chart
/// tessellation uses, so the trim query and the mesh cannot disagree about where
/// the material is.
fn sphere_chart_point_in_face(
    face: &FaceRecord,
    point: Vec2,
    prepared: &PreparedFace,
    sampled: &[LoopSamples],
) -> Result<Option<PolygonClass>, String> {
    let Some(atlas) = sphere_chart_atlas(face) else {
        return Ok(None);
    };
    let reduced = lane(&prepared.sphere_region_reduced, || build_sphere_region_reduced(face, &atlas, sampled))?;
    if let Some((region, margin)) = reduced {
        if !region.is_whole_sphere() && region.is_decidable() {
            let probe = face.surface.evaluate(point.x, point.y)?;
            if region.clear_of_boundary(atlas.centre, probe, *margin) {
                return Ok(Some(if region.contains(atlas.centre, probe) {
                    PolygonClass::Inside
                } else {
                    PolygonClass::Outside
                }));
            }
        }
    }
    let region = lane(&prepared.sphere_region, || build_sphere_region(face, &atlas, sampled))?;
    if region.is_whole_sphere() {
        return Ok(Some(PolygonClass::Inside));
    }
    if !region.is_decidable() {
        // No seed: decline to the generic path rather than answer Inside for
        // the whole ball.
        return Ok(None);
    }
    let probe = face.surface.evaluate(point.x, point.y)?;
    Ok(Some(if region.contains(atlas.centre, probe) {
        PolygonClass::Inside
    } else {
        PolygonClass::Outside
    }))
}

/// Trims with fewer samples than this build only the full region.
const REDUCED_REGION_SAMPLES: usize = 4096;

/// [`build_sphere_region`] from a reduced boundary, and the margin (radians on the
/// unit sphere) within which its answer may differ from the full region's.
///
/// The trim samples come from each pcurve's knots, not from the curve: a dimple's
/// rim on a ball, an exact circle, carries a fitted pcurve of 270 to 880 control
/// points and so 4 000 to 14 000 samples, and brep-bench boolean/golf-ball's ball
/// face after 54 cuts had 540 000, which every cut's imprint rebuilt the region
/// from (0.55 s a build, 50 of the case's 85 s). Each coedge's samples are kept
/// at a stride `k` counted from both of its ends (sample `i` stays when
/// `min(i, n - 1 - i)` is a multiple of `k`), so a coedge and its reverse keep the
/// same samples whatever their rounding; `k` is the largest of 32, 16, 8, 4, 2
/// whose dropped samples all lie within a tenth of the coedge's median chord
/// angle of the kept arcs, MEASURED. The regions differ only within the largest
/// such deviation of the kept arcs (plus the 1e-9 canonicalization of both), so a
/// point farther than twice it from every kept arc is material in one exactly
/// when it is in the other (`SphericalRegion::clear_of_boundary`); any other
/// point is read on the full region, built then.
pub fn build_sphere_region_reduced(
    face: &FaceRecord,
    atlas: &crate::sphere_chart::SphereAtlas,
    sampled: &[LoopSamples],
) -> Result<Option<(crate::sphere_chart::SphericalRegion, f64)>, String> {
    let total: usize = sampled.iter().map(|samples| samples.polygon.len()).sum();
    if total < REDUCED_REGION_SAMPLES {
        return Ok(None);
    }
    let mut uses: std::collections::HashMap<u64, usize> = std::collections::HashMap::new();
    for slot in coedge_slots(face) {
        *uses.entry(slot as u64).or_insert(0) += 1;
    }
    let outward_face_normal = face.same_sense == atlas.parameterization_is_outward(&face.surface)?;
    // A coedge's reduction is served from [`SPHERE_REDUCTIONS`]: on a ball
    // cut again and again (a golf ball's dimples) each cut changes the face,
    // and its first query rebuilt the reduced region from every rim's
    // samples; with the memo each cut reduces its one new rim.
    let carrier = Some({
        let mut lane = crate::mass_properties::TwoLane::new();
        crate::mass_properties::hash_surface(&mut lane, &face.surface);
        lane.finish()
    });
    let mut points: Vec<Vec3> = Vec::new();
    let mut spans: Vec<(usize, usize)> = Vec::new();
    let mut deviation = 0.0f64;
    for samples in sampled {
        let count = samples.polygon.len();
        if count < 2 {
            continue;
        }
        for &(edge_id, first, span) in &samples.coedges {
            if span == 0 || uses.get(&edge_id).copied().unwrap_or(0) >= 2 {
                continue;
            }
            let key = carrier.map(|carrier| {
                let mut lane = crate::mass_properties::TwoLane::new();
                lane.u64(carrier[0]);
                lane.u64(carrier[1]);
                lane.usize(span);
                for offset in 0..=span {
                    let uv = samples.polygon[(first + offset) % count];
                    lane.f64(uv.x);
                    lane.f64(uv.y);
                }
                lane.finish()
            });
            if let Some(served) = key.and_then(|key| SPHERE_REDUCTIONS.with(|memo| memo.borrow().get(&key).cloned())) {
                let Some((kept, kept_deviation)) = served else {
                    return Ok(None);
                };
                deviation = deviation.max(kept_deviation);
                let start = points.len();
                points.extend(kept.iter().copied());
                spans.push((start, points.len()));
                continue;
            }
            let reduced = reduce_sphere_coedge(face, atlas, &samples.polygon, first, span)?;
            if let Some(key) = key {
                SPHERE_REDUCTIONS.with(|memo| {
                    let mut memo = memo.borrow_mut();
                    if memo.len() >= SPHERE_REDUCTION_ENTRIES {
                        memo.clear();
                    }
                    memo.insert(key, reduced.clone());
                });
            }
            let Some((kept, kept_deviation)) = reduced else {
                return Ok(None);
            };
            deviation = deviation.max(kept_deviation);
            let start = points.len();
            points.extend(kept.iter().copied());
            spans.push((start, points.len()));
        }
    }
    if 2 * points.len() > total {
        return Ok(None);
    }
    crate::sphere_chart::canonicalize_points(&mut points, 1e-9);
    let mut boundary: Vec<(Vec3, Vec3)> = Vec::new();
    for (first, last) in spans {
        for index in first..last.saturating_sub(1) {
            boundary.push((points[index], points[index + 1]));
        }
    }
    let region = crate::sphere_chart::SphericalRegion::from_segments(atlas.centre, &boundary, outward_face_normal);
    let rounding = 4e-9 / atlas.radius.max(f64::MIN_POSITIVE);
    Ok(Some((region, 2.0 * deviation + rounding)))
}

/// One coedge's reduced boundary for [`build_sphere_region_reduced`]: its
/// samples `polygon[first..=first + span]` (cyclically) on the ball, kept at the
/// largest stride whose dropped samples lie within a tenth of the median chord
/// angle of the kept arcs, and that largest deviation; None when a sample is at
/// the centre. A function of the carrier and those samples alone.
fn reduce_sphere_coedge(
    face: &FaceRecord,
    atlas: &crate::sphere_chart::SphereAtlas,
    polygon: &[Vec2],
    first: usize,
    span: usize,
) -> Result<Option<(std::rc::Rc<Vec<Vec3>>, f64)>, String> {
    use crate::sphere_chart::{arc_distance, arc_normal};
    let count = polygon.len();
    let mut along: Vec<Vec3> = Vec::with_capacity(span + 1);
    for offset in 0..=span {
        let uv = polygon[(first + offset) % count];
        along.push(face.surface.evaluate(uv.x, uv.y)?);
    }
    let Ok(units) = along.iter().map(|p| p.sub(atlas.centre).normalized()).collect::<Result<Vec<_>, _>>() else {
        return Ok(None);
    };
    let last = along.len() - 1;
    let mut chords: Vec<f64> = units.windows(2).map(|pair| pair[0].sub(pair[1]).length()).collect();
    chords.sort_by(f64::total_cmp);
    let target = 0.1 * chords[chords.len() / 2];
    let mut kept: Vec<usize> = (0..=last).collect();
    let mut kept_deviation = 0.0f64;
    for stride in [32usize, 16, 8, 4, 2] {
        if last < 2 * stride {
            continue;
        }
        let indices: Vec<usize> = (0..=last).filter(|&i| i.min(last - i) % stride == 0).collect();
        let mut worst = 0.0f64;
        for pair in indices.windows(2) {
            let (a, b) = (units[pair[0]], units[pair[1]]);
            let normal = arc_normal(a, b);
            for j in pair[0] + 1..pair[1] {
                worst = worst.max(arc_distance(a, b, normal, units[j]));
            }
        }
        if worst <= target {
            kept = indices;
            kept_deviation = worst;
            break;
        }
    }
    Ok(Some((std::rc::Rc::new(kept.iter().map(|&i| along[i]).collect()), kept_deviation)))
}

/// Bound on [`SPHERE_REDUCTIONS`]; the memo is emptied when it is reached.
const SPHERE_REDUCTION_ENTRIES: usize = 4096;

thread_local! {
    /// [`reduce_sphere_coedge`]'s result per coedge, keyed by the carrier's
    /// identity (`hash_surface`, which fixes the atlas) and the bits of the
    /// coedge's samples, everything the reduction reads.
    pub static SPHERE_REDUCTIONS: std::cell::RefCell<std::collections::HashMap<[u64; 2], Option<(std::rc::Rc<Vec<Vec3>>, f64)>>> =
        std::cell::RefCell::new(std::collections::HashMap::new());
}

/// The spherical region [`sphere_chart_point_in_face`] reads `face` against,
/// built ONCE per prepared face.
///
/// A region depends on the face's sphere, its orientation and its trim samples
/// — never on the query point — but the trim query is called once PER POINT
/// from the innermost loops of the imprint, the fragment builder and the
/// classifier's ray casts, and building one costs a surface evaluation per
/// boundary sample, a 27-cell canonicalization pass, two hash maps and a seed
/// search that can run two dozen crossing counts. Rebuilding that per query is
/// the whole cost of this lane; the query itself is one crossing count.
///
/// It lives on the [`PreparedFace`], whose cache key already holds everything
/// the region is built from. It used to have a four-entry cache of its own, and
/// a ray cast visits every face its segment's box touches in the same order
/// every time: a ball cut into seven faces by a helical tube (the 2026-09-26
/// coil fillet report) cycled that cache and missed on every query, 20-35 ms a
/// trim test, and the fillet's interference check ran 147 s instead of 30.
fn build_sphere_region(
    face: &FaceRecord,
    atlas: &crate::sphere_chart::SphereAtlas,
    sampled: &[LoopSamples],
) -> Result<crate::sphere_chart::SphericalRegion, String> {
    // An edge used TWICE by one face is a slit — the parametric seam of a ball
    // the trim never cut. It bounds no material, so it is left out of the region
    // rather than cancelled numerically afterwards.
    let mut uses: std::collections::HashMap<u64, usize> = std::collections::HashMap::new();
    for slot in coedge_slots(face) {
        *uses.entry(slot as u64).or_insert(0) += 1;
    }
    // Boundary SEGMENTS, not one polyline per loop.
    //
    // A ball drilled through carries BOTH rims in a single loop, joined by the
    // seam traversed once each way — a keyhole. Concatenating that loop's
    // surviving coedges and closing the ring would bridge rim to rim with two
    // chords that are not reverses of each other, and the winding of that figure
    // is not the winding of the two rims: on a through-drilled ball it comes out
    // exactly inverted. Handing the classifier the segments themselves lets it
    // cancel the seam and recover the two real rims.
    //
    // The samples are the CALLER's, taken once for its own parity count and its
    // own nearest-segment scan. Sampling the pcurves again here doubled the cost
    // of every query on a spherical face, and the caller only reaches this lane
    // when it would otherwise answer by parity — so that second pass was paid on
    // nearly every query and used on almost none of them.
    //
    // They are sampled in each coedge's own traversal direction, which is the
    // direction its pcurve is parameterized in: `forward` selects which end of
    // the EDGE's samples a traversal starts from, it does not reverse the
    // pcurve. A loop walked backwards puts the material on the wrong side of
    // every boundary.
    // The material-left convention is stated against the FACE normal, which the
    // generic path encodes as `(cross > 0) == same_sense` in uv: material is left
    // of the boundary seen from `same_sense ? Su x Sv : -(Su x Sv)`.
    let outward_face_normal =
        face.same_sense == atlas.parameterization_is_outward(&face.surface)?;
    let evaluate_started = containment_profile_started();
    let mut points: Vec<Vec3> = Vec::new();
    let mut spans: Vec<(usize, usize)> = Vec::new();
    for samples in sampled {
        let count = samples.polygon.len();
        if count < 2 {
            continue;
        }
        for &(edge_id, first, span) in &samples.coedges {
            if span == 0 || uses.get(&edge_id).copied().unwrap_or(0) >= 2 {
                continue;
            }
            // `span + 1` points: the coedge's own samples plus the first
            // sample of the next coedge, which is this one's END point. The
            // loop is closed, so the last coedge wraps back to `polygon[0]`.
            let start = points.len();
            for offset in 0..=span {
                let uv = samples.polygon[(first + offset) % count];
                points.push(face.surface.evaluate(uv.x, uv.y)?);
            }
            spans.push((start, points.len()));
        }
    }
    // One canonicalization over ALL the face's points: a vertex named by
    // two coedges is evaluated twice and the two answers agree only to
    // rounding, which the exact-reverse cancellation and the loop walk
    // both need collapsed.
    let evaluate_ms = containment_elapsed_ms(evaluate_started);
    let canonical_started = containment_profile_started();
    crate::sphere_chart::canonicalize_points(&mut points, 1e-9);
    let canonical_ms = containment_elapsed_ms(canonical_started);
    let segments_started = containment_profile_started();
    let mut boundary: Vec<(Vec3, Vec3)> = Vec::new();
    for (first, last) in spans {
        for index in first..last.saturating_sub(1) {
            boundary.push((points[index], points[index + 1]));
        }
    }
    let region = crate::sphere_chart::SphericalRegion::from_segments(
        atlas.centre,
        &boundary,
        outward_face_normal,
    );
    let segments_ms = containment_elapsed_ms(segments_started);
    containment_profile(|p| {
        p.region_builds += 1;
        p.region_evaluate_ms += evaluate_ms;
        p.region_canonical_ms += canonical_ms;
        p.region_segments_ms += segments_ms;
    });
    Ok(region)
}



/// The sphere the sphere-chart lane reads a face on: an analytic sphere, with
/// the lane's switches on ([`sphere_chart_trim_enabled`]).
pub fn sphere_chart_atlas(face: &FaceRecord) -> Option<crate::sphere_chart::SphereAtlas> {
    if !sphere_chart_trim_enabled() {
        return None;
    }
    crate::sphere_chart::SphereAtlas::of_surface(&face.surface)
}

/// Whether `BREP_DEBUG_CONTAINMENT` is set, read once.  `parameter_point_in_face`
/// runs per ray-face intersection inside every boolean, so the cost when the
/// trace is off must be one `OnceLock` read, not an environment lookup per exit.
fn containment_trace_enabled() -> bool {
    debug_flag!("BREP_DEBUG_CONTAINMENT")
}

/// Name the lane that answered, under `BREP_DEBUG_CONTAINMENT`.  This function
/// has seven exits and which one fired is the first thing any investigation of a
/// wrong containment verdict needs; reconstructing it from the outside means
/// re-deriving each lane's gate by hand.
fn trace_lane(face: &FaceRecord, point: Vec2, lane: &str, class: PolygonClass) {
    if containment_trace_enabled() {
        eprintln!(
            "containment face={} uv=({:.8},{:.8}) lane={lane} -> {class:?}",
            face.id, point.x, point.y
        );
    }
}

/// Count a point the exact torus rims left open, and under `BREP_DEBUG_TORUS_RIMS` (or `BREP_DEBUG_CONTAINMENT`)
/// say who answered it, with every digit, so that its side can be checked elsewhere.
fn note_true_rims_left_open(face: &FaceRecord, point: Vec2, tolerance: f64, answer: &Result<Option<PolygonClass>, String>) {
    containment_profile(|p| p.true_rims_left_open += 1);
    if debug_flag!("BREP_DEBUG_TORUS_RIMS") || containment_trace_enabled() {
        let answer = match answer {
            Ok(Some(class)) => format!("today's band answered {class:?}"),
            Ok(None) => "no band answer".into(),
            Err(error) => format!("today's band failed ({error})"),
        };
        eprintln!("true rim unresolved, {answer}: face={} uv=({}, {}) tolerance={tolerance}", face.id, point.x, point.y);
    }
}

/// A lane [`parameter_point_in_face`] answers in, with what it prepared.
enum Lane<'a> {
    SeamBand(&'a SeamBandPrep),
    SphereCap(&'a SphereCapPrep),
    Horizon(&'a HorizonPrep),
    RimStrip(&'a RimStripPrep),
    Generic,
}

/// The first lane at dispatch position `from` or later that is prepared to
/// answer `face`, and its position: 0 the seam band, 1 the sphere cap, 2 the
/// wrapped horizon, 3 the covering rim strip, 4 the generic scan. Each lane is
/// prepared (and its preparation's error surfaces) only when the walk reaches
/// it. [`parameter_point_in_face`] walks on from the next position when a lane
/// declines a query; [`containment_lane`] reports where the walk starts, so the
/// two cannot disagree about which lane a face is in.
fn lane_from<'a>(
    face: &FaceRecord,
    prepared: &'a PreparedFace,
    from: usize,
) -> Result<(usize, Lane<'a>), String> {
    if from == 0 {
        let true_rims = !matches!(prepared.seam_band.get(), Some(Ok(SeamBandPrep::NotApplicable)))
            && switch!(TRUE_TORUS_RIMS_SWITCH, false);
        if true_rims {
            let band = seam_band(face, prepared, true)?;
            if !matches!(band, SeamBandPrep::NotApplicable | SeamBandPrep::Declined) {
                return Ok((0, Lane::SeamBand(band)));
            }
        }
        // A face the exact rims cannot be proven on keeps the reading it has without the switch: the generic scan
        // has no rule for a loop that winds the chart.
        let band = seam_band(face, prepared, false)?;
        if !matches!(band, SeamBandPrep::NotApplicable | SeamBandPrep::Declined) {
            return Ok((0, Lane::SeamBand(band)));
        }
    }
    if from <= 1 {
        if let Some(cap) = timed_lane(&prepared.sphere_cap, || prepare_winding_sphere_cap(face, prepared), |p, ms| {
            p.sphere_cap_preps += 1;
            p.sphere_cap_ms += ms;
        })? {
            return Ok((1, Lane::SphereCap(cap)));
        }
    }
    if from <= 2 {
        if let Some(horizon) = timed_lane(&prepared.horizon, || prepare_wrapped_horizon(face, prepared), |p, ms| {
            p.horizon_preps += 1;
            p.horizon_ms += ms;
        })? {
            return Ok((2, Lane::Horizon(horizon)));
        }
    }
    if from <= 3 {
        if let Some(strip) = timed_lane(&prepared.rim_strip, || prepare_covering_rim_strip(face), |p, ms| {
            p.rim_strip_preps += 1;
            p.rim_strip_ms += ms;
        })? {
            return Ok((3, Lane::RimStrip(strip)));
        }
    }
    Ok((4, Lane::Generic))
}

fn seam_band<'a>(face: &FaceRecord, prepared: &'a PreparedFace, true_rims: bool) -> Result<&'a SeamBandPrep, String> {
    let slot = if true_rims { &prepared.true_seam_band } else { &prepared.seam_band };
    timed_lane(slot, || prepare_seam_band_with_policy(face, true_rims), |p, ms| {
        p.seam_band_preps += 1;
        p.seam_band_ms += ms;
    })
}

/// Which lane of [`parameter_point_in_face`] a face's questions go to, read off
/// the face alone — the kernel's own lane selection, through the same prepared
/// data the query uses, for a caller that answers some containment questions
/// ahead of the kernel and must know which rule the kernel applies.
///
/// The lanes are tried in this order, and a face is in the first whose gates it
/// passes (each comparand is in the carrier's parameters unless stated):
///
/// 1. [`SeamBand`](ContainmentLane::SeamBand): `closed_directions() == (true, true)`, and
///    the seam-band preparation reads the face — every loop a collapsed
///    puncture (its trace within `1e-3` of the domain span in u and in v), one
///    seam-crossing loop unwrapped, two
///    loops the seam-band analysis reassembles, or two clean full-wrap rims (a
///    periodic extent of at least `0.6` period and a cross extent of at most
///    `0.05` of the cross span each).
/// 2. [`SphereCap`](ContainmentLane::SphereCap): an analytic sphere closed in exactly u
///    with two loops, each winding one period to within `0.05` period and the
///    two opposite, one flat (a v extent within `1e-6` of the v span) at a pole
///    (within `1e-6` of the v span of a v end).
/// 3. [`WrappedHorizon`](ContainmentLane::WrappedHorizon): closed in exactly u, at least
///    one loop, some loop of three or more samples
///    stepping over the seam (a sample-to-sample u step more than a quarter
///    period from its period-folded value), and no loop winding the period (its
///    unwrapped first and last samples more than a quarter period apart).
/// 4. [`CoveringRimStrip`](ContainmentLane::CoveringRimStrip): closed in exactly u, two
///    loops, a sample beyond the u domain by
///    more than `1e-3` period, each loop travelling one period to within `2e-2`
///    period and closing in v to within `1e-3` of the v span, opposite
///    directions, v hulls apart by more than `1e-6` of the v span, and the lower
///    rim travelling +u exactly when the face is `same_sense`. With
///    `BREP_RIM_STRIP_WINDOWS` on, also closed in exactly v (u and v exchanged), with
///    further loops as windows between the rims, and a wall that keeps its seam edge
///    when a loop crosses the seam.
/// 5. [`Generic`](ContainmentLane::Generic): everything else.
///
/// Sampling is [`trim_sample_count`] chords per pcurve at [`trim_station`]
/// (the seam band: 24). `Err` is the error the face's first query would
/// return.
///
/// It reads the prepared data of a face a query has prepared, and otherwise
/// prepares what the walk reaches on the side, leaving the thread's
/// prepared-face cache as it was: asked for every face of a part, it would
/// otherwise push out the faces the queries are using.
pub fn containment_lane(face: &FaceRecord) -> Result<ContainmentLane, String> {
    let prepared = cached_prepared_face(face).unwrap_or_else(|| std::rc::Rc::new(PreparedFace::new()));
    Ok(match lane_from(face, &prepared, 0)?.1 {
        Lane::SeamBand(_) => ContainmentLane::SeamBand,
        Lane::SphereCap(_) => ContainmentLane::SphereCap,
        Lane::Horizon(horizon) => ContainmentLane::WrappedHorizon {
            loops: horizon.loops.clone(),
            u_period: horizon.u_period,
            every_turn: horizon_every_turn().then_some(horizon.reach),
            cross_frame: horizon_cross_frame(),
        },
        Lane::RimStrip(_) => ContainmentLane::CoveringRimStrip,
        Lane::Generic => ContainmentLane::Generic {
            sphere_chart: sphere_chart_atlas(face).is_some(),
        },
    })
}

/// The lane [`containment_lane`] finds a face in.
#[derive(Clone, Debug)]
pub enum ContainmentLane {
    /// The doubly-periodic seam-band lane: answers every point of the face.
    SeamBand,
    /// The winding sphere-cap lane: answers every point within the query's
    /// tolerance of a chord of the rim or whose u meets one; any other point
    /// goes on to the lanes after it.
    SphereCap,
    /// The wrapped-horizon lane: answers every point. Within the query's
    /// tolerance of a chord of `loops` at `u − u_period`, `u`, `u + u_period`, or
    /// with `every_turn` also at the further turns of [`horizon_turns`] (`Err` past
    /// its limit), it is `Boundary`; otherwise each loop's even-odd count
    /// (crossings of +u, half-open in v) at those images summed mod 2, odd being
    /// `Inside`.
    /// `cross_frame` is always `true`.
    WrappedHorizon {
        /// Each loop's samples, unwrapped sample to sample across the seam:
        /// the lane's own polygons, closed from last sample to first.
        loops: Vec<Vec<Vec2>>,
        u_period: f64,
        /// Where a loop that winds on is counted at all its turns: the least and
        /// the greatest u of `loops`.
        every_turn: Option<[f64; 2]>,
        cross_frame: bool,
    },
    /// The covering-rim-strip lane: answers every point.
    CoveringRimStrip,
    /// The generic scan: `Boundary` within the tolerance of a chord; otherwise
    /// the side of the nearest pcurve where the nearest chord's foot lands
    /// inside it and the point is no farther from that chord than the chord is
    /// long; otherwise the even-odd count over every loop — for which, with
    /// `sphere_chart`, the sphere-chart lane substitutes where it can decide.
    Generic {
        /// An analytic sphere with the sphere-chart trim lane on
        /// ([`NO_SPHERE_CHART_TRIM_SWITCH`]), read when this was called.
        sphere_chart: bool,
    },
}

pub fn parameter_point_in_face(
    face: &FaceRecord,
    point: Vec2,
    tolerance: f64,
) -> Result<PolygonClass, String> {
    point_in_face_scanned(face, point, tolerance, ChordScan::Auto)
}

/// [`parameter_point_in_face`] with the generic scan and the wrapped-horizon
/// lane read through their chord index (`indexed`, on a face of any size) or
/// over every chord. The two give the same answer on every point; this exists
/// so a test can show it.
#[doc(hidden)]
pub fn parameter_point_in_face_scan(
    face: &FaceRecord,
    point: Vec2,
    tolerance: f64,
    indexed: bool,
) -> Result<PolygonClass, String> {
    let scan = if indexed {
        ChordScan::Indexed
    } else {
        ChordScan::Linear
    };
    point_in_face_scanned(face, point, tolerance, scan)
}

/// [`parameter_point_in_face`] on the face's [`prepared_face`] record, taken
/// once by a caller that tests many points on one face: the same answer
/// without the per-call content hash of the face (on a body whose trims carry
/// thousands of controls, the hash was most of a test's cost).
pub fn parameter_point_in_face_prepared(
    face: &FaceRecord,
    prepared: &PreparedFace,
    point: Vec2,
    tolerance: f64,
) -> Result<PolygonClass, String> {
    let _wall = crate::wall_profile::Scope::enter(crate::wall_profile::CLASSIFY);
    point_in_prepared_face(face, prepared, point, tolerance, ChordScan::Auto)
}

fn point_in_face_scanned(
    face: &FaceRecord,
    point: Vec2,
    tolerance: f64,
    scan: ChordScan,
) -> Result<PolygonClass, String> {
    let _wall = crate::wall_profile::Scope::enter(crate::wall_profile::CLASSIFY);
    let prepared = prepared_face(face);
    point_in_prepared_face(face, &prepared, point, tolerance, scan)
}

fn point_in_prepared_face(
    face: &FaceRecord,
    prepared: &PreparedFace,
    point: Vec2,
    tolerance: f64,
    scan: ChordScan,
) -> Result<PolygonClass, String> {
    let mut from = 0;
    loop {
        let (position, lane) = lane_from(face, prepared, from)?;
        let answer = match lane {
            Lane::SeamBand(band) => match (band, seam_band_point_in_face(band, point, tolerance)) {
                (SeamBandPrep::TrueRims(_), Some(class)) => Some(("seam_band (true rims)", class)),
                // A point the exact rims leave open is answered as without the switch.
                (SeamBandPrep::TrueRims(_), None) => {
                    let answer = seam_band(face, prepared, false).map(|band| seam_band_point_in_face(band, point, tolerance));
                    note_true_rims_left_open(face, point, tolerance, &answer);
                    answer?.map(|class| ("seam_band (point left open)", class))
                }
                (_, answer) => answer.map(|class| ("seam_band", class)),
            },
            Lane::SphereCap(cap) => winding_sphere_cap_point_in_face(cap, point, tolerance)
                .map(|class| ("winding_sphere_cap", class)),
            Lane::Horizon(horizon) => Some(("wrapped_horizon", wrapped_horizon_point_in_face(face, horizon, point, tolerance, scan)?)),
            Lane::RimStrip(strip) => covering_rim_strip_point_in_face(strip, point, tolerance)
                .map(|class| ("covering_rim_strip", class)),
            Lane::Generic => break,
        };
        if let Some((name, class)) = answer {
            trace_lane(face, point, name, class);
            return Ok(class);
        }
        from = position + 1;
    }
    let generic = timed_lane(&prepared.generic, || prepare_generic(face, prepared), |p, ms| {
        p.generic_preps += 1;
        p.generic_ms += ms;
    })?;
    // The sphere's own lane answers on the ball: a pole is not a matter of parity.
    if by_curve::enabled() && sphere_chart_atlas(face).is_none() {
        let read = by_curve::stored_trims(face, generic, point, tolerance);
        let proved = match read {
            StoredTrims::Proved(class) => Some(class),
            StoredTrims::Unproved | StoredTrims::Unread => None,
        };
        if containment_profile_started().is_some() {
            // The older answer is asked for the counters alone: its error is counted, never returned for the proof's.
            let older = proved.map(|_| generic_point_in_face(face, prepared, generic, point, tolerance, scan));
            containment_profile(|p| match (read, proved, older) {
                (StoredTrims::Unread, ..) => p.by_curve_unread += 1,
                (_, Some(class), Some(older)) => {
                    p.by_curve_asked += 1;
                    p.by_curve_boundary += u64::from(class == PolygonClass::Boundary);
                    p.by_curve_older_failed += u64::from(older.is_err());
                    p.by_curve_moved += u64::from(older.is_ok_and(|older| older != class));
                }
                _ => {
                    p.by_curve_asked += 1;
                    p.by_curve_unproved += 1;
                }
            });
        }
        if let Some(class) = proved {
            trace_lane(face, point, "stored trims", class);
            return Ok(class);
        }
    }
    generic_point_in_face(face, prepared, generic, point, tolerance, scan)
}

/// The generic lane: the parity of the crossings with the chords, overruled by the side of the curve under the nearest
/// chord where the point is no farther from it than the chord is long. With `BREP_FACE_COUNT_BY_CURVE` on it is asked
/// only for what [`by_curve`] did not prove: there this answer carries no claim.
fn generic_point_in_face(
    face: &FaceRecord,
    prepared: &PreparedFace,
    generic: &GenericPrep,
    point: Vec2,
    tolerance: f64,
    scan: ChordScan,
) -> Result<PolygonClass, String> {
    let (crossings, boundary, nearest) = containment_scan(face, generic, point, tolerance, scan);
    if boundary {
        trace_lane(face, point, "polygon_boundary", PolygonClass::Boundary);
        return Ok(PolygonClass::Boundary);
    }
    let parity = if crossings % 2 == 1 {
        PolygonClass::Inside
    } else {
        PolygonClass::Outside
    };
    let chord = nearest.map(|(loop_index, index, distance)| {
        let polygon = &generic.loops[loop_index].polygon;
        let prep = generic.segments[loop_index][index];
        (
            polygon[index],
            polygon[(index + 1) % polygon.len()],
            &face.loops[loop_index].coedges[prep.coedge_index].pcurve,
            prep,
            distance,
        )
    });
    if containment_trace_enabled() {
        let (distance, length) = match chord.as_ref() {
            Some((start, end, _, _, distance)) => (*distance, end.sub(*start).length()),
            None => (f64::NAN, f64::NAN),
        };
        eprintln!(
            "containment face={} uv=({:.8},{:.8}) crossings={crossings} parity={parity:?} \
             nearest distance={distance:.3e} segment length={length:.3e}",
            face.id, point.x, point.y
        );
    }
    // The LAST of the special lanes, and the only one that engages here rather
    // than ahead of the scan: it substitutes for the parity count and for nothing
    // else. The four lanes above were each written for a shape the parity gets
    // wrong and are calibrated against real documents; pre-empting them would move
    // decisions this change has no business moving. Whenever the nearest-curve
    // refinement below can answer, it is more accurate than any global rule and is
    // what the imprint and the fragment builder are tuned against — so this asks
    // the sphere only on the complement of the refinement's own condition.
    let parity_decides = match chord.as_ref() {
        None => true,
        Some((start, end, _, _, distance)) => {
            let length = end.sub(*start).length();
            *distance > length || length <= 0.0
        }
    };
    if parity_decides {
        if let Some(class) = sphere_chart_point_in_face(face, point, prepared, &generic.loops)? {
            trace_lane(face, point, "sphere_chart", class);
            return Ok(class);
        }
    }
    let Some((segment_start, segment_end, curve, prep, distance)) = chord else {
        trace_lane(face, point, "parity (no segment)", parity);
        return Ok(parity);
    };
    let segment_length = segment_end.sub(segment_start).length();
    if distance > segment_length || segment_length <= 0.0 {
        trace_lane(face, point, "parity (far from every segment)", parity);
        return Ok(parity);
    }
    let chord_parameter = prep.parameter_start
        + (prep.parameter_end - prep.parameter_start)
            * (point.sub(segment_start).dot(segment_end.sub(segment_start))
                / (segment_length * segment_length))
                .clamp(0.0, 1.0);
    let [domain_start, domain_end] = curve.domain()?;
    let read = |parameter: f64, count: usize| -> Result<[Vec3; 3], String> {
        curve.derivatives_small(parameter, count)
    };
    use crate::projection::{curve_foot_newton, CurveFootPolicy, FootDomain, FootMode};
    let (parameter, _) = curve_foot_newton(curve, Vec3::new(point.x, point.y, 0.0),
        chord_parameter, [domain_start, domain_end], CurveFootPolicy {
            domain: FootDomain::Clamp,
            iterations: 12,
            slope_guard: 1e-30,
            step_limit: f64::INFINITY,
            parameter_tolerance: 1e-14 * (domain_end - domain_start + 1.0),
            mode: FootMode::Planar,
        })?;
    let margin = 1e-9 * (domain_end - domain_start);
    if parameter > domain_start + margin && parameter < domain_end - margin {
        let derivatives = read(parameter, 1)?;
        let on_curve = Vec2 {
            x: derivatives[0].x,
            y: derivatives[0].y,
        };
        let tangent = Vec2 {
            x: derivatives[1].x,
            y: derivatives[1].y,
        };
        let offset = point.sub(on_curve);
        if offset.length() <= tolerance {
            trace_lane(face, point, "nearest curve (on it)", PolygonClass::Boundary);
            return Ok(PolygonClass::Boundary);
        }
        let cross = tangent.x * offset.y - tangent.y * offset.x;
        if cross.abs() > 1e-30 {
            let class = if (cross > 0.0) == face.same_sense {
                PolygonClass::Inside
            } else {
                PolygonClass::Outside
            };
            trace_lane(face, point, "nearest curve (side)", class);
            return Ok(class);
        }
    }
    trace_lane(face, point, "parity (nearest curve declined)", parity);
    Ok(parity)
}




