//! `BREP_FRAGMENT_CROSSING_ON_TRIMS` (default on): where two trims cross inside a face, both are cut at their own crossing.
//!
//! A face is divided on chords of its trims. The node of two trims that cross inside it is the crossing of two chords, and each trim is cut at its
//! own point nearest to that node: off the crossing by the chords' sag over the sine of the angle between the trims, and off by another amount in
//! each of the faces that meet there. Two sections of a pair of bodies seldom cross inside a face; the walls of a shell do. A box with a bore, its
//! floor turned by 9 degrees, shelled so far that the bore's wall breaks through the front's: the corner of the three stood 1.6e-5 off the floor,
//! and the shell was open by 2.7e-4.
//!
//! The crossing is solved on the two trims, from the points used so far, and taken only where it is shown to be the one meant:
//! - it lies within the chord segments that made the node and their neighbours, and there the trims cross once at most. The legs of a trim's
//!   control polygon show it: with positive weights a trim runs nowhere in a direction outside their cone, and trims that cross twice share one;
//! - it is no farther than the sag over the sine of the angle, and within twice that no other trim passes, neither of the two comes by again, and
//!   neither ends. An end is a vertex, known already; and three regions would solve three pairs, where a corner of three trims is one point;
//! - the ends of the two edges, cut at the same fractions, and the face's own point stand nearer together than they did;
//! - every region at the node cuts its trims there from their curves. One that draws a trim anew as a polyline, or keeps it whole, would keep the
//!   node, and its copies of the two edges would part from its neighbour's. So all loops of the face are built the former way first, by the same
//!   function, which says of each trim how it came by it.
//!
//! Otherwise the cut is the former one.
use super::types::{Chain, ChainSource};
use super::sampling::{point_segment_distance, subcurve_by_fraction};
use super::*;
use crate::KernelRefusal;

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_FRAGMENT_CROSSING_ON_TRIMS", true)
}

/// What a loop uses of one chain in one go: the chain, the two ends in the chart, and whether it is cut from the chain's curves, near both ends.
pub struct Run {
    pub(super) chain: usize,
    pub(super) ends: [Vec2; 2],
    pub(super) cut: bool,
}

/// Half of what makes a loop redraw a trim as a polyline.
pub(super) const NEAR: f64 = 1e-3;

struct Trim<'a> {
    pcurve: &'a NurbsCurve,
    edge: &'a NurbsCurve,
    lift: Vec2,
}

/// A trim about a node: the segment there; the trim's nearest point and how far that is; the stretch of the segment and its neighbours; the
/// direction of that stretch and how far the trim turns from it.
struct About {
    segment: usize,
    foot: f64,
    sag: f64,
    window: [f64; 2],
    way: Vec2,
    turn: f64,
}

fn noise(node: Vec2) -> f64 {
    64.0 * f64::EPSILON * (1.0 + node.length())
}

fn plane(point: Vec3) -> Vec2 {
    Vec2 { x: point.x, y: point.y }
}

fn cross(a: Vec2, b: Vec2) -> f64 {
    a.x * b.y - a.y * b.x
}

impl<'a> Trim<'a> {
    fn of(chain: &'a Chain) -> Self {
        match &chain.source {
            ChainSource::Boundary { coedge, curve } => Self { pcurve: &coedge.pcurve, edge: curve, lift: Vec2 { x: 0.0, y: 0.0 } },
            ChainSource::Cut { pcurve, curve, lift, .. } => Self { pcurve, edge: curve, lift: *lift },
        }
    }

    /// The parameter of the trim's point nearest to `point`, and how far that is.
    fn foot(&self, point: Vec2) -> Option<(f64, f64)> {
        let found = project_point_to_curve(self.pcurve, Vec3::new(point.x - self.lift.x, point.y - self.lift.y, 0.0)).ok()?;
        Some((found.u, found.distance))
    }

    fn about(&self, chain: &Chain, node: Vec2) -> Option<About> {
        let off = |(a, b): &(Vec2, Vec2)| point_segment_distance(node, *a, *b);
        let last = chain.segments.len().checked_sub(1)?;
        let segment = (0..=last).min_by(|a, b| off(&chain.segments[*a]).total_cmp(&off(&chain.segments[*b])))?;
        let domain = self.pcurve.domain().ok()?;
        let low = if segment < 2 { domain[0] } else { self.foot(chain.segments[segment - 1].0)?.0 };
        let high = if segment + 1 >= last { domain[1] } else { self.foot(chain.segments[segment + 1].1)?.0 };
        let part = subcurve_by_fraction(self.pcurve, self.fraction(low)?, self.fraction(high)?).ok()?;
        let poles = part.control_points.iter().map(|pole| pole.point().ok().filter(|_| pole.w > 0.0).map(plane)).collect::<Option<Vec<_>>>()?;
        let way = poles.last()?.sub(poles[0]);
        let legs = poles.windows(2).map(|leg| leg[1].sub(leg[0])).filter(|leg| leg.length() > noise(node));
        let turn = legs.map(|leg| cross(way, leg).atan2(way.dot(leg)).abs()).fold(0.0, f64::max);
        let (foot, sag) = self.foot(node)?;
        (low < high && way.length() > noise(node)).then_some(About { segment, foot, sag, window: [low, high], way, turn })
    }

    /// The point at `t` and the derivative there, in the chart.
    fn at(&self, t: f64) -> Option<(Vec2, Vec2)> {
        let d = self.pcurve.derivatives(t, 1).ok()?;
        Some((plane(d[0]).add(self.lift), plane(d[1])))
    }

    fn fraction(&self, t: f64) -> Option<f64> {
        let [p0, p1] = self.pcurve.domain().ok()?;
        Some((t - p0) / (p1 - p0))
    }

    /// The end of the edge cut at the trim's `t`.
    fn end(&self, t: f64) -> Option<Vec3> {
        let [t0, t1] = self.edge.domain().ok()?;
        self.edge.evaluate(t0 + (t1 - t0) * self.fraction(t)?).ok()
    }
}

/// The fractions at which the trims of two chains cross at `node`, and how far from it nothing else may stand.
fn crossing(node: Vec2, pair: [usize; 2], chains: &[Chain], epsilon: f64, surface: &NurbsSurface) -> Option<([f64; 2], f64)> {
    let [first, second] = [chains.get(pair[0])?, chains.get(pair[1])?];
    let (one, two) = (Trim::of(first), Trim::of(second));
    let (a, b) = (one.about(first, node)?, two.about(second, node)?);
    let sag = a.sag + b.sag;
    let between = cross(a.way, b.way).abs().atan2(a.way.dot(b.way).abs()) - a.turn - b.turn;
    if sag <= noise(node) || !(between > 0.0) {
        return None;
    }
    let reach = 2.0 * sag / between.sin();
    let clear = (2.0 * reach).max(epsilon);
    let passes = |index: usize, chain: &Chain| {
        let own = pair.iter().position(|of| *of == index).map(|of| [a.segment, b.segment][of]);
        let ends = own.is_some() && [chain.start, chain.end].iter().any(|end| end.sub(node).length() <= clear);
        ends || chain.segments.iter().enumerate().any(|(at, (p, q))| own.is_none_or(|own| at.abs_diff(own) > 1) && point_segment_distance(node, *p, *q) <= clear)
    };
    if chains.iter().enumerate().any(|(index, chain)| passes(index, chain)) {
        return None;
    }
    let (mut s, mut t) = (a.foot, b.foot);
    let mut met = None;
    for _ in 0..20 {
        let ((p, dp), (q, dq)) = (one.at(s)?, two.at(t)?);
        let gap = q.sub(p);
        if gap.length() <= noise(node) {
            met = Some(p);
            break;
        }
        let area = cross(dp, dq);
        (s, t) = (s + cross(gap, dq) / area, t + cross(gap, dp) / area);
        let inside = |[low, high]: [f64; 2], t: f64| low <= t && t <= high;
        if !inside(a.window, s) || !inside(b.window, t) {
            return None;
        }
    }
    let met = met.filter(|met| met.sub(node).length() <= reach)?;
    let on_face = |at: Vec2| surface.evaluate(at.x, at.y).ok();
    let spread = |s: f64, t: f64, at: Vec2| {
        let (p, q, face) = (one.end(s)?, two.end(t)?, on_face(at)?);
        Some(p.sub(q).length().max(p.sub(face).length()).max(q.sub(face).length()))
    };
    let (before, after) = (spread(a.foot, b.foot, node)?, spread(s, t, met)?);
    let moved = on_face(met)?.sub(on_face(node)?).length();
    if moved > NEAR || !(after < before) {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        let at = one.end(s)?;
        eprintln!("crossing on trims: chains {}/{} at ({:.10}, {:.10}, {:.10}), moved {moved:.2e}, apart {before:.2e}, now {after:.2e}", pair[0], pair[1], at.x, at.y, at.z);
    }
    Some(([one.fraction(s)?, two.fraction(t)?], clear))
}

/// Whether the cycle goes from one trim to another where neither ends. Few faces have such a corner, and the others are asked nothing more.
fn turns_inside(cycle: &[crate::CycleUse], chains: &[Chain], epsilon: f64) -> bool {
    (0..cycle.len()).any(|index| {
        let (here, next) = (&cycle[index], &cycle[(index + 1) % cycle.len()]);
        let at = if here.forward { here.piece.b } else { here.piece.a };
        let goes_on = |of: Option<u64>| of.and_then(|of| chains.get(of as usize)).is_some_and(|chain| [chain.start, chain.end].iter().all(|end| end.sub(at).length() > epsilon));
        let (one, two) = (loops::tag_chain(&here.piece.parent.tag), loops::tag_chain(&next.piece.parent.tag));
        one != two && goes_on(one) && goes_on(two)
    })
}

/// The crossings of a face that are solved: the node, the chain, the fraction. The pieces that meet at a node have it each to its own last digit, so
/// a node is known by its place within the arrangement's tolerance.
#[derive(Default)]
pub struct Solved {
    cuts: Vec<(Vec2, usize, f64)>,
    tolerance: f64,
}

impl Solved {
    pub(super) fn at(&self, node: Vec2, chain: usize) -> Option<f64> {
        self.cuts.iter().find(|(at, of, _)| *of == chain && at.sub(node).length() <= self.tolerance).map(|cut| cut.2)
    }

    /// Builds every loop of the face the former way, to hear how each comes by its trims. Whatever cannot be read here leaves every node as it was,
    /// and refuses nothing: the region it belongs to may be dropped before its loops are ever built.
    pub(super) fn of_face(regions: &[crate::ArrangementRegion], reverse: bool, chains: &[Chain], tolerance: f64, surface: &NurbsSurface) -> Self {
        if !enabled() || !regions.iter().any(|region| std::iter::once(&region.outer).chain(&region.holes).any(|cycle| turns_inside(cycle, chains, 20.0 * tolerance))) {
            return Self::default();
        }
        Self::runs(regions, reverse, chains, tolerance, surface).map_or_else(|_| Self::default(), |runs| Self::of(&runs, chains, tolerance, surface))
    }

    fn runs(regions: &[crate::ArrangementRegion], reverse: bool, chains: &[Chain], tolerance: f64, surface: &NurbsSurface) -> Result<Vec<Run>, KernelRefusal> {
        let mut runs = Vec::new();
        for region in regions {
            let mut region = region.clone();
            loops::detach_touched_closed_boundaries(&mut region, chains, tolerance)?;
            for cycle in std::iter::once(&region.outer).chain(&region.holes) {
                match loops::build_loop_runs(cycle, reverse, chains, tolerance, surface, &Self::default()).ok().flatten() {
                    Some((_, of_loop)) => runs.extend(of_loop),
                    // No loop comes of it: nothing is cut at any of its nodes.
                    None => {
                        for usage in cycle {
                            runs.push(Run { chain: loops::chain_index(usage)?, ends: [usage.piece.a, usage.piece.b], cut: false });
                        }
                    }
                }
            }
        }
        Ok(runs)
    }

    /// `runs` are those of every loop of the face as the former way builds it.
    fn of(runs: &[Run], chains: &[Chain], tolerance: f64, surface: &NurbsSurface) -> Self {
        // Every node: its place, its chains, and whether all its runs are cut from their curves.
        let mut nodes = Vec::<(Vec2, Vec<usize>, bool)>::new();
        for (run, end) in runs.iter().flat_map(|run| run.ends.map(|end| (run, end))) {
            let known = nodes.iter().position(|(at, _, _)| at.sub(end).length() <= tolerance).unwrap_or(nodes.len());
            if known == nodes.len() {
                nodes.push((end, Vec::new(), true));
            }
            let (at, met, all) = &mut nodes[known];
            if !met.contains(&run.chain) {
                met.push(run.chain);
            }
            // More than a last digit away it is another node, and neither is solved.
            *all &= run.cut && at.sub(end).length() <= noise(end);
        }
        let mut solved = Self { cuts: Vec::new(), tolerance };
        for (index, (at, met, all)) in nodes.iter().enumerate() {
            let &[a, b] = met.as_slice() else { continue };
            let pair = [a.min(b), a.max(b)];
            let Some((fractions, clear)) = crossing(*at, pair, chains, 20.0 * tolerance, surface) else { continue };
            let alone = nodes.iter().enumerate().all(|(other, node)| other == index || node.0.sub(*at).length() > clear);
            if *all && alone {
                solved.cuts.extend([(*at, pair[0], fractions[0]), (*at, pair[1], fractions[1])]);
            } else if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!("crossing on trims: node left as it was, {}", if *all { "another is near" } else { "a region does not cut its trims there from their curves" });
            }
        }
        solved
    }
}

