//! Intersect traced copper with the analytic board-edge setback. The sampled
//! fill can supply the subject polygon while the finished boundary retains any
//! arcs cut into it by the physical board edge.

use super::geometry::{Curve, Vec2};
use super::{ProfileBoundary, ProfileSegment, edge_gap, polygon_contains_nm};
use crate::{
    Point,
    board::{FillPiece, Shape},
};
use std::collections::BTreeMap;

#[derive(Clone, Debug, PartialEq, serde::Deserialize, serde::Serialize)]
pub(in crate::board) struct ProfileFill {
    pub(super) outer: Vec<Curve>,
    pub(super) holes: Vec<Vec<Curve>>,
}

impl ProfileFill {
    fn rings(&self) -> impl Iterator<Item = &[Curve]> {
        std::iter::once(self.outer.as_slice()).chain(self.holes.iter().map(Vec::as_slice))
    }

    pub(super) fn edges(&self) -> impl Iterator<Item = Curve> + '_ {
        self.rings().flatten().copied()
    }

    pub(in crate::board) fn segments(&self) -> Vec<Vec<ProfileSegment>> {
        self.rings()
            .map(|ring| ring.iter().map(|&curve| curve.segment()).collect())
            .collect()
    }

    pub(in crate::board) fn hole_count(&self) -> usize {
        self.holes.len()
    }

    pub(in crate::board) fn vertex_count(&self) -> usize {
        self.rings().map(<[Curve]>::len).sum()
    }

    pub(in crate::board) fn fractured(&self) -> Result<Vec<ProfileSegment>, String> {
        let mut outer = self.outer.clone();
        let left = outer
            .iter()
            .map(|edge| edge.leftmost().x)
            .fold(f64::INFINITY, f64::min)
            - 1000.;
        let mut holes: Vec<_> = self
            .holes
            .iter()
            .map(|ring| {
                let (edge, point) = ring
                    .iter()
                    .enumerate()
                    .map(|(i, edge)| (i, edge.leftmost()))
                    .min_by(|(_, a), (_, b)| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)))
                    .expect("fill holes have edges");
                (point, edge, ring.as_slice())
            })
            .collect();
        holes.sort_by(|(a, ..), (b, ..)| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
        for (point, start, hole) in holes {
            let ray = Curve::Line(Vec2::new(left, point.y), point);
            let mut nearest: Option<(usize, Vec2)> = None;
            for (index, edge) in outer.iter().enumerate() {
                ray.visit_contacts(*edge, |hit| {
                    if hit.x < point.x && nearest.is_none_or(|(_, best)| hit.x > best.x) {
                        nearest = Some((index, Vec2::new(hit.x, point.y)));
                    }
                    false
                });
            }
            let (index, hit) =
                nearest.ok_or("Curved copper hole has no enclosing contour for a Gerber cut-in")?;
            let edge = outer[index];
            let outside_t = edge.parameter(hit);
            let hole_t = hole[start].parameter(point);
            let mut slit = Vec::new();
            push_span(&mut slit, edge, 0., outside_t);
            slit.push(Curve::Line(hit, point));
            push_span(&mut slit, hole[start], hole_t, 1.);
            slit.extend_from_slice(&hole[start + 1..]);
            slit.extend_from_slice(&hole[..start]);
            push_span(&mut slit, hole[start], 0., hole_t);
            slit.push(Curve::Line(point, hit));
            push_span(&mut slit, edge, outside_t, 1.);
            outer.splice(index..=index, slit);
        }
        Ok(outer.into_iter().map(Curve::segment).collect())
    }

    pub(in crate::board) fn start(&self) -> Vec2 {
        self.outer[0].start()
    }

    pub(in crate::board) fn contains(&self, p: Vec2) -> bool {
        super::contains(&self.outer, p) && self.holes.iter().all(|hole| !super::contains(hole, p))
    }

    pub(in crate::board) fn valid(&self) -> bool {
        self.rings().all(|ring| {
            ring.len() >= 2
                && ring
                    .iter()
                    .zip(ring.iter().cycle().skip(1))
                    .all(|(&curve, &next)| {
                        curve.valid() && vertex(curve.end()) == vertex(next.start())
                    })
        }) && self.area() > 0.
    }

    pub(in crate::board) fn bounds(&self) -> (Point, Point) {
        let (mut lo, mut hi) = (
            Point::new(i32::MAX, i32::MAX),
            Point::new(i32::MIN, i32::MIN),
        );
        for curve in &self.outer {
            let [a, b] = curve.bounds();
            lo.x = lo.x.min((a.x / 1000.).floor() as i32);
            lo.y = lo.y.min((a.y / 1000.).floor() as i32);
            hi.x = hi.x.max((b.x / 1000.).ceil() as i32);
            hi.y = hi.y.max((b.y / 1000.).ceil() as i32);
        }
        (lo, hi)
    }

    pub(in crate::board) fn distance(&self, shape: &Shape) -> f64 {
        if self.contains(shape.center().into()) {
            return 0.;
        }
        self.edges()
            .map(|edge| edge_gap(edge, shape))
            .fold(f64::INFINITY, f64::min)
    }

    pub(in crate::board) fn touches(&self, shape: &Shape) -> bool {
        self.distance(shape) <= 0.5
    }

    pub(in crate::board) fn area(&self) -> f64 {
        (area(&self.outer) + self.holes.iter().map(|hole| area(hole)).sum::<f64>()) / 2_000_000.
    }
}

fn push_span(spans: &mut Vec<Curve>, edge: Curve, from: f64, to: f64) {
    if vertex(edge.at(from)) != vertex(edge.at(to)) {
        spans.push(edge.trimmed(from, to));
    }
}

type Vertex = [i64; 2];

fn vertex(point: Vec2) -> Vertex {
    [point.x.round() as i64, point.y.round() as i64]
}

struct Candidate {
    curve: Curve,
    cuts: Vec<(f64, Vertex)>,
}

impl Candidate {
    fn new(curve: Curve) -> Self {
        Self {
            curve,
            cuts: vec![(0., vertex(curve.start())), (1., vertex(curve.end()))],
        }
    }

    fn split_at(&mut self, point: Vec2) {
        self.cuts.push((self.curve.parameter(point), vertex(point)));
    }
}

impl ProfileBoundary {
    /// Return the copper boundary clipped to the actual line/arc setback. Gap
    /// is measured in micrometres, like the board design rule.
    pub(in crate::board) fn clip_fill(
        &self,
        pieces: &[FillPiece],
        clearance: i32,
    ) -> Result<Vec<ProfileFill>, String> {
        if pieces.is_empty() {
            return Ok(Vec::new());
        }
        let gap = f64::from(clearance.max(0)) * 1000.;
        let mut candidates: Vec<_> = pieces
            .iter()
            .flat_map(|piece| piece.edges())
            .filter(|(a, b)| a != b)
            .map(|(a, b)| Candidate::new(Curve::Line(a.into(), b.into())))
            .collect();
        let subject_count = candidates.len();
        candidates.extend(
            self.outline
                .iter()
                .chain(self.cutouts.iter().flatten())
                .flat_map(|curve| curve.offset_curves(gap))
                .map(Candidate::new),
        );

        // Subject rings already form disjoint pieces. Intersect them with
        // the offset candidates, and intersect the offset candidates with one
        // another to locate their exposed portions at corners and overlaps.
        for i in subject_count..candidates.len() {
            let (before, after) = candidates.split_at_mut(i);
            let candidate = &mut after[0];
            for other in before {
                candidate.curve.visit_contacts(other.curve, |point| {
                    candidate.split_at(point);
                    other.split_at(point);
                    false
                });
            }
        }

        let ink_at = |p: Vec2| {
            pieces.iter().any(|piece| {
                polygon_contains_nm(&piece.outer, p)
                    && piece.holes.iter().all(|hole| !polygon_contains_nm(hole, p))
            }) && self.signed_distance(p.x / 1000., p.y / 1000.) * 1000. >= gap
        };
        let mut spans = BTreeMap::new();
        for Candidate { curve, mut cuts } in candidates {
            cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
            cuts.dedup_by_key(|(_, point)| *point);
            for pair in cuts.windows(2) {
                let [(a, av), (b, bv)] = [pair[0], pair[1]];
                if av == bv || a >= b {
                    continue;
                }
                let middle = (a + b) * 0.5;
                let p = curve.at(middle);
                let normal = curve.normal(middle);
                // Choose the nearest reliable probe so it still tests a local
                // side when neighboring features approach each other.
                for spacing in [0.5, 1., 2., 4.] {
                    let left = ink_at(p + normal * spacing);
                    let right = ink_at(p - normal * spacing);
                    if left != right {
                        let (start, end, span) = if left {
                            (av, bv, curve.trimmed(a, b))
                        } else {
                            (bv, av, curve.trimmed(b, a))
                        };
                        spans.entry((start, end, vertex(p))).or_insert(span);
                        break;
                    }
                }
            }
        }
        stitch(spans)
    }
}

fn stitch(spans: BTreeMap<(Vertex, Vertex, Vertex), Curve>) -> Result<Vec<ProfileFill>, String> {
    let mut next = BTreeMap::new();
    for ((start, end, _), span) in spans {
        if next.insert(start, (end, span)).is_some() {
            return Err("copper meets an ambiguous junction in the curved board setback".into());
        }
    }
    let mut pieces = Vec::new();
    let mut holes = Vec::new();
    while let Some((start, (mut end, span))) = next.pop_first() {
        let mut ring = vec![span];
        while end != start {
            let (point, span) = next
                .remove(&end)
                .ok_or("curved board setback left an open copper boundary")?;
            end = point;
            ring.push(span);
        }
        let area = ring
            .iter()
            .map(|curve| curve.area_twice(ring[0].start()))
            .sum::<f64>();
        if area > 0. {
            pieces.push(ProfileFill {
                outer: ring,
                holes: vec![],
            });
        } else if area < 0. {
            holes.push(ring);
        }
    }
    // A copper island can be inside the hole of another piece. Assign each
    // hole to its tightest enclosing copper ring.
    pieces.sort_by(|a, b| area(&a.outer).total_cmp(&area(&b.outer)));
    for hole in holes {
        let point = hole[0].start();
        let piece = pieces
            .iter_mut()
            .find(|p| super::contains(&p.outer, point))
            .ok_or("curved copper cutout has no enclosing fill")?;
        piece.holes.push(hole);
    }
    Ok(pieces)
}

fn area(ring: &[Curve]) -> f64 {
    ring.iter()
        .map(|curve| curve.area_twice(ring[0].start()))
        .sum()
}
