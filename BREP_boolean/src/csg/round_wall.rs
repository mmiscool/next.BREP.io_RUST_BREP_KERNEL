//! A cylinder read off its surface, drawn as a full circle or as an arc: `AnalyticSurface` calls it a ruled revolution only on a full circle's
//! carrier.
use crate::{NurbsSurface, Vec3};
use std::f64::consts::{PI, TAU};

/// A straight wall round a centre line. Its rings turn about `axis` from `start` on, by less than or just one turn.
#[derive(Clone, Copy, Debug)]
pub struct RoundWall {
    /// On the centre line, level with the ring the wall begins with.
    pub origin: Vec3,
    pub axis: Vec3,
    pub radius: f64,
    /// How far off the centre may lie by the rounding of the poles, a short arc saying little of its centre, and the wall off its circle.
    pub unsure: f64,
    /// Every ring is bounded to be that circle and to go one way round it, all along and not only where it was read.
    pub proven: bool,
    /// The chart's direction along the centre line: 0 for u, 1 for v.
    pub line: usize,
    /// The chart's values where the wall begins and ends, and how far along `axis` it does.
    ends: [f64; 2],
    height: f64,
    /// Unit vectors from the centre line to where a ring begins, and square to it the way it turns.
    start: Vec3,
    side: Vec3,
    /// The ring's chart values at its begin and at its middle, and how far it has turned there.
    middle: [f64; 2],
    turned: f64,
}

/// What a circle and a translation may miss, as a share of the radius: no more than rounding.
const SHARE: f64 = 1e-9;

/// No curve of these bodies has a greater one.
pub(super) const MOST_DEGREE: usize = 32;

impl RoundWall {
    pub fn of(surface: &NurbsSurface) -> Option<Self> {
        let poles = &surface.control_points;
        let rows = |line: usize| -> Option<[Vec<crate::Vec4>; 2]> {
            if line == 1 {
                let ring = |at: usize| poles.iter().map(|row| row.get(at).copied()).collect::<Option<Vec<_>>>();
                Some([ring(0)?, ring(1)?])
            } else {
                Some([poles.first()?.clone(), poles.get(1)?.clone()])
            }
        };
        let straight = |degree: usize, knots: &[f64]| degree == 1 && knots.len() == 4 && knots[0] == knots[1] && knots[2] == knots[3];
        // Along v first, as walls are made; a ring is curved.
        let line = if straight(surface.degree_v, &surface.knots_v) && surface.degree_u > 1 {
            1
        } else if straight(surface.degree_u, &surface.knots_u) && surface.degree_v > 1 {
            0
        } else {
            return None;
        };
        let (knots, other, degree) = if line == 1 { (&surface.knots_v, &surface.knots_u, surface.degree_u) } else { (&surface.knots_u, &surface.knots_v, surface.degree_v) };
        let [near, far] = rows(line)?;
        // Before anything counts with them: a torn surface can say any number.
        if degree > MOST_DEGREE || near.len() <= degree || far.len() != near.len() || other.len() != near.len() + degree + 1 {
            return None;
        }
        let point = |pole: &crate::Vec4| Vec3::new(pole.x / pole.w, pole.y / pole.w, pole.z / pole.w);
        if near.iter().chain(&far).any(|pole| !(pole.w > 0.0 && pole.w.is_finite()) || !point(pole).length().is_finite()) {
            return None;
        }
        // One ring is the other moved: the same weights, every pole by the same way.
        let way = point(far.first()?).sub(point(near.first()?));
        let height = way.length();
        let axis = way.normalized().ok()?;
        let reach = near.iter().chain(&far).map(|pole| point(pole).length()).fold(0.0, f64::max);
        let rounding = 16.0 * f64::EPSILON * reach;
        let ring = crate::NurbsCurve::new(degree, other.clone(), near.clone()).ok()?;
        let [from, to] = ring.domain().ok()?;
        let at = |t: f64| ring.evaluate(t).ok();
        // The centre from three points of the ring, by thirds, so that a full circle gives three too.
        let [one, two, three] = [at(from)?, at(from + (to - from) / 3.0)?, at(from + (to - from) * 2.0 / 3.0)?];
        let (a, b) = (two.sub(one), three.sub(one));
        let normal = a.cross(b);
        let square = 2.0 * normal.dot(normal);
        if !(square > 0.0) {
            return None;
        }
        let to_centre = normal.cross(a).scale(b.dot(b)).add(b.cross(normal).scale(a.dot(a))).scale(1.0 / square);
        let radius = to_centre.length();
        let origin = one.add(to_centre);
        if !(radius > 0.0 && radius.is_finite()) {
            return None;
        }
        let sagitta = a.length().max(b.length()).powi(2) / (8.0 * radius);
        let miss = SHARE * radius + rounding;
        // And what the ring itself may miss its circle by.
        let unsure = rounding * (radius / sagitta).max(1.0) + miss;
        let moved = |(near, far): (&crate::Vec4, &crate::Vec4)| (near.w - far.w).abs() <= SHARE * near.w && point(far).sub(point(near)).sub(way).length() <= miss;
        if near.len() != far.len() || !near.iter().zip(&far).all(moved) {
            return None;
        }
        // On a span the ring's distance from the centre, squared, is of twice its degree: right at more points than that, it is right between.
        for span in other.windows(2).filter(|span| span[1] > span[0]) {
            for step in 0..=2 * degree {
                let out = at(span[0] + (span[1] - span[0]) * step as f64 / (2 * degree) as f64)?.sub(origin);
                if out.dot(axis).abs() > miss || (out.length() - radius).abs() > miss {
                    return None;
                }
            }
        }
        let proven = is_circle([&near, &far], other, degree, [origin, axis], radius, miss).unwrap_or(false);
        // Seen along `axis` a ring turns left.
        let start = one.sub(origin).scale(1.0 / radius);
        let left = normal.dot(axis) > 0.0;
        let (axis, height) = if left { (axis, height) } else { (axis.scale(-1.0), -height) };
        let mut wall = Self { origin, axis, radius, unsure, proven, line, ends: [knots[1], knots[2]], height, start, side: axis.cross(start), middle: [from, from + 0.5 * (to - from)], turned: PI };
        wall.turned = wall.angle(at(wall.middle[1])?).rem_euclid(TAU);
        Some(wall)
    }

    fn angle(&self, at: Vec3) -> f64 {
        let out = at.sub(self.origin);
        out.dot(self.side).atan2(out.dot(self.start))
    }

    /// How far along `axis`, from `origin`, the chart's value `at` is.
    pub fn along(&self, at: f64) -> f64 {
        (at - self.ends[0]) / (self.ends[1] - self.ends[0]) * self.height
    }

    /// How far a ring has turned at the chart's value `at`, from 0 to one turn. `surface` is the one the wall was read from.
    pub fn turn(&self, surface: &NurbsSurface, at: f64) -> Option<f64> {
        let [u0, u1] = surface.domain_u().ok()?;
        let [v0, v1] = surface.domain_v().ok()?;
        let point = if self.line == 1 { surface.evaluate(at.clamp(u0, u1), v0) } else { surface.evaluate(u0, at.clamp(v0, v1)) }.ok()?;
        let angle = self.angle(point);
        // The half of the ring `at` lies in says which turn is meant.
        Some(if at < self.middle[1] {
            if angle < -1e-6 { angle + TAU } else { angle.max(0.0) }
        } else if angle < self.turned - 1e-6 {
            angle + TAU
        } else {
            angle
        })
    }

    /// The place `along` the centre line and `turn` about it.
    pub fn point(&self, along: f64, turn: f64) -> Vec3 {
        self.origin.add(self.axis.scale(along)).add(self.outward(turn).scale(self.radius))
    }

    /// The way out from the centre line at `turn`.
    pub fn outward(&self, turn: f64) -> Vec3 {
        self.start.scale(turn.cos()).add(self.side.scale(turn.sin()))
    }

    /// The place as far along the centre line as `point` is and in the direction `outward` from it, the turn from 0 up to a full one.
    pub fn place(&self, point: Vec3, outward: Vec3) -> [f64; 2] {
        [point.sub(self.origin).dot(self.axis), outward.dot(self.side).atan2(outward.dot(self.start)).rem_euclid(TAU)]
    }

    /// The box of the chart `margin` to either side of a place, by u and by v; none if it goes beyond the chart.
    pub fn chart_box(&self, surface: &NurbsSurface, [along, turn]: [f64; 2], margin: f64) -> Option<[[f64; 2]; 2]> {
        let straight = [along - margin, along + margin].map(|at| at / self.height);
        let [from, to] = if self.line == 1 { surface.domain_u() } else { surface.domain_v() }.ok()?;
        let wide = margin / self.radius;
        let about = [turn - wide, turn + wide];
        let whole = [self.turn(surface, from)?, self.turn(surface, to)?];
        if straight.iter().any(|at| !(0.0..=1.0).contains(at)) || !(about[0] >= whole[0] && about[1] <= whole[1]) {
            return None;
        }
        let ring = |sought: f64| {
            let (mut low, mut high) = (from, to);
            for _ in 0..50 {
                let middle = 0.5 * (low + high);
                if self.turn(surface, middle)? < sought { low = middle } else { high = middle }
            }
            Some(0.5 * (low + high))
        };
        let about = [ring(about[0])?, ring(about[1])?];
        let straight = straight.map(|at| self.ends[0] + at * (self.ends[1] - self.ends[0]));
        let straight = [straight[0].min(straight[1]), straight[0].max(straight[1])];
        Some(if self.line == 1 { [about, straight] } else { [straight, about] })
    }

    /// The stretch `[from, to]` of `other`'s turn on this wall's own, for centre lines that are parallel. Leaning ones carry it over within
    /// [`Self::turn_slack`].
    pub fn turn_across(&self, other: &Self, [from, to]: [f64; 2]) -> [f64; 2] {
        let out = |turn: f64| other.start.scale(turn.cos()).add(other.side.scale(turn.sin()));
        let begin = out(if other.axis.dot(self.axis) > 0.0 { from } else { to });
        let begin = begin.dot(self.side).atan2(begin.dot(self.start));
        [begin, begin + to - from]
    }

    /// How far `turn_across` can be out at either end where the centre lines lean: an angle seen aslant is out by no more than
    /// `asin((1 - c) / (1 + c))`, `c` the cosine between the two, and it is taken from another that is.
    pub fn turn_slack(&self, other: &Self) -> f64 {
        let c = self.axis.dot(other.axis).abs().min(1.0);
        2.0 * ((1.0 - c) / (1.0 + c)).asin()
    }
}

/// A pole seen from the centre: square to the axis, and along it, both times the weight.
#[derive(Clone, Copy)]
struct Pole {
    out: Vec3,
    along: f64,
    weight: f64,
}

fn choose(of: usize, some: usize) -> f64 {
    (0..some).fold(1.0, |product, at| product * (of - at) as f64 / (at + 1) as f64)
}

/// Whether each of the two rings, and every one between them, is the circle of `radius` about the line `[origin, axis]` within `miss` and
/// goes one way round, once at most. By the Bernstein coefficients of its spans, so on all of them and not at points.
fn is_circle(rings: [&[crate::Vec4]; 2], knots: &[f64], degree: usize, [origin, axis]: [Vec3; 2], radius: f64, miss: f64) -> Option<bool> {
    let mix = |a: f64, b: f64, at: f64| a * (1.0 - at) + b * at;
    // The share is that of the first.
    let blend = |two: Pole, one: Pole, at: f64| Pole { out: one.out.scale(1.0 - at).add(two.out.scale(at)), along: mix(one.along, two.along, at), weight: mix(one.weight, two.weight, at) };
    let spans = |ring: &[crate::Vec4]| {
        let poles: Vec<Pole> = ring
            .iter()
            .map(|pole| {
                // In one rounding, however far away the wall stands.
                let from = |at: f64, foot: f64| (-pole.w).mul_add(foot, at);
                let way = Vec3::new(from(pole.x, origin.x), from(pole.y, origin.y), from(pole.z, origin.z));
                let along = way.dot(axis);
                Pole { out: way.sub(axis.scale(along)), along, weight: pole.w }
            })
            .collect();
        brep_geometry::curve::bezier_decompose_raw(knots, &poles, degree, Pole { out: Vec3::default(), along: 0.0, weight: 0.0 }, blend)
    };
    let (near, far) = (spans(rings[0])?, spans(rings[1])?);
    let mut turned = 0.0;
    let mut way = 0.0f64;
    for (near, far) in near.iter().zip(&far) {
        // A ring between the two takes of each pair its own share, so each pair is asked.
        for (one, two) in [(near, near), (near, far), (far, near), (far, far)] {
            let mut excess = vec![0.0; 2 * degree + 1];
            let mut square = vec![0.0; 2 * degree + 1];
            let mut turning = vec![0.0; 2 * degree];
            for (i, a) in one.iter().enumerate() {
                for (j, b) in two.iter().enumerate() {
                    let share = choose(degree, i) * choose(degree, j);
                    excess[i + j] += share * (a.out.dot(b.out) - radius * radius * a.weight * b.weight);
                    square[i + j] += share * a.weight * b.weight;
                }
                for (j, step) in two.windows(2).enumerate() {
                    turning[i + j] += choose(degree, i) * choose(degree - 1, j) * a.out.cross(step[1].out.sub(step[0].out)).dot(axis);
                }
            }
            // The square of the distance misses that of the radius by twice the radius times the miss; both are over the weight's square, whose
            // coefficients are all above nothing.
            if excess.iter().zip(&square).any(|(excess, square)| !(excess.abs() <= 2.0 * radius * miss * square)) {
                return Some(false);
            }
            if way == 0.0 {
                way = turning[0].signum();
            }
            if turning.iter().any(|sum| !(sum * way > 0.0)) {
                return Some(false);
            }
        }
        // Along the line a ring stays where it is.
        for ring in [near, far] {
            let level = ring[0].along / ring[0].weight;
            if ring.iter().any(|pole| !((pole.along / pole.weight - level).abs() <= 2.0 * miss)) {
                return Some(false);
            }
        }
        turned += near.windows(2).map(|two| (way * two[0].out.cross(two[1].out).dot(axis)).atan2(two[0].out.dot(two[1].out)).rem_euclid(TAU)).sum::<f64>();
    }
    Some(turned <= TAU + 1e-6)
}

