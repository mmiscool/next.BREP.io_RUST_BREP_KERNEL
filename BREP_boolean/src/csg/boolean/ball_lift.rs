//! A bound on how far a trim on a ball's carrier stands off its edge, over the whole of both.
//!
//! On one patch of the carrier the trim's place on the ball is a quotient of two polynomials, and so
//! is the edge's. Their difference is one quotient more, `R / D`, in Bernstein form: where every
//! `D` is positive no place stands farther off than the greatest `|R| / D`. Trim and edge are
//! halved until that is within the bar. Nothing is read at stations.

use super::*;
use crate::topology::EdgeRecord;

/// Pieces looked at, and halvings of one, before the bound is given up.
const PIECES: usize = 4096;
const HALVINGS: usize = 48;
/// How far past a patch's side, in its own width, its polynomials are still used for a trim that
/// runs along that side: they meet the next patch's there, and part no faster than both move.
const PAST: f64 = 1e-10;

type Pole = [f64; 4];

/// Whether `trim`, walked along `edge` as `forward` says, is shown to lie within `bar` of it at
/// every place of the ball `surface` about `centre`. `false` where that is not shown.
pub(super) fn stays_within(surface: &crate::NurbsSurface, trim: &crate::NurbsCurve, edge: &EdgeRecord, forward: bool, centre: Vec3, bar: f64) -> bool {
    shown(surface, trim, edge, forward, centre, bar).is_some()
}

fn shown(surface: &crate::NurbsSurface, trim: &crate::NurbsCurve, edge: &EdgeRecord, forward: bool, centre: Vec3, bar: f64) -> Option<()> {
    let carrier = Carrier::of(surface, centre)?;
    let [a, b] = trim.domain().ok()?;
    let (from, until) = if forward { (edge.t0, edge.t1) } else { (edge.t1, edge.t0) };
    if ![a, b, from, until, bar].iter().all(|value| value.is_finite()) || a == b || from == until {
        return None;
    }
    // Between two of these places both are one polynomial piece.
    let (along_trim, along_edge) = parameters([(&trim.knots, a, b), (&edge.curve.knots, from, until)])?;
    let mut pieces = Vec::new();
    for (trim_at, edge_at) in along_trim.windows(2).zip(along_edge.windows(2)) {
        let trim = poles(trim, trim_at[0], trim_at[1], Vec3::default())?;
        let edge = poles(&edge.curve, edge_at[0], edge_at[1], centre)?;
        pieces.push((trim, edge, 0));
    }
    let mut looked = 0;
    while let Some((trim, edge, halvings)) = pieces.pop() {
        looked += 1;
        if looked > PIECES || !trim.iter().chain(&edge).all(|pole| pole[3] > 0.0 && pole.iter().all(|value| value.is_finite())) {
            return None;
        }
        if carrier.within(&trim, &edge, bar) {
            continue;
        }
        let ((one, two), (first, second)) = (halves(&trim), halves(&edge));
        // The middle itself is off, or no bound is come to.
        let (place, on) = (carrier.place(two[0])?, over(second[0]));
        if halvings == HALVINGS || !(place.sub(on).length() <= bar) {
            return None;
        }
        // Across a patch's side, and so short that neither can move the bar's length.
        let span = |k: usize| one.iter().chain(&two).map(|pole| (pole[k] / pole[3] - two[0][k] / two[0][3]).abs()).fold(0.0, f64::max);
        let moved = carrier.speed[0] * span(0) + carrier.speed[1] * span(1);
        let strayed = edge.iter().map(|&pole| over(pole).sub(on).length()).fold(0.0, f64::max);
        if place.sub(on).length() + moved + strayed <= bar {
            continue;
        }
        pieces.push((one, first, halvings + 1));
        pieces.push((two, second, halvings + 1));
    }
    Some(())
}

/// The parameters of two curves at the places, in one order along both, where either has an end or a
/// knot. A curve's own knots and ends stand as they are, to the bit; between them its parameter goes
/// with the share of the way and never past the next one, so that no piece reaches over a knot. The
/// curves are compared place by place in that order: a rounding of the share moves a place, not a curve.
fn parameters(curves: [(&[f64], f64, f64); 2]) -> Option<(Vec<f64>, Vec<f64>)> {
    let mut places: Vec<(f64, [Option<f64>; 2])> = vec![(0.0, [Some(curves[0].1), Some(curves[1].1)]), (1.0, [Some(curves[0].2), Some(curves[1].2)])];
    for (k, &(knots, low, high)) in curves.iter().enumerate() {
        for &knot in knots.iter().filter(|&&knot| knot > low.min(high) && knot < low.max(high)) {
            let mut own = [None; 2];
            own[k] = Some(knot);
            places.push(((knot - low) / (high - low), own));
        }
    }
    places.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut merged: Vec<(f64, [Option<f64>; 2])> = Vec::new();
    for (share, own) in places {
        match merged.last_mut().filter(|last| last.0 == share) {
            None => merged.push((share, own)),
            Some(last) => {
                for (kept, own) in last.1.iter_mut().zip(own) {
                    // Two knots, or a knot and an end, at one place: not to be told apart here.
                    if kept.is_some() && own.is_some() && *kept != own {
                        return None;
                    }
                    *kept = kept.or(own);
                }
            }
        }
    }
    let along = |k: usize| {
        let (_, low, high) = curves[k];
        let mut out = Vec::with_capacity(merged.len());
        for (index, (share, own)) in merged.iter().enumerate() {
            let next = merged[index..].iter().find_map(|(_, own)| own[k])?;
            let last = *out.last().unwrap_or(&low);
            out.push(own[k].unwrap_or_else(|| (low + (high - low) * share).clamp(last.min(next), last.max(next))));
        }
        Some(out)
    };
    Some((along(0)?, along(1)?))
}

/// The ball about its centre: patches of degree two either way, each with its nine poles.
struct Carrier {
    sides: [Vec<f64>; 2],
    net: Vec<Vec<Pole>>,
    /// No place moves faster than this with `u`, with `v`.
    speed: [f64; 2],
    /// No pole is farther from the centre.
    reach: f64,
}

impl Carrier {
    fn of(surface: &crate::NurbsSurface, centre: Vec3) -> Option<Self> {
        if (surface.degree_u, surface.degree_v) != (2, 2) {
            return None;
        }
        let sides = [sides(&surface.knots_u)?, sides(&surface.knots_v)?];
        let net: Vec<Vec<Pole>> = surface.control_points.iter().map(|row| row.iter().map(|&pole| about(pole, centre)).collect()).collect();
        let (rows, columns) = (2 * sides[0].len() - 1, 2 * sides[1].len() - 1);
        if net.len() != rows || net.iter().any(|row| row.len() != columns) || net.iter().flatten().any(|pole| !(pole[3] > 0.0)) {
            return None;
        }
        let least = net.iter().flatten().map(|pole| pole[3]).fold(f64::INFINITY, f64::min);
        let reach = net.iter().flatten().map(|&pole| over(pole).length()).fold(0.0, f64::max);
        // S = N / W: S' = (N' - S W') / W, and N', W' are twice a mean of the poles' steps.
        let step = |a: Pole, b: Pole| Vec3::new(b[0] - a[0], b[1] - a[1], b[2] - a[2]).length() + reach * (b[3] - a[3]).abs();
        let (mut speed_u, mut speed_v) = (0.0f64, 0.0f64);
        for i in 0..rows {
            for j in 0..columns {
                if i + 1 < rows {
                    speed_u = speed_u.max(2.0 * step(net[i][j], net[i + 1][j]) / (least * (sides[0][i / 2 + 1] - sides[0][i / 2])));
                }
                if j + 1 < columns {
                    speed_v = speed_v.max(2.0 * step(net[i][j], net[i][j + 1]) / (least * (sides[1][j / 2 + 1] - sides[1][j / 2])));
                }
            }
        }
        (speed_u.is_finite() && speed_v.is_finite()).then_some(Self { sides, net, speed: [speed_u, speed_v], reach })
    }

    /// The patch that `low..high` lies in, one way, but for `past` of its width.
    fn patch(&self, way: usize, low: f64, high: f64, past: f64) -> Option<usize> {
        self.sides[way].windows(2).position(|side| {
            let past = past * (side[1] - side[0]);
            low >= side[0] - past && high <= side[1] + past
        })
    }

    /// The place on the ball, from its centre, at a pole a trim goes through.
    fn place(&self, pole: Pole) -> Option<Vec3> {
        let (u, v) = (pole[0] / pole[3], pole[1] / pole[3]);
        let (i, j) = (self.patch(0, u, u, 0.0)?, self.patch(1, v, v, 0.0)?);
        let shares = |way: usize, k: usize, at: f64| {
            let t = (at - self.sides[way][k]) / (self.sides[way][k + 1] - self.sides[way][k]);
            [(1.0 - t) * (1.0 - t), 2.0 * t * (1.0 - t), t * t]
        };
        let (across, up) = (shares(0, i, u), shares(1, j, v));
        let mut sum = [0.0; 4];
        for (m, a) in across.iter().enumerate() {
            for (n, b) in up.iter().enumerate() {
                for (sum, pole) in sum.iter_mut().zip(self.net[2 * i + m][2 * j + n]) {
                    *sum += a * b * pole;
                }
            }
        }
        Some(over(sum))
    }

    /// Whether the piece lies in one patch and the bound there is within `bar`.
    fn within(&self, trim: &[Pole], edge: &[Pole], bar: f64) -> bool {
        let range = |k: usize| trim.iter().map(|pole| pole[k] / pole[3]).fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), at| (low.min(at), high.max(at)));
        let ((u0, u1), (v0, v1)) = (range(0), range(1));
        let (Some(i), Some(j)) = (self.patch(0, u0, u1, PAST), self.patch(1, v0, v1, PAST)) else { return false };
        // 1 - t and t of the patch, times the trim's weight; then its three shares.
        let shares = |way: usize, k: usize| {
            let (low, width) = (self.sides[way][k], self.sides[way][k + 1] - self.sides[way][k]);
            let up: Vec<f64> = trim.iter().map(|pole| (pole[way] - low * pole[3]) / width).collect();
            let down: Vec<f64> = trim.iter().zip(&up).map(|(pole, up)| pole[3] - up).collect();
            let both = times(&down, &up).into_iter().map(|value| 2.0 * value).collect();
            [times(&down, &down), both, times(&up, &up)]
        };
        let (across, up) = (shares(0, i), shares(1, j));
        let mut lift: [Vec<f64>; 4] = std::array::from_fn(|_| vec![0.0; 4 * (trim.len() - 1) + 1]);
        for (m, a) in across.iter().enumerate() {
            for (n, b) in up.iter().enumerate() {
                for (at, share) in times(a, b).into_iter().enumerate() {
                    for (lift, pole) in lift.iter_mut().zip(self.net[2 * i + m][2 * j + n]) {
                        lift[at] += share * pole;
                    }
                }
            }
        }
        let part = |k: usize| edge.iter().map(|pole| pole[k]).collect::<Vec<_>>();
        let weight = part(3);
        let below = times(&lift[3], &weight);
        let off: [Vec<f64>; 3] = std::array::from_fn(|k| times(&lift[k], &weight).iter().zip(times(&lift[3], &part(k))).map(|(a, b)| a - b).collect());
        // What the patch's sides and rounding may hide.
        let sides = 4.0 * PAST * (self.speed[0] * (self.sides[0][i + 1] - self.sides[0][i]) + self.speed[1] * (self.sides[1][j + 1] - self.sides[1][j]));
        let bar = bar - sides - 1e-12 * self.reach;
        bar > 0.0
            && (0..below.len()).all(|at| {
                let (off, allowed) = (Vec3::new(off[0][at], off[1][at], off[2][at]).length(), bar * below[at]);
                below[at] > 0.0 && allowed.is_finite() && off <= allowed
            })
    }
}

/// The patches' sides of a knot vector of degree two whose every knot inside is double.
fn sides(knots: &[f64]) -> Option<Vec<f64>> {
    let inner = knots.get(1..knots.len().checked_sub(1)?)?;
    let sides: Vec<f64> = inner.chunks(2).map(|pair| pair[0]).collect();
    let doubled = inner.chunks(2).all(|pair| pair.len() == 2 && pair[0] == pair[1]);
    let ends = knots[0] == inner[0] && knots[knots.len() - 1] == inner[inner.len() - 1];
    (doubled && ends && sides.len() > 1 && sides.windows(2).all(|pair| pair[0] < pair[1])).then_some(sides)
}

/// The Bernstein poles of `curve` from `a` to `b`, either first: its blossom, so nothing is cut and
/// nothing snaps to a knot. `None` where the two do not lie in one span of its knots.
fn poles(curve: &crate::NurbsCurve, a: f64, b: f64, centre: Vec3) -> Option<Vec<Pole>> {
    let (p, knots) = (curve.degree, &curve.knots);
    let k = (p..curve.control_points.len()).find(|&k| knots[k] < knots[k + 1] && knots[k] <= a.min(b) && a.max(b) <= knots[k + 1])?;
    let blossom = |last: usize| {
        let mut poles: Vec<Pole> = curve.control_points[k - p..=k].iter().map(|&pole| about(pole, centre)).collect();
        for r in 1..=p {
            let at = if r <= last { b } else { a };
            for i in (r..=p).rev() {
                let (low, high) = (knots[i + k - p], knots[i + 1 + k - r]);
                let share = (at - low) / (high - low);
                poles[i] = std::array::from_fn(|c| poles[i - 1][c] + (poles[i][c] - poles[i - 1][c]) * share);
            }
        }
        poles[p]
    };
    Some((0..=p).map(blossom).collect())
}

fn about(pole: crate::Vec4, centre: Vec3) -> Pole {
    [pole.x - centre.x * pole.w, pole.y - centre.y * pole.w, pole.z - centre.z * pole.w, pole.w]
}

fn over(pole: Pole) -> Vec3 {
    Vec3::new(pole[0] / pole[3], pole[1] / pole[3], pole[2] / pole[3])
}

/// The two halves of a piece, both in its own direction.
fn halves(poles: &[Pole]) -> (Vec<Pole>, Vec<Pole>) {
    let mut row = poles.to_vec();
    let (mut one, mut two) = (vec![row[0]], vec![row[row.len() - 1]]);
    while row.len() > 1 {
        row = row.windows(2).map(|pair| std::array::from_fn(|k| 0.5 * (pair[0][k] + pair[1][k]))).collect();
        one.push(row[0]);
        two.push(row[row.len() - 1]);
    }
    two.reverse();
    (one, two)
}

/// The product of two polynomials in Bernstein form.
fn times(a: &[f64], b: &[f64]) -> Vec<f64> {
    let choose = |n: usize, k: usize| (0..k).fold(1.0, |value, i| value * (n - i) as f64 / (i + 1) as f64);
    let (p, q) = (a.len() - 1, b.len() - 1);
    let mut out = vec![0.0; p + q + 1];
    for (i, x) in a.iter().enumerate() {
        for (j, y) in b.iter().enumerate() {
            out[i + j] += choose(p, i) * choose(q, j) / choose(p + q, i + j) * x * y;
        }
    }
    out
}

