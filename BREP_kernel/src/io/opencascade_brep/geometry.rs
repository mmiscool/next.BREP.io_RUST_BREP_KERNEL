//! The curves and surfaces of the format, evaluated as the file parameterises
//! them, placed by its locations, and turned into exact NURBS over a range.
//!
//! A 2D curve is a [`Curve`] in the plane z = 0. A placed frame keeps its axes
//! as the placement's linear part leaves them (their length is the placement's
//! scale, and a mirror makes them left-handed), so a placed curve or surface
//! has the parameters of the one the file wrote.

use crate::{NurbsCurve, NurbsSurface, Vec3, Vec4};
use std::f64::consts::{FRAC_PI_2, TAU};

/// Largest distance (mm) a fitted curve may lie from the curve it stands for.
pub const FIT_TOLERANCE: f64 = 1e-7;

/// A row-major 3 × 4 placement: p → L p + t.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Affine(pub [[f64; 4]; 3]);

impl Affine {
    pub const IDENTITY: Self = Self([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0]]);

    pub fn vector(&self, v: Vec3) -> Vec3 {
        let row = |r: &[f64; 4]| r[0] * v.x + r[1] * v.y + r[2] * v.z;
        Vec3::new(row(&self.0[0]), row(&self.0[1]), row(&self.0[2]))
    }

    pub fn point(&self, p: Vec3) -> Vec3 {
        self.vector(p).add(Vec3::new(self.0[0][3], self.0[1][3], self.0[2][3]))
    }

    /// `self` after `first`.
    pub fn after(&self, first: &Self) -> Self {
        let mut out = [[0.0; 4]; 3];
        for (i, row) in out.iter_mut().enumerate() {
            for (j, value) in row.iter_mut().enumerate() {
                *value = (0..3).map(|k| self.0[i][k] * first.0[k][j]).sum::<f64>() + if j == 3 { self.0[i][3] } else { 0.0 };
            }
        }
        Self(out)
    }

    fn columns(&self) -> [Vec3; 3] {
        [0, 1, 2].map(|k| Vec3::new(self.0[0][k], self.0[1][k], self.0[2][k]))
    }

    pub fn determinant(&self) -> f64 {
        let [a, b, c] = self.columns();
        a.cross(b).dot(c)
    }

    /// The uniform scale of a rotation, mirror or scaling; `None` for a
    /// placement that shears or scales unevenly, or flattens space.
    pub fn scale(&self) -> Option<f64> {
        let [a, b, c] = self.columns();
        let s = a.length();
        let even = |v: Vec3| (v.length() / s - 1.0).abs() <= 1e-9;
        let square = |v: Vec3, w: Vec3| v.dot(w).abs() <= 1e-9 * s * s;
        (s.is_finite() && s > 1e-12 && even(b) && even(c) && square(a, b) && square(b, c) && square(a, c)).then_some(s)
    }

    pub fn inverse(&self) -> Option<Self> {
        let [a, b, c] = self.columns();
        let det = self.determinant();
        if !(det.is_finite() && det.abs() > 1e-30) {
            return None;
        }
        let rows = [b.cross(c), c.cross(a), a.cross(b)].map(|r| r.scale(1.0 / det));
        let t = Vec3::new(self.0[0][3], self.0[1][3], self.0[2][3]);
        Some(Self(rows.map(|r| [r.x, r.y, r.z, -r.dot(t)])))
    }
}

/// The knots of one direction of a spline: written out by multiplicity, and,
/// for a periodic one, repeated every period.
#[derive(Clone, Debug)]
pub struct Knots {
    pub degree: usize,
    /// All knots, or those of one period (without its last).
    pub flat: Vec<f64>,
    /// The period, and the basis function the first pole belongs to.
    period: Option<(f64, isize)>,
}

impl Knots {
    /// From distinct knots and multiplicities, for `poles` poles.
    pub fn new(degree: usize, runs: &[(f64, usize)], poles: usize, periodic: bool) -> Result<Self, String> {
        if degree == 0 || degree > 25 {
            return Err(format!("a spline has degree {degree}, outside 1 to 25"));
        }
        if runs.len() < 2 || runs.windows(2).any(|w| !(w[0].0 < w[1].0)) {
            return Err("a spline's knots do not increase".into());
        }
        if runs.iter().any(|r| r.1 == 0 || r.1 > degree + 1) {
            return Err(format!("a spline of degree {degree} has a knot of multiplicity outside 1 to {}", degree + 1));
        }
        let total: usize = runs.iter().map(|r| r.1).sum();
        let (first, last) = (runs[0], runs[runs.len() - 1]);
        let write = |runs: &[(f64, usize)]| runs.iter().flat_map(|&(k, m)| std::iter::repeat_n(k, m)).collect::<Vec<_>>();
        if periodic {
            if first.1 != last.1 || first.1 > degree || total - last.1 != poles {
                return Err(format!("a periodic spline's {poles} poles do not match its knots"));
            }
            let shift = first.1 as isize - degree as isize - 1;
            return Ok(Self { degree, flat: write(&runs[..runs.len() - 1]), period: Some((last.0 - first.0, shift)) });
        }
        if total != poles + degree + 1 {
            return Err(format!("a spline of degree {degree} has {poles} poles but {total} knots"));
        }
        let knots = Self { degree, flat: write(runs), period: None };
        let [a, b] = knots.domain();
        if !(a < b) {
            return Err("a spline's knots leave it no range".into());
        }
        Ok(knots)
    }

    pub fn domain(&self) -> [f64; 2] {
        match self.period {
            Some((period, _)) => [self.flat[0], self.flat[0] + period],
            None => [self.flat[self.degree], self.flat[self.flat.len() - 1 - self.degree]],
        }
    }

    pub fn period(&self) -> Option<f64> {
        self.period.map(|p| p.0)
    }

    fn at(&self, i: isize) -> f64 {
        let n = self.flat.len() as isize;
        match self.period {
            Some((period, _)) => self.flat[i.rem_euclid(n) as usize] + period * i.div_euclid(n) as f64,
            None => self.flat[i.clamp(0, n - 1) as usize],
        }
    }

    /// The pole basis function `i` multiplies.
    fn pole(&self, i: isize) -> usize {
        match self.period {
            Some((_, shift)) => (i - shift).rem_euclid(self.flat.len() as isize) as usize,
            None => i as usize,
        }
    }

    /// `k` with knot k ≤ u < knot k+1, or, for the end of a range, the last
    /// non-empty span up to `u`.
    fn span(&self, u: f64, ending: bool) -> isize {
        let n = self.flat.len() as isize;
        let (mut lo, mut hi) = match self.period {
            Some((period, _)) => {
                let turn = ((u - self.flat[0]) / period).floor() as isize;
                ((turn - 1) * n, (turn + 2) * n)
            }
            None => (self.degree as isize, n - 1 - self.degree as isize),
        };
        let below = |k: isize| if ending { self.at(k) < u } else { self.at(k) <= u };
        while hi - lo > 1 {
            let mid = (lo + hi) / 2;
            if below(mid) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        // Past an end whose knots repeat: the nearest span with a length.
        if self.at(lo + 1) <= self.at(lo) && self.period.is_none() {
            let full = |k: &isize| self.at(k + 1) > self.at(*k);
            let (start, end) = (self.degree as isize, n - 1 - self.degree as isize);
            lo = (lo..end).find(full).or_else(|| (start..lo).rev().find(full)).unwrap_or(lo);
        }
        lo
    }

    /// Weights of poles k−p..=k in the polar form of span `k` at `arguments`.
    fn polar(&self, k: isize, arguments: impl Fn(usize) -> f64) -> Vec<f64> {
        let p = self.degree;
        let mut rows: Vec<Vec<f64>> = (0..=p).map(|i| (0..=p).map(|j| f64::from(u8::from(i == j))).collect()).collect();
        for r in 1..=p {
            let u = arguments(r - 1);
            for i in (r..=p).rev() {
                let low = self.at(k - p as isize + i as isize);
                let high = self.at(k + 1 + i as isize - r as isize);
                let s = (u - low) / (high - low);
                for j in 0..=p {
                    rows[i][j] = if s == 0.0 {
                        rows[i - 1][j]
                    } else if s == 1.0 {
                        rows[i][j]
                    } else {
                        rows[i - 1][j] * (1.0 - s) + rows[i][j] * s
                    };
                }
            }
        }
        rows.swap_remove(p)
    }

    fn combine(&self, k: isize, weights: &[f64], poles: &dyn Fn(usize) -> Vec4) -> Vec4 {
        let zero = Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };
        weights
            .iter()
            .enumerate()
            .filter(|(_, w)| **w != 0.0)
            .fold(zero, |sum, (i, w)| sum.add(poles(self.pole(k - self.degree as isize + i as isize)).scale(*w)))
    }

    /// The homogeneous point and derivative at `u`.
    fn evaluate(&self, u: f64, poles: &dyn Fn(usize) -> Vec4) -> (Vec4, Vec4) {
        let k = self.span(u, false);
        let (low, high) = (self.at(k), self.at(k + 1));
        let last = self.degree - 1;
        let ends = [low, high].map(|end| self.combine(k, &self.polar(k, |r| if r == last { end } else { u }), poles));
        let s = (u - low) / (high - low);
        let point = ends[0].scale(1.0 - s).add(ends[1].scale(s));
        (point, ends[1].add(ends[0].scale(-1.0)).scale(self.degree as f64 / (high - low)))
    }

    /// Clamped knots over [a, b], and the poles there as (span, weights) of
    /// these. `None` when that is what these knots are already.
    fn clamped(&self, a: f64, b: f64) -> Result<Option<(Vec<f64>, Vec<(isize, Vec<f64>)>)>, String> {
        let p = self.degree;
        let [d0, d1] = self.domain();
        let slack = 1e-9 * (d1 - d0);
        let (mut a, mut b) = (a, b);
        if self.period.is_none() {
            if a < d0 - slack || b > d1 + slack {
                return Err(format!("a spline is used over [{a}, {b}], outside its range [{d0}, {d1}]"));
            }
            let clamped = self.flat[0] == d0 && self.flat[self.flat.len() - 1] == d1;
            if clamped && a <= d0 + slack && b >= d1 - slack {
                return Ok(None);
            }
            (a, b) = (a.max(d0), b.min(d1));
        }
        if !(b - a > slack.max(1e-14)) {
            return Err(format!("a spline is used over the empty range [{a}, {b}]"));
        }
        if b - a > 64.0 * (d1 - d0) {
            return Err(format!("a periodic spline is used over [{a}, {b}], more than 64 periods"));
        }
        // A knot within a rounding of an end is that end.
        let near = 1e-12 * (d1 - d0);
        let (first, last) = (self.span(a + near, false), self.span(b - near, true));
        let inner: Vec<isize> = (first + 1..=last).collect();
        let mut knots = vec![a; p + 1];
        knots.extend(inner.iter().map(|&i| self.at(i)));
        knots.extend(vec![b; p + 1]);
        // The span of ours each span of the new knots lies in.
        let span_of = |q: usize| if q <= p { first } else { inner[(q - p - 1).min(inner.len() - 1)] };
        let count = knots.len() - p - 1;
        let poles = (0..count)
            .map(|j| {
                let spans: Vec<usize> = (j.max(p)..=(j + p).min(count - 1)).filter(|&q| knots[q] < knots[q + 1]).collect();
                let q = spans[spans.len() / 2];
                let k = if inner.is_empty() { first } else { span_of(q) };
                (k, self.polar(k, |r| knots[j + 1 + r]))
            })
            .collect();
        Ok(Some((knots, poles)))
    }

    /// The poles and clamped knots of [a, b].
    fn over(&self, a: f64, b: f64, poles: &dyn Fn(usize) -> Vec4, count: usize) -> Result<(Vec<f64>, Vec<Vec4>), String> {
        Ok(match self.clamped(a, b)? {
            None => (self.flat.clone(), (0..count).map(poles).collect()),
            Some((knots, rows)) => (knots, rows.iter().map(|(k, w)| self.combine(*k, w, poles)).collect()),
        })
    }
}

fn dehomogenise(point: Vec4, derivative: Vec4) -> (Vec3, Vec3) {
    let p = Vec3::new(point.x, point.y, point.z).scale(1.0 / point.w);
    let d = Vec3::new(derivative.x, derivative.y, derivative.z).sub(p.scale(derivative.w)).scale(1.0 / point.w);
    (p, d)
}

fn place_pole(at: &Affine, c: Vec4) -> Vec4 {
    let p = at.vector(Vec3::new(c.x, c.y, c.z));
    Vec4 { x: p.x + at.0[0][3] * c.w, y: p.y + at.0[1][3] * c.w, z: p.z + at.0[2][3] * c.w, w: c.w }
}

#[derive(Clone, Debug)]
pub enum Curve {
    /// p + u d
    Line { p: Vec3, d: Vec3 },
    /// c + cos u · x + sin u · y (a circle when x and y are as long).
    Ellipse { c: Vec3, x: Vec3, y: Vec3 },
    /// p + u² · x + u · y
    Parabola { p: Vec3, x: Vec3, y: Vec3 },
    /// p + cosh u · x + sinh u · y
    Hyperbola { p: Vec3, x: Vec3, y: Vec3 },
    Spline { knots: Knots, poles: Vec<Vec4> },
    /// base + distance along the unit of base′ × direction
    Offset { base: Box<Curve>, distance: f64, direction: Vec3 },
}

impl Curve {
    pub fn placed(&self, at: &Affine, scale: f64) -> Self {
        let v = |v: &Vec3| at.vector(*v);
        match self {
            Curve::Line { p, d } => Curve::Line { p: at.point(*p), d: v(d) },
            Curve::Ellipse { c, x, y } => Curve::Ellipse { c: at.point(*c), x: v(x), y: v(y) },
            Curve::Parabola { p, x, y } => Curve::Parabola { p: at.point(*p), x: v(x), y: v(y) },
            Curve::Hyperbola { p, x, y } => Curve::Hyperbola { p: at.point(*p), x: v(x), y: v(y) },
            Curve::Spline { knots, poles } => {
                Curve::Spline { knots: knots.clone(), poles: poles.iter().map(|c| place_pole(at, *c)).collect() }
            }
            // A mirror turns a cross product round.
            Curve::Offset { base, distance, direction } => Curve::Offset {
                base: Box::new(base.placed(at, scale)),
                distance: distance * scale * at.determinant().signum(),
                direction: v(direction),
            },
        }
    }

    pub fn evaluate(&self, u: f64) -> Result<(Vec3, Vec3), String> {
        Ok(match self {
            Curve::Line { p, d } => (p.add(d.scale(u)), *d),
            Curve::Ellipse { c, x, y } => {
                let (sin, cos) = u.sin_cos();
                (c.add(x.scale(cos)).add(y.scale(sin)), y.scale(cos).sub(x.scale(sin)))
            }
            Curve::Parabola { p, x, y } => (p.add(x.scale(u * u)).add(y.scale(u)), x.scale(2.0 * u).add(*y)),
            Curve::Hyperbola { p, x, y } => {
                let (sinh, cosh) = (u.sinh(), u.cosh());
                (p.add(x.scale(cosh)).add(y.scale(sinh)), x.scale(sinh).add(y.scale(cosh)))
            }
            Curve::Spline { knots, poles } => {
                let (point, derivative) = knots.evaluate(u, &|i| poles[i]);
                dehomogenise(point, derivative)
            }
            Curve::Offset { base, distance, direction } => {
                let shifted = |u: f64| -> Result<Vec3, String> {
                    let (point, tangent) = base.evaluate(u)?;
                    let side = tangent.cross(*direction).normalized().map_err(|_| "an offset curve's side vanishes".to_string())?;
                    Ok(point.add(side.scale(*distance)))
                };
                // The derivative is only read for an offset of an offset.
                let h = 1e-5 * u.abs().max(1.0);
                (shifted(u)?, shifted(u + h)?.sub(shifted(u - h)?).scale(0.5 / h))
            }
        })
    }

    pub fn point(&self, u: f64) -> Result<Vec3, String> {
        Ok(self.evaluate(u)?.0)
    }

    pub fn period(&self) -> Option<f64> {
        match self {
            Curve::Ellipse { .. } => Some(TAU),
            Curve::Spline { knots, .. } => knots.period(),
            Curve::Offset { base, .. } => base.period(),
            _ => None,
        }
    }

    /// The range of a bounded or closed curve.
    pub fn natural_range(&self) -> Option<[f64; 2]> {
        match self {
            Curve::Ellipse { .. } => Some([0.0, TAU]),
            Curve::Spline { knots, .. } => Some(knots.domain()),
            Curve::Offset { base, .. } => base.natural_range(),
            _ => None,
        }
    }

    /// An offset line or circle as the line or circle it is.
    pub fn simplified(&self) -> Self {
        let Curve::Offset { base, distance, direction } = self else { return self.clone() };
        let base = base.simplified();
        match &base {
            Curve::Line { p, d } => {
                if let Ok(side) = d.cross(*direction).normalized() {
                    return Curve::Line { p: p.add(side.scale(*distance)), d: *d };
                }
            }
            Curve::Ellipse { c, x, y } if is_circle(*x, *y) => {
                let r = x.length();
                let along = x.cross(*y).dot(*direction) / (r * r * direction.length());
                let grown = r + distance * along.signum();
                if (along.abs() - 1.0).abs() <= 1e-12 && grown > 1e-9 {
                    return Curve::Ellipse { c: *c, x: x.scale(grown / r), y: y.scale(grown / r) };
                }
            }
            _ => {}
        }
        Curve::Offset { base: Box::new(base), distance: *distance, direction: *direction }
    }

    /// t → this curve at `start` ± t (`forward` for +), for t over [a, b].
    fn walked(&self, start: f64, forward: bool, [a, b]: [f64; 2]) -> Result<(Self, bool), String> {
        let sign = if forward { 1.0 } else { -1.0 };
        Ok(match self {
            Curve::Line { p, d } => (Curve::Line { p: p.add(d.scale(start)), d: d.scale(sign) }, false),
            Curve::Ellipse { c, x, y } => {
                let (sin, cos) = start.sin_cos();
                let (x, y) = (x.scale(cos).add(y.scale(sin)), y.scale(cos).sub(x.scale(sin)));
                (Curve::Ellipse { c: *c, x, y: y.scale(sign) }, false)
            }
            _ => {
                let ends = [start + sign * a, start + sign * b];
                let (curve, fitted) = self.nurbs(ends[0].min(ends[1]), ends[0].max(ends[1]))?;
                let (mut knots, mut poles) = (curve.knots, curve.control_points);
                if !forward {
                    knots.reverse();
                    poles.reverse();
                }
                // The end runs exactly at the ends.
                let (first, last) = (knots[0], knots[knots.len() - 1]);
                let back = |k: f64| if k == first { a } else if k == last { b } else { sign * (k - start) };
                (Curve::Spline { knots: Knots { degree: curve.degree, flat: knots.into_iter().map(back).collect(), period: None }, poles }, fitted)
            }
        })
    }

    /// The curve over [a, b] as NURBS, and whether it had to be fitted.
    pub fn nurbs(&self, a: f64, b: f64) -> Result<(NurbsCurve, bool), String> {
        let h = |p: Vec3, w: f64| Vec4::from_point(p, w);
        let exact = match self {
            Curve::Line { .. } => NurbsCurve::new(1, vec![a, a, b, b], vec![h(self.point(a)?, 1.0), h(self.point(b)?, 1.0)])?,
            Curve::Ellipse { c, x, y } => {
                let pieces = (((b - a) / FRAC_PI_2 - 1e-9).ceil() as usize).clamp(1, 4096);
                let step = (b - a) / pieces as f64;
                let weight = (0.5 * step).cos();
                let mut knots = vec![a; 3];
                let mut poles = vec![h(self.point(a)?, 1.0)];
                for k in 0..pieces {
                    let (sin, cos) = (a + (k as f64 + 0.5) * step).sin_cos();
                    let end = if k + 1 == pieces { b } else { a + (k + 1) as f64 * step };
                    poles.push(h(c.add(x.scale(cos / weight)).add(y.scale(sin / weight)), weight));
                    poles.push(h(self.point(end)?, 1.0));
                    knots.extend(vec![end; if k + 1 == pieces { 3 } else { 2 }]);
                }
                NurbsCurve::new(2, knots, poles)?
            }
            Curve::Parabola { p, x, y } => {
                let middle = p.add(x.scale(a * b)).add(y.scale(0.5 * (a + b)));
                NurbsCurve::new(2, vec![a, a, a, b, b, b], vec![h(self.point(a)?, 1.0), h(middle, 1.0), h(self.point(b)?, 1.0)])?
            }
            Curve::Hyperbola { p, x, y } => {
                let (m, weight) = (0.5 * (a + b), (0.5 * (b - a)).cosh());
                let middle = p.add(x.scale(m.cosh() / weight)).add(y.scale(m.sinh() / weight));
                NurbsCurve::new(2, vec![a, a, a, b, b, b], vec![h(self.point(a)?, 1.0), h(middle, weight), h(self.point(b)?, 1.0)])?
            }
            Curve::Spline { knots, poles } => {
                let (flat, poles) = knots.over(a, b, &|i| poles[i], poles.len())?;
                NurbsCurve::new(knots.degree, flat, poles)?
            }
            Curve::Offset { .. } => match self.simplified() {
                Curve::Offset { .. } => return Ok((fit(&|u| self.point(u), a, b)?, true)),
                simple => return simple.nurbs(a, b),
            },
        };
        Ok((exact, false))
    }
}

pub fn is_circle(x: Vec3, y: Vec3) -> bool {
    let (a, b) = (x.length(), y.length());
    (a - b).abs() <= 1e-12 * a.max(b)
}

/// A cubic through ever more points of `curve` over [a, b] until it is within
/// [`FIT_TOLERANCE`] of it everywhere between them.
pub fn fit(curve: &dyn Fn(f64) -> Result<Vec3, String>, a: f64, b: f64) -> Result<NurbsCurve, String> {
    let mut worst = f64::INFINITY;
    for level in 4..=12 {
        let n = 1usize << level;
        let at = |k: f64| a + (b - a) * k / n as f64;
        let parameters: Vec<f64> = (0..=n).map(|k| at(k as f64)).collect();
        let points = parameters.iter().map(|&u| curve(u)).collect::<Result<Vec<_>, _>>()?;
        let fitted = crate::interpolate_curve(&points, 3, &parameters)?;
        worst = 0.0f64;
        for k in 0..n {
            for part in [0.25, 0.5, 0.75] {
                let u = at(k as f64 + part);
                worst = worst.max(fitted.evaluate(u)?.sub(curve(u)?).length());
            }
        }
        if worst <= FIT_TOLERANCE {
            return Ok(fitted);
        }
    }
    Err(format!("a curve could not be fitted: {worst:e} mm off with 4097 points"))
}

/// A placed frame; see the module's note on its axes.
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    pub p: Vec3,
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
}

impl Frame {
    fn placed(&self, at: &Affine) -> Self {
        Self { p: at.point(self.p), x: at.vector(self.x), y: at.vector(self.y), z: at.vector(self.z) }
    }

    pub fn left_handed(&self) -> bool {
        self.x.cross(self.y).dot(self.z) < 0.0
    }

    fn around(&self, u: f64) -> Vec3 {
        let (sin, cos) = u.sin_cos();
        self.x.scale(cos).add(self.y.scale(sin))
    }
}

#[derive(Clone, Debug)]
pub enum Surface {
    /// p + u x + v y
    Plane(Frame),
    Cylinder { frame: Frame, radius: f64 },
    /// p + (radius + v sin φ)(cos u x + sin u y) + v cos φ z
    Cone { frame: Frame, radius: f64, angle: f64 },
    Sphere { frame: Frame, radius: f64 },
    Torus { frame: Frame, major: f64, minor: f64 },
    /// curve(u) + v d
    Extrusion { curve: Curve, d: Vec3 },
    /// curve(v) turned by u about the axis
    Revolution { p: Vec3, axis: Vec3, curve: Curve },
    /// poles\[u]\[v]
    Spline { u: Knots, v: Knots, poles: Vec<Vec<Vec4>> },
    /// base + distance along the unit of Su × Sv
    Offset { base: Box<Surface>, distance: f64 },
}

impl Surface {
    pub fn placed(&self, at: &Affine, scale: f64) -> Self {
        match self {
            Surface::Plane(frame) => Surface::Plane(frame.placed(at)),
            Surface::Cylinder { frame, radius } => Surface::Cylinder { frame: frame.placed(at), radius: *radius },
            Surface::Cone { frame, radius, angle } => Surface::Cone { frame: frame.placed(at), radius: *radius, angle: *angle },
            Surface::Sphere { frame, radius } => Surface::Sphere { frame: frame.placed(at), radius: *radius },
            Surface::Torus { frame, major, minor } => Surface::Torus { frame: frame.placed(at), major: *major, minor: *minor },
            Surface::Extrusion { curve, d } => Surface::Extrusion { curve: curve.placed(at, scale), d: at.vector(*d) },
            Surface::Revolution { p, axis, curve } => Surface::Revolution {
                p: at.point(*p),
                // A mirror turns the rotation round.
                axis: at.vector(*axis).scale(at.determinant().signum() / scale),
                curve: curve.placed(at, scale),
            },
            Surface::Spline { u, v, poles } => Surface::Spline {
                u: u.clone(),
                v: v.clone(),
                poles: poles.iter().map(|row| row.iter().map(|c| place_pole(at, *c)).collect()).collect(),
            },
            Surface::Offset { base, distance } => Surface::Offset {
                base: Box::new(base.placed(at, scale)),
                distance: distance * scale * at.determinant().signum(),
            },
        }
    }

    /// Point, ∂u and ∂v.
    pub fn evaluate(&self, u: f64, v: f64) -> Result<(Vec3, Vec3, Vec3), String> {
        // A surface turned about `frame`'s axis: distance from it and height,
        // with their rates in v.
        let turned = |frame: &Frame, rho: f64, height: f64, d_rho: f64, d_height: f64| {
            let out = frame.around(u);
            (
                frame.p.add(out.scale(rho)).add(frame.z.scale(height)),
                frame.around(u + FRAC_PI_2).scale(rho),
                out.scale(d_rho).add(frame.z.scale(d_height)),
            )
        };
        Ok(match self {
            Surface::Plane(f) => (f.p.add(f.x.scale(u)).add(f.y.scale(v)), f.x, f.y),
            Surface::Cylinder { frame, radius } => turned(frame, *radius, v, 0.0, 1.0),
            Surface::Cone { frame, radius, angle } => {
                let (sin, cos) = angle.sin_cos();
                turned(frame, radius + v * sin, v * cos, sin, cos)
            }
            Surface::Sphere { frame, radius } => {
                let (sin, cos) = v.sin_cos();
                turned(frame, radius * cos, radius * sin, -radius * sin, radius * cos)
            }
            Surface::Torus { frame, major, minor } => {
                let (sin, cos) = v.sin_cos();
                turned(frame, major + minor * cos, minor * sin, -minor * sin, minor * cos)
            }
            Surface::Extrusion { curve, d } => {
                let (point, tangent) = curve.evaluate(u)?;
                (point.add(d.scale(v)), tangent, *d)
            }
            Surface::Revolution { p, axis, curve } => {
                let (point, tangent) = curve.evaluate(v)?;
                let arm = point.sub(*p).rotate_about(*axis, u);
                (p.add(arm), axis.cross(arm), tangent.rotate_about(*axis, u))
            }
            Surface::Spline { u: ku, v: kv, poles } => {
                let (point, du) = ku.evaluate(u, &|i| kv.evaluate(v, &|j| poles[i][j]).0);
                let (_, dv) = kv.evaluate(v, &|j| ku.evaluate(u, &|i| poles[i][j]).0);
                let (p, du) = dehomogenise(point, du);
                (p, du, dehomogenise(point, dv).1)
            }
            Surface::Offset { base, distance } => {
                let shifted = |u: f64, v: f64| -> Result<Vec3, String> {
                    let (point, du, dv) = base.evaluate(u, v)?;
                    let normal = du.cross(dv).normalized().map_err(|_| "an offset surface's normal vanishes".to_string())?;
                    Ok(point.add(normal.scale(*distance)))
                };
                let h = 1e-5;
                (
                    shifted(u, v)?,
                    shifted(u + h, v)?.sub(shifted(u - h, v)?).scale(0.5 / h),
                    shifted(u, v + h)?.sub(shifted(u, v - h)?).scale(0.5 / h),
                )
            }
        })
    }

    pub fn point(&self, u: f64, v: f64) -> Result<Vec3, String> {
        Ok(self.evaluate(u, v)?.0)
    }

    /// The offset of an analytic surface as the analytic surface it is.
    pub fn simplified(&self) -> Self {
        let Surface::Offset { base, distance } = self else { return self.clone() };
        let base = base.simplified();
        // Radii are in the frame's own unit, and the normal of a left-handed
        // frame's surface points at its axis.
        let out = |frame: &Frame| distance / frame.x.length() * if frame.left_handed() { -1.0 } else { 1.0 };
        match &base {
            Surface::Plane(f) => {
                if let Ok(normal) = f.x.cross(f.y).normalized() {
                    return Surface::Plane(Frame { p: f.p.add(normal.scale(*distance)), ..*f });
                }
            }
            Surface::Cylinder { frame, radius } if radius + out(frame) > 1e-9 => {
                return Surface::Cylinder { frame: *frame, radius: radius + out(frame) };
            }
            Surface::Cone { frame, radius, angle } => {
                let (sin, cos) = angle.sin_cos();
                let d = out(frame);
                return Surface::Cone {
                    frame: Frame { p: frame.p.sub(frame.z.scale(d * sin)), ..*frame },
                    radius: radius + d * cos,
                    angle: *angle,
                };
            }
            Surface::Sphere { frame, radius } if radius + out(frame) > 1e-9 => {
                return Surface::Sphere { frame: *frame, radius: radius + out(frame) };
            }
            Surface::Torus { frame, major, minor } if minor + out(frame) > 1e-9 => {
                return Surface::Torus { frame: *frame, major: *major, minor: minor + out(frame) };
            }
            _ => {}
        }
        Surface::Offset { base: Box::new(base), distance: *distance }
    }

    /// The spline over the box \[u0, u1] × \[v0, v1] of its parameters.
    pub fn nurbs(&self, [u0, u1]: [f64; 2], [v0, v1]: [f64; 2]) -> Result<NurbsSurface, String> {
        let Surface::Spline { u, v, poles } = self else { return Err("only a spline surface is written as one".into()) };
        let across = poles.iter().map(|row| v.over(v0, v1, &|j| row[j], row.len())).collect::<Result<Vec<_>, _>>()?;
        let knots_v = across[0].0.clone();
        let columns = across[0].1.len();
        let along = (0..columns).map(|j| u.over(u0, u1, &|i| across[i].1[j], poles.len())).collect::<Result<Vec<_>, _>>()?;
        let knots_u = along[0].0.clone();
        let net = (0..along[0].1.len()).map(|i| along.iter().map(|column| column.1[i]).collect()).collect();
        NurbsSurface::new(u.degree, v.degree, knots_u, knots_v, net)
    }

    /// The image of a parameter line of this surface along which only one
    /// parameter changes, on an analytic surface: a line or a circle, with
    /// the parameters of `line`.
    pub fn isoline(&self, line: &Curve, range: [f64; 2]) -> Result<Option<(Curve, bool)>, String> {
        if let Some(curve) = self.round_isoline(line) {
            return Ok(Some((curve, false)));
        }
        let Curve::Line { p, d } = line else { return Ok(None) };
        let unit = |s: f64| (s.abs() - 1.0).abs() <= 1e-15;
        let along_u = match (d.x, d.y) {
            (x, 0.0) if unit(x) => true,
            (0.0, y) if unit(y) => false,
            _ => return Ok(None),
        };
        let forward = d.x + d.y > 0.0;
        Ok(match self {
            Surface::Extrusion { curve, d: sweep } if along_u => {
                let up = sweep.scale(p.y);
                let moved = Affine([[1.0, 0.0, 0.0, up.x], [0.0, 1.0, 0.0, up.y], [0.0, 0.0, 1.0, up.z]]);
                Some(curve.placed(&moved, 1.0).walked(p.x, forward, range)?)
            }
            Surface::Extrusion { curve, d: sweep } => {
                Some((Curve::Line { p: curve.point(p.x)?.add(sweep.scale(p.y)), d: sweep.scale(d.y) }, false))
            }
            Surface::Revolution { p: base, axis, curve } if along_u => {
                let point = curve.point(p.y)?;
                let centre = base.add(axis.scale(point.sub(*base).dot(*axis)));
                let x = point.sub(centre);
                if x.length() <= FIT_TOLERANCE {
                    return Ok(None);
                }
                Some(Curve::Ellipse { c: centre, x, y: axis.cross(x) }.walked(p.x, forward, range)?)
            }
            Surface::Revolution { p: base, axis, curve } => {
                let [x, y, z] = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)].map(|v| v.rotate_about(*axis, p.x));
                let o = base.sub(base.rotate_about(*axis, p.x));
                let turned = Affine([[x.x, y.x, z.x, o.x], [x.y, y.y, z.y, o.y], [x.z, y.z, z.z, o.z]]);
                Some(curve.placed(&turned, 1.0).walked(p.y, forward, range)?)
            }
            Surface::Spline { u, v, poles } => {
                let row = if along_u {
                    let poles = poles.iter().map(|row| v.evaluate(p.y, &|j| row[j]).0).collect();
                    Curve::Spline { knots: u.clone(), poles }
                } else {
                    let poles = (0..poles[0].len()).map(|j| u.evaluate(p.x, &|i| poles[i][j]).0).collect();
                    Curve::Spline { knots: v.clone(), poles }
                };
                Some(row.walked(if along_u { p.x } else { p.y }, forward, range)?)
            }
            _ => None,
        })
    }

    /// [`Self::isoline`] on a cylinder, cone, sphere or torus.
    fn round_isoline(&self, line: &Curve) -> Option<Curve> {
        let Curve::Line { p, d } = line else { return None };
        // Only a unit step keeps an angle an angle.
        let unit = |s: f64| (s.abs() - 1.0).abs() <= 1e-15;
        let (frame, rho, height) = match self {
            Surface::Cylinder { frame, radius } => (frame, *radius, p.y),
            Surface::Cone { frame, radius, angle } => (frame, radius + p.y * angle.sin(), p.y * angle.cos()),
            Surface::Sphere { frame, radius } => (frame, radius * p.y.cos(), radius * p.y.sin()),
            Surface::Torus { frame, major, minor } => (frame, major + minor * p.y.cos(), minor * p.y.sin()),
            _ => return None,
        };
        if d.y == 0.0 && unit(d.x) {
            let c = frame.p.add(frame.z.scale(height));
            return Some(Curve::Ellipse { c, x: frame.around(p.x).scale(rho), y: frame.around(p.x + FRAC_PI_2).scale(rho * d.x) });
        }
        if d.x != 0.0 {
            return None;
        }
        let out = frame.around(p.x);
        let (centre, radius) = match self {
            Surface::Sphere { radius, .. } => (frame.p, *radius),
            Surface::Torus { major, minor, .. } => (frame.p.add(out.scale(*major)), *minor),
            _ => {
                let (point, _, dv) = self.evaluate(p.x, p.y).ok()?;
                return Some(Curve::Line { p: point, d: dv.scale(d.y) });
            }
        };
        if !unit(d.y) {
            return None;
        }
        let (sin, cos) = p.y.sin_cos();
        let x = out.scale(cos).add(frame.z.scale(sin)).scale(radius);
        let y = frame.z.scale(cos).sub(out.scale(sin)).scale(radius * d.y);
        Some(Curve::Ellipse { c: centre, x, y })
    }
}
