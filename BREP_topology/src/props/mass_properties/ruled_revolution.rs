//! Area of fully covered tensor cells on a certified rational revolution strip.
//! The base volume and moment quadrature has already run before this is asked.
use crate::env_read::Mode;
use crate::{NurbsSurface, Vec4};
use std::ops::{Add, Div, Mul, Sub};

pub(super) fn mode() -> Mode {
    crate::mode_switch!("BREP_MASS_RULED_REVOLUTION_AREA", true)
}

// The normal residual uses half the cell budget. The other half covers
// rounding in the area formula, including the narrow but nonzero angle case.
const CELL_RELATIVE_BAR: f64 = 1e-9;
const METRIC_SPREAD: f64 = 2e-12;

#[derive(Clone, Copy)]
struct Interval {
    lo: f64,
    hi: f64,
}

impl Interval {
    fn from(value: f64) -> Self {
        Self { lo: value, hi: value }
    }

    fn enclose(lo: f64, hi: f64) -> Self {
        if lo.is_nan() || hi.is_nan() {
            return Self { lo: f64::NEG_INFINITY, hi: f64::INFINITY };
        }
        Self { lo: lo.next_down(), hi: hi.next_up() }
    }

    fn abs_max(self) -> f64 {
        self.lo.abs().max(self.hi.abs())
    }

    fn sqrt(self) -> Self {
        Self::enclose(self.lo.max(0.0).sqrt(), self.hi.sqrt())
    }

    fn positive(self) -> bool {
        self.lo > 0.0 && self.hi.is_finite() && self.lo <= self.hi
    }

    fn tight_value(self) -> Option<f64> {
        (self.positive() && self.hi - self.lo <= METRIC_SPREAD * self.lo)
            .then(|| self.lo + (self.hi - self.lo) * 0.5)
    }

    fn square(self) -> Self {
        let high = self.abs_max();
        let low = if self.lo <= 0.0 && self.hi >= 0.0 {
            0.0
        } else {
            self.lo.abs().min(self.hi.abs())
        };
        Self::enclose(low * low, high * high)
    }
}

impl Add for Interval {
    type Output = Self;
    fn add(self, other: Self) -> Self {
        Self::enclose(self.lo + other.lo, self.hi + other.hi)
    }
}

impl Sub for Interval {
    type Output = Self;
    fn sub(self, other: Self) -> Self {
        Self::enclose(self.lo - other.hi, self.hi - other.lo)
    }
}

impl Mul for Interval {
    type Output = Self;
    fn mul(self, other: Self) -> Self {
        let products = [
            self.lo * other.lo, self.lo * other.hi,
            self.hi * other.lo, self.hi * other.hi,
        ];
        if !products.iter().all(|product| product.is_finite()) {
            return Self { lo: f64::NEG_INFINITY, hi: f64::INFINITY };
        }
        Self::enclose(
            products.into_iter().fold(f64::INFINITY, f64::min),
            products.into_iter().fold(f64::NEG_INFINITY, f64::max),
        )
    }
}

impl Div for Interval {
    type Output = Self;
    fn div(self, other: Self) -> Self {
        if !other.positive() {
            return Self { lo: f64::NEG_INFINITY, hi: f64::INFINITY };
        }
        self * Self::enclose(1.0 / other.hi, 1.0 / other.lo)
    }
}

type Point = [Interval; 3];
type Net = [[[Interval; 4]; 2]; 3];

fn add(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[i] + b[i])
}

fn sub(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[i] - b[i])
}

fn scale(a: Point, weight: Interval) -> Point {
    a.map(|value| value * weight)
}

fn dot(a: Point, b: Point) -> Interval {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[(i + 1) % 3] * b[(i + 2) % 3] - a[(i + 2) % 3] * b[(i + 1) % 3])
}

fn length(a: Point) -> Interval {
    (a[0].square() + a[1].square() + a[2].square()).sqrt()
}

fn coordinates(pole: Vec4) -> Point {
    [pole.x, pole.y, pole.z].map(Interval::from)
}

fn cartesian(pole: Vec4) -> Point {
    coordinates(pole).map(|value| value / Interval::from(pole.w))
}

fn homogeneous(point: Point, weight: Interval) -> [Interval; 4] {
    [point[0] * weight, point[1] * weight, point[2] * weight, weight]
}

/// Bounds for the norm of a numerator and the absolute value of a weight,
/// both for the value and for the derivatives in the unit Bézier square.
/// Bernstein values are convex combinations of their coefficients.
fn bounds(net: &Net, quantity: impl Fn([Interval; 4]) -> Interval) -> [Interval; 3] {
    let max = |a: Interval, b: Interval| Interval::from(a.hi.max(b.abs_max()));
    let mut result = [Interval::from(0.0); 3];
    for (i, row) in net.iter().enumerate() {
        for (j, control) in row.iter().enumerate() {
            result[0] = max(result[0], quantity(*control));
            if i < 2 {
                let derivative = std::array::from_fn(|k| {
                    Interval::from(2.0) * (net[i + 1][j][k] - control[k])
                });
                result[1] = max(result[1], quantity(derivative));
            }
            if j == 0 {
                let derivative = std::array::from_fn(|k| net[i][1][k] - control[k]);
                result[2] = max(result[2], quantity(derivative));
            }
        }
    }
    result
}

fn normal_bound(actual: &Net, ideal: &Net, ideal_norms: [Interval; 3]) -> Interval {
    let delta = std::array::from_fn(|i| std::array::from_fn(|j| {
        std::array::from_fn(|k| actual[i][j][k] - ideal[i][j][k])
    }));
    let [position, du, dv] = bounds(&delta, |p| length([p[0], p[1], p[2]]));
    let [weight, weight_u, weight_v] = bounds(&delta, |p| p[3]);
    let [_, actual_weight_u, actual_weight_v] = bounds(actual, |p| p[3]);
    let weight_floor = actual.iter().flatten().map(|p| p[3].lo).fold(f64::INFINITY, f64::min);
    let weight_floor = Interval::from(weight_floor);
    let [ideal_position, ideal_u, ideal_v] = ideal_norms;
    // F = P/W for the original surface and G = Q/V for the reference.
    // W(F-G) = P-Q-G(W-V). Differentiate that relation in each direction.
    let position = (position + ideal_position * weight) / weight_floor;
    let du = (du + ideal_position * weight_u + position * actual_weight_u + ideal_u * weight) / weight_floor;
    let dv = (dv + ideal_position * weight_v + position * actual_weight_v + ideal_v * weight) / weight_floor;
    du * ideal_v + ideal_u * dv + du * dv
}

struct Span {
    u: [f64; 2],
    cosine: f64,
    sine: f64,
    radii: [f64; 2],
    slant: f64,
}

impl Span {
    fn prove(u: [f64; 2], poles: [[Vec4; 2]; 3]) -> Option<Self> {
        if !poles.iter().all(|row| {
            row[0].w > 0.0 && row[0].w == row[1].w &&
                row.iter().all(|p| [p.x, p.y, p.z, p.w].into_iter().all(f64::is_finite))
        }) {
            return None;
        }
        // The first meridian end defines the candidate's arc; the second end
        // must lie on the same angular chart and coaxial with it. All proof
        // coordinates are shifted to the first pole before bounding errors.
        let origin = cartesian(poles[0][0]);
        let points = poles.map(|row| row.map(|pole| sub(cartesian(pole), origin)));
        let half = Interval::from(0.5);
        let chord = sub(points[2][0], points[0][0]);
        let chord_length = length(chord);
        let half_chord = chord_length * half;
        let along = scale(chord, Interval::from(1.0) / chord_length);
        let midpoint = scale(add(points[0][0], points[2][0]), half);
        let offset = sub(points[1][0], midpoint);
        let bisector = sub(offset, scale(along, dot(offset, along)));
        let sag = length(bisector);
        let radial = scale(bisector, Interval::from(1.0) / sag);
        let axis = cross(radial, along);
        let centre_distance = half_chord.square() / sag;
        let radius = (half_chord.square() + centre_distance.square()).sqrt();
        let cosine = centre_distance / radius;
        let sine = half_chord / radius;
        // The real reference arc has positive weights and at most a quarter
        // turn plus round-off. A small aperture or a pole remains on Gauss.
        if cosine.lo < 0.70710678118 || sine.lo < 1.0 / 64.0 || cosine.hi >= 1.0 {
            return None;
        }
        let centre = sub(midpoint, scale(radial, centre_distance));
        let other_midpoint = scale(add(points[0][1], points[2][1]), half);
        let shift = sub(other_midpoint, midpoint);
        let height = dot(shift, axis);
        let other_radius = (centre_distance + dot(shift, radial)) / cosine;
        if !(other_radius.positive() && radius.positive()
            && radius.hi <= 64.0 * other_radius.lo && other_radius.hi <= 64.0 * radius.lo)
        {
            return None;
        }
        let slant = (height.square() + (other_radius - radius).square()).sqrt();
        let radii = [radius, other_radius];
        let origins = [centre, add(centre, scale(axis, height))];
        let ends_axis = scale(radial, cosine);
        let chord_axis = scale(along, sine);
        let directions = [sub(ends_axis, chord_axis), scale(radial, Interval::from(1.0) / cosine),
                          add(ends_axis, chord_axis)];
        let weights = [Interval::from(1.0), cosine, Interval::from(1.0)];
        let ideal = std::array::from_fn(|i| std::array::from_fn(|j| {
            homogeneous(add(origins[j], scale(directions[i], radii[j])), weights[i])
        }));
        let weight_scale = Interval::from(1.0) / Interval::from(poles[0][0].w);
        let actual = poles.map(|row| row.map(|pole| {
            let weight = Interval::from(pole.w);
            let p = scale(sub(coordinates(pole), scale(origin, weight)), weight_scale);
            [p[0], p[1], p[2], weight * weight_scale]
        }));
        let max_radius = Interval::from(radius.hi.max(other_radius.hi));
        let min_radius = Interval::from(radius.lo.min(other_radius.lo));
        let position_bound = length(centre) + Interval::from(height.abs_max()) + max_radius;
        // For the unit quadratic arc, s <= dtheta/dt <= 2*s/c².
        // Its meridian derivative has constant magnitude slant.
        let angular = Interval::from(2.0) * sine / cosine.square();
        let error = normal_bound(&actual, &ideal, [position_bound, max_radius * angular, slant]);
        let area_floor = min_radius * slant * sine;
        if !error.hi.is_finite() || !(area_floor.positive() && error.hi <= area_floor.lo * (CELL_RELATIVE_BAR * 0.5)) {
            return None;
        }
        Some(Self {
            u,
            cosine: cosine.tight_value()?,
            sine: sine.tight_value()?,
            radii: [radius.tight_value()?, other_radius.tight_value()?],
            slant: slant.tight_value()?,
        })
    }

    fn area(&self, cell: [f64; 4], v: [f64; 2]) -> Option<f64> {
        let [u0, u1, v0, v1] = cell;
        if !(self.u[0] <= u0 && u0 < u1 && u1 <= self.u[1] && v[0] <= v0 && v0 < v1 && v1 <= v[1]) {
            return None;
        }
        let u_width = self.u[1] - self.u[0];
        let v_width = v[1] - v[0];
        let a = 2.0 * ((u0 - self.u[0]) / u_width) - 1.0;
        let b = 2.0 * ((u1 - self.u[0]) / u_width) - 1.0;
        let step = 2.0 * ((u1 - u0) / u_width);
        let meridian_step = (v1 - v0) / v_width;
        if !(step >= 2.0_f64.powi(-30) && meridian_step >= 2.0_f64.powi(-30)) {
            return None;
        }
        let sum = 1.0 + self.cosine;
        let diff = self.cosine - 1.0;
        // With x=2t-1 the arc's two homogeneous radial coordinates are
        // (sum+diff*x²)/2 and sine*x. Factor the cross product so the angle
        // of a tiny cell never subtracts nearly equal angular coordinates.
        let first = 0.5 * (sum + diff * a * a);
        let second = 0.5 * (sum + diff * b * b);
        let cross = 0.5 * self.sine * step * (sum - diff * a * b);
        let dot = first * second + (self.sine * a) * (self.sine * b);
        let angle = cross.atan2(dot);
        let midpoint = ((v0 - v[0]) / v_width + (v1 - v[0]) / v_width) * 0.5;
        let radius = self.radii[0] * (1.0 - midpoint) + self.radii[1] * midpoint;
        let area = angle * radius * (self.slant * meridian_step);
        // Section inputs are bounded to METRIC_SPREAD and angular coordinates
        // have norm >= 0.7. The factored positive cross and weighted radius
        // avoid near subtraction. Exclude underflow and degenerate domains.
        (step.is_finite() && cross > f64::MIN_POSITIVE && area >= f64::MIN_POSITIVE && area.is_finite())
            .then_some(area)
    }
}

struct Strip {
    v: [f64; 2],
    spans: Vec<Span>,
}

impl Strip {
    fn prove(surface: &NurbsSurface) -> Option<Self> {
        let [v0, v1] = surface.domain_v().ok()?;
        if (surface.degree_u, surface.degree_v) != (2, 1)
            || surface.knots_v != [v0, v0, v1, v1]
            || !(v1 > v0 && (v1 - v0).is_finite())
            || surface.knots_u.len() != surface.control_points.len() + 3
            || surface.control_points.iter().any(|row| row.len() != 2)
        {
            return None;
        }
        let mut spans = Vec::new();
        let knots = &surface.knots_u;
        for i in 2..surface.control_points.len() {
            let [lo, hi] = [knots[i], knots[i + 1]];
            // A quadratic span is itself Bézier when both boundary knots
            // have multiplicity at least two.
            if !(lo < hi && (hi - lo).is_finite() && knots[i - 1] == lo && knots[i + 2] == hi) {
                continue;
            }
            let poles = std::array::from_fn(|j| {
                let row = &surface.control_points[i - 2 + j];
                [row[0], row[1]]
            });
            if let Some(span) = Span::prove([lo, hi], poles) {
                spans.push(span);
            }
        }
        (!spans.is_empty()).then_some(Self { v: [v0, v1], spans })
    }

    fn area(&self, cell: [f64; 4]) -> Option<f64> {
        let index = self.spans.partition_point(|span| span.u[1] <= cell[0]);
        self.spans.get(index)?.area(cell, self.v)
    }
}

#[derive(Default)]
pub(super) struct AreaReader {
    strip: Option<Option<Strip>>,
    cells: usize,
    disagreements: usize,
    max_relative: f64,
}

impl AreaReader {
    pub(super) fn area(&mut self, surface: &NurbsSurface, cell: [f64; 4]) -> Option<f64> {
        let area = self.strip.get_or_insert_with(|| Strip::prove(surface)).as_ref()?.area(cell)?;
        self.cells += 1;
        Some(area)
    }

    pub(super) fn compare(&mut self, candidate: f64, reference: f64) {
        let relative = (candidate - reference).abs() / reference.abs();
        if !relative.is_finite() || relative > CELL_RELATIVE_BAR {
            self.disagreements += 1;
        }
        self.max_relative = self.max_relative.max(relative);
    }

    pub(super) fn report(&self, mode: Mode) {
        if self.cells != 0 && (mode == Mode::Check || crate::switch!("BREP_DEBUG_FALLBACK_FIRES", false)) {
            eprintln!(
                "mass.ruled_revolution_area cells={} disagreements={} max_relative={:.9e}",
                self.cells, self.disagreements, self.max_relative,
            );
        }
    }
}

