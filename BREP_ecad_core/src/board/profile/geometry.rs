use super::{ProfileEdge, ProfilePoint, ProfileSegment};
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::ops::{Add, Mul, Sub};

// The board drawing limit is 100 m as in the legacy model. The new ring's
// coordinates are a thousand times finer than the rest of the board.
const LIMIT: u64 = 100_000_000_000;
// Round-off allowance for predicates on the nanometre grid.
const EPS: f64 = 0.125;

#[derive(Clone, Copy, Debug, PartialEq, serde::Deserialize, serde::Serialize)]
pub(in crate::board) struct Vec2 {
    pub(in crate::board) x: f64,
    pub(in crate::board) y: f64,
}

impl Vec2 {
    pub(super) fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    fn dot(self, p: Self) -> f64 {
        self.x * p.x + self.y * p.y
    }

    fn cross(self, p: Self) -> f64 {
        self.x * p.y - self.y * p.x
    }

    fn length(self) -> f64 {
        self.x.hypot(self.y)
    }

    fn perpendicular(self) -> Self {
        Self::new(-self.y, self.x)
    }

    fn angle(self) -> f64 {
        self.y.atan2(self.x)
    }
}

impl From<ProfilePoint> for Vec2 {
    fn from(p: ProfilePoint) -> Self {
        Self::new(p.x as f64, p.y as f64)
    }
}

impl Add for Vec2 {
    type Output = Self;

    fn add(self, p: Self) -> Self {
        Self::new(self.x + p.x, self.y + p.y)
    }
}

impl Sub for Vec2 {
    type Output = Self;

    fn sub(self, p: Self) -> Self {
        Self::new(self.x - p.x, self.y - p.y)
    }
}

impl Mul<f64> for Vec2 {
    type Output = Self;

    fn mul(self, scale: f64) -> Self {
        Self::new(self.x * scale, self.y * scale)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Deserialize, serde::Serialize)]
pub(super) enum Curve {
    Line(Vec2, Vec2),
    Arc(Arc),
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Deserialize, serde::Serialize)]
pub(super) struct Arc {
    start: Vec2,
    through: Vec2,
    end: Vec2,
    center: Vec2,
    radius: f64,
    angle: f64,
    sweep: f64,
}

impl TryFrom<ProfileEdge> for Curve {
    type Error = &'static str;

    fn try_from(edge: ProfileEdge) -> Result<Self, Self::Error> {
        let [a, b] = edge.endpoints();
        let [start, end] = [a.into(), b.into()];
        if a == b {
            return Err("has coincident endpoints");
        }
        let curve = match edge {
            ProfileEdge::Line { .. } => Self::Line(start, end),
            ProfileEdge::Arc { through, .. } => {
                // Form the circle determinant with exact integer differences.
                // Relative coordinates also avoid losing precision to the board's origin.
                let v = [
                    i128::from(through.x) - i128::from(a.x),
                    i128::from(through.y) - i128::from(a.y),
                ];
                let w = [
                    i128::from(b.x) - i128::from(a.x),
                    i128::from(b.y) - i128::from(a.y),
                ];
                if [a, through, b]
                    .iter()
                    .any(|p| p.x.unsigned_abs() > LIMIT || p.y.unsigned_abs() > LIMIT)
                {
                    return Err("lies outside the board drawing area");
                }
                let cross = v[0] * w[1] - v[1] * w[0];
                if cross == 0 {
                    return Err("needs three non-collinear arc points");
                }
                let vv = v[0] * v[0] + v[1] * v[1];
                let ww = w[0] * w[0] + w[1] * w[1];
                let center_delta = Vec2::new(
                    (vv * w[1] - ww * v[1]) as f64 / (2 * cross) as f64,
                    (v[0] * ww - w[0] * vv) as f64 / (2 * cross) as f64,
                );
                let center = start + center_delta;
                let radius = center_delta.length();
                // Very nearly collinear points can imply a circle whose center
                // cannot be evaluated at the file's coordinate precision.
                if radius * f64::EPSILON > EPS / 8. {
                    return Err("needs an arc center resolvable on the board coordinate grid");
                }
                let from = center_delta * -1.;
                let to = end - center;
                let direction = cross.signum() as f64;
                let sweep =
                    direction * (direction * from.cross(to).atan2(from.dot(to))).rem_euclid(TAU);
                Self::Arc(Arc {
                    start,
                    through: through.into(),
                    end,
                    center,
                    radius,
                    angle: from.angle(),
                    sweep,
                })
            }
        };
        if curve
            .bounds()
            .iter()
            .any(|p| p.x.abs().max(p.y.abs()) > LIMIT as f64 + EPS)
        {
            return Err("lies outside the board drawing area");
        }
        Ok(curve)
    }
}

impl Curve {
    pub(super) fn segment(self) -> ProfileSegment {
        let point = |p: Vec2| [p.x, p.y];
        let (start, end) = (point(self.start()), point(self.end()));
        match self {
            Self::Line(..) => ProfileSegment::Line { start, end },
            Self::Arc(arc) => ProfileSegment::Arc {
                start,
                end,
                center: point(arc.center),
                sweep: arc.sweep,
            },
        }
    }

    pub(super) fn start(self) -> Vec2 {
        match self {
            Self::Line(a, _) => a,
            Self::Arc(arc) => arc.start,
        }
    }

    pub(super) fn end(self) -> Vec2 {
        match self {
            Self::Line(_, b) => b,
            Self::Arc(arc) => arc.end,
        }
    }

    pub(super) fn at(self, t: f64) -> Vec2 {
        if t == 0. {
            return self.start();
        }
        if t == 1. {
            return self.end();
        }
        match self {
            Self::Line(a, b) => a + (b - a) * t,
            Self::Arc(arc) => arc.center + arc.radial(t) * arc.radius,
        }
    }

    pub(super) fn parameter(self, p: Vec2) -> f64 {
        if (p - self.start()).length() <= EPS {
            return 0.;
        }
        if (p - self.end()).length() <= EPS {
            return 1.;
        }
        match self {
            Self::Line(a, b) => {
                let d = b - a;
                ((p - a).dot(d) / d.dot(d)).clamp(0., 1.)
            }
            Self::Arc(arc) => {
                (arc.offset((p - arc.center).angle()) / arc.sweep.abs()).clamp(0., 1.)
            }
        }
    }

    pub(super) fn normal(self, t: f64) -> Vec2 {
        match self {
            Self::Line(a, b) => (b - a).perpendicular() * (1. / (b - a).length()),
            Self::Arc(arc) => arc.radial(t) * -arc.sweep.signum(),
        }
    }

    pub(super) fn trimmed(self, from: f64, to: f64) -> Self {
        let start = self.at(from);
        let end = self.at(to);
        match self {
            Self::Line(_, _) => Self::Line(start, end),
            Self::Arc(arc) => Self::Arc(Arc {
                start,
                through: self.at((from + to) * 0.5),
                end,
                angle: arc.angle + arc.sweep * from,
                sweep: arc.sweep * (to - from),
                ..arc
            }),
        }
    }

    /// Supporting curves of a line or arc's distance-offset boundary. Their
    /// exposed portions are selected against the full board domain by refill.
    pub(super) fn offset_curves(self, gap: f64) -> Vec<Self> {
        if gap == 0. {
            return vec![self];
        }
        let mut offsets = Vec::new();
        match self {
            Self::Line(a, b) => {
                let n = self.normal(0.) * gap;
                offsets.extend([Self::Line(a + n, b + n), Self::Line(a - n, b - n)]);
            }
            Self::Arc(arc) => {
                for radius in [arc.radius - gap, arc.radius + gap]
                    .into_iter()
                    .filter(|r| *r > 0.)
                {
                    offsets.push(Self::Arc(Arc::new(
                        arc.center, radius, arc.angle, arc.sweep,
                    )));
                }
            }
        }
        for endpoint in [self.start(), self.end()] {
            offsets.extend([
                Self::Arc(Arc::new(endpoint, gap, 0., PI)),
                Self::Arc(Arc::new(endpoint, gap, PI, PI)),
            ]);
        }
        offsets
    }

    pub(super) fn bounds(self) -> [Vec2; 2] {
        let [a, b] = [self.start(), self.end()];
        let mut lo = Vec2::new(a.x.min(b.x), a.y.min(b.y));
        let mut hi = Vec2::new(a.x.max(b.x), a.y.max(b.y));
        if let Self::Arc(arc) = self {
            for (angle, radial) in [
                (0., Vec2::new(1., 0.)),
                (FRAC_PI_2, Vec2::new(0., 1.)),
                (PI, Vec2::new(-1., 0.)),
                (-FRAC_PI_2, Vec2::new(0., -1.)),
            ] {
                if arc.covers_angle(angle) {
                    let p = arc.center + radial * arc.radius;
                    lo = Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
                    hi = Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
                }
            }
        }
        [lo, hi]
    }

    pub(super) fn leftmost(self) -> Vec2 {
        if let Self::Arc(arc) = self
            && arc.covers_angle(PI)
        {
            return Vec2::new(arc.center.x - arc.radius, arc.center.y);
        }
        let (a, b) = (self.start(), self.end());
        if [a.x, a.y] < [b.x, b.y] { a } else { b }
    }

    pub(super) fn area_twice(self, origin: Vec2) -> f64 {
        let chord = (self.start() - origin).cross(self.end() - origin);
        if let Self::Arc(arc) = self {
            let t = arc.sweep;
            let segment = if t.abs() < 1e-3 {
                t.powi(3) * (1. - t * t / 20.) / 6.
            } else {
                t - t.sin()
            };
            chord + arc.radius * arc.radius * segment
        } else {
            chord
        }
    }

    pub(super) fn distance(self, p: Vec2) -> f64 {
        match self {
            Self::Line(a, b) => {
                let d = b - a;
                let t = ((p - a).dot(d) / d.dot(d)).clamp(0., 1.);
                (p - (a + d * t)).length()
            }
            Self::Arc(arc) => {
                let v = p - arc.center;
                if arc.covers_angle(v.angle()) {
                    (v.length() - arc.radius).abs()
                } else {
                    (p - arc.start).length().min((p - arc.end).length())
                }
            }
        }
    }

    pub(super) fn distance_to_segment(self, a: Vec2, b: Vec2) -> f64 {
        let delta = b - a;
        let len = delta.length();
        if len == 0. {
            return self.distance(a);
        }
        let line = Self::Line(a, b);
        if self.touches(line, std::iter::empty()) {
            return 0.;
        }
        let mut distance = self
            .distance(a)
            .min(self.distance(b))
            .min(line.distance(self.start()))
            .min(line.distance(self.end()));
        // An interior minimum between a line and an arc can only be on a
        // radius normal to the line. The two candidates share the same foot.
        if let Self::Arc(arc) = self {
            let unit = delta * (1. / len);
            let t = (arc.center - a).dot(unit);
            if (0. ..=len).contains(&t) {
                let normal = unit.perpendicular();
                let foot = a + unit * t;
                for direction in [normal, normal * -1.] {
                    if arc.covers_angle(direction.angle()) {
                        let point = arc.center + direction * arc.radius;
                        distance = distance.min((foot - point).length());
                    }
                }
            }
        }
        distance
    }

    pub(super) fn gap(self, other: Self) -> f64 {
        let (a, b) = match (self, other) {
            (Self::Line(a, b), other) => return other.distance_to_segment(a, b),
            (this, Self::Line(a, b)) => return this.distance_to_segment(a, b),
            (Self::Arc(a), Self::Arc(b)) => (a, b),
        };
        if self.touches(other, std::iter::empty()) {
            return 0.;
        }
        let mut gap = self
            .distance(other.start())
            .min(self.distance(other.end()))
            .min(other.distance(self.start()))
            .min(other.distance(self.end()));
        // At an interior minimum, the two radii and the line of centres are parallel.
        let axis = (b.center - a.center).angle();
        for first in [axis, axis + PI] {
            if a.covers_angle(first) {
                for second in [axis, axis + PI] {
                    if b.covers_angle(second) {
                        let at = |arc: Arc, angle: f64| {
                            arc.center + Vec2::new(angle.cos(), angle.sin()) * arc.radius
                        };
                        gap = gap.min((at(a, first) - at(b, second)).length());
                    }
                }
            }
        }
        gap
    }

    pub(super) fn valid(self) -> bool {
        let bounded = |p: Vec2| p.x.abs() <= LIMIT as f64 && p.y.abs() <= LIMIT as f64;
        bounded(self.start())
            && bounded(self.end())
            && (self.end() - self.start()).length() > EPS
            && match self {
                Self::Line(..) => true,
                Self::Arc(arc) => {
                    arc.radius.is_finite()
                        && arc.radius > EPS
                        && arc.angle.is_finite()
                        && arc.sweep.abs() > 0.
                        && arc.sweep.abs() < TAU
                        && [(0., arc.start), (0.5, arc.through), (1., arc.end)]
                            .iter()
                            .all(|&(t, point)| {
                                bounded(point)
                                    && (arc.center + arc.radial(t) * arc.radius - point).length()
                                        <= EPS
                            })
                }
            }
    }

    pub(super) fn ray_crossings(self, p: Vec2) -> usize {
        match self {
            Self::Line(a, b) => usize::from(
                (a.y > p.y) != (b.y > p.y) && p.x < a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y),
            ),
            Self::Arc(arc) => arc.ray_crossings(p),
        }
    }

    pub(super) fn touches(self, other: Self, joins: impl Iterator<Item = Vec2> + Clone) -> bool {
        self.visit_contacts(other, |p| !joins.clone().any(|q| (p - q).length() <= EPS))
    }

    /// Visit contact points. A true return from the visitor ends the search.
    pub(super) fn visit_contacts(self, other: Self, contact: impl FnMut(Vec2) -> bool) -> bool {
        let [a, b] = self.bounds();
        let [c, d] = other.bounds();
        if b.x + EPS < c.x || d.x + EPS < a.x || b.y + EPS < c.y || d.y + EPS < a.y {
            return false;
        }
        match (self, other) {
            (Self::Line(a, b), Self::Line(c, d)) => line_line(a, b, c, d, contact),
            (Self::Line(a, b), Self::Arc(arc)) | (Self::Arc(arc), Self::Line(a, b)) => {
                line_arc(a, b, arc, contact)
            }
            (Self::Arc(a), Self::Arc(b)) => arc_arc(a, b, contact),
        }
    }
}

impl Arc {
    fn new(center: Vec2, radius: f64, angle: f64, sweep: f64) -> Self {
        let at = |theta: f64| center + Vec2::new(theta.cos(), theta.sin()) * radius;
        Self {
            start: at(angle),
            through: at(angle + sweep * 0.5),
            end: at(angle + sweep),
            center,
            radius,
            angle,
            sweep,
        }
    }

    fn radial(self, t: f64) -> Vec2 {
        let angle = self.angle + self.sweep * t;
        Vec2::new(angle.cos(), angle.sin())
    }

    fn offset(self, angle: f64) -> f64 {
        ((angle - self.angle) * self.sweep.signum()).rem_euclid(TAU)
    }

    fn covers_angle(self, angle: f64) -> bool {
        let d = self.offset(angle);
        let tol = EPS / self.radius;
        d <= self.sweep.abs() + tol || TAU - d <= tol
    }

    fn contains_on_circle(self, p: Vec2) -> bool {
        let v = p - self.center;
        (v.length() - self.radius).abs() <= EPS && self.covers_angle(v.angle())
    }

    fn ray_crossings(self, p: Vec2) -> usize {
        // Apply the same half-open endpoint convention as a line to every
        // y-monotone part, including either side of a horizontal tangency.
        let mut stops = [
            (0., self.start.y),
            (self.sweep.abs(), self.end.y),
            (f64::INFINITY, 0.),
            (f64::INFINITY, 0.),
        ];
        for (i, (angle, sign)) in [(FRAC_PI_2, 1.), (-FRAC_PI_2, -1.)].into_iter().enumerate() {
            let d = self.offset(angle);
            if 0. < d && d < self.sweep.abs() {
                stops[i + 2] = (d, self.center.y + sign * self.radius);
            }
        }
        stops.sort_by(|a, b| a.0.total_cmp(&b.0));
        let y = p.y - self.center.y;
        let x = ((self.radius - y) * (self.radius + y)).max(0.).sqrt();
        stops
            .windows(2)
            .filter(|pair| {
                let [(a, ya), (b, yb)] = [pair[0], pair[1]];
                if !b.is_finite() || (ya > p.y) == (yb > p.y) {
                    return false;
                }
                let angle = self.angle + (a + b) * 0.5 * self.sweep.signum();
                p.x < self.center.x + x.copysign(angle.cos())
            })
            .count()
    }
}

fn line_line(a: Vec2, b: Vec2, c: Vec2, d: Vec2, mut contact: impl FnMut(Vec2) -> bool) -> bool {
    let u = b - a;
    let v = d - c;
    let delta = c - a;
    let cross = u.cross(v);
    if cross != 0. {
        let t = delta.cross(v) / cross;
        let s = delta.cross(u) / cross;
        return (-EPS / u.length()..=1. + EPS / u.length()).contains(&t)
            && (-EPS / v.length()..=1. + EPS / v.length()).contains(&s)
            && contact(a + u * t);
    }
    if delta.cross(u).abs() > EPS * u.length() {
        return false;
    }
    let t = delta.dot(u) / u.dot(u);
    let s = (d - a).dot(u) / u.dot(u);
    let lo = t.min(s).max(0.);
    let hi = t.max(s).min(1.);
    lo <= hi
        && [lo, hi, (hi + lo) * 0.5]
            .into_iter()
            .any(|t| contact(a + u * t))
}

fn line_arc(a: Vec2, b: Vec2, arc: Arc, mut contact: impl FnMut(Vec2) -> bool) -> bool {
    let d = b - a;
    let len = d.length();
    let unit = d * (1. / len);
    let center = arc.center - a;
    let look = center.dot(unit);
    let offset = center.cross(unit).abs();
    if offset > arc.radius + EPS {
        return false;
    }
    let leg = ((arc.radius - offset) * (arc.radius + offset))
        .max(0.)
        .sqrt();
    [look - leg, look + leg].into_iter().any(|t| {
        let p = a + unit * t;
        (-EPS..=len + EPS).contains(&t) && arc.contains_on_circle(p) && contact(p)
    })
}

fn arc_arc(a: Arc, b: Arc, mut contact: impl FnMut(Vec2) -> bool) -> bool {
    let v = b.center - a.center;
    let d = v.length();
    if d <= EPS {
        // Coincident circles may share an endpoint, a subarc or the full edge.
        return (a.radius - b.radius).abs() <= EPS
            && [a.start, a.through, a.end, b.start, b.through, b.end]
                .into_iter()
                .any(|p| a.contains_on_circle(p) && b.contains_on_circle(p) && contact(p));
    }
    if d > a.radius + b.radius + EPS || d + EPS < (a.radius - b.radius).abs() {
        return false;
    }
    let along = ((a.radius - b.radius) * (a.radius + b.radius) + d * d) / (2. * d);
    let half_chord = ((a.radius - along) * (a.radius + along)).max(0.).sqrt();
    let mid = a.center + v * (along / d);
    let offset = v.perpendicular() * (half_chord / d);
    [mid + offset, mid - offset]
        .into_iter()
        .any(|p| a.contains_on_circle(p) && b.contains_on_circle(p) && contact(p))
}
