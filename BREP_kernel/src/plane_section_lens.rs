//! Area of a cylinder lens from its two source walls or a certified complete cap.

use crate::{BrepSolid, Vec3};
use brep_boolean::split::{complete_section_lens, SectionLensCylinder};
use brep_topology::mass_properties::{GAUSS_W, GAUSS_X};
use std::f64::consts::TAU;

pub(super) fn mode() -> crate::env_read::Mode {
    crate::mode_switch!("BREP_SECTION_CYLINDER_LENS_AREA", true)
}

struct Ellipse {
    center: Vec3,
    major: Vec3,
    minor: Vec3,
    semi_major: f64,
    semi_minor: f64,
}

impl Ellipse {
    fn section(cylinder: SectionLensCylinder, origin: Vec3, unit: Vec3) -> Option<Self> {
        let axial = cylinder.axis.dot(unit);
        if axial.abs() < 1e-4 {
            return None;
        }
        let height = origin.sub(cylinder.origin).dot(unit);
        let center = cylinder.origin.add(cylinder.axis.scale(height / axial));
        let major = cylinder.axis.sub(unit.scale(axial)).normalized().ok()?;
        Some(Self {
            center,
            major,
            minor: unit.cross(major),
            semi_major: cylinder.radius / axial.abs(),
            semi_minor: cylinder.radius,
        })
    }

    fn local_vector(&self, vector: Vec3) -> [f64; 2] {
        [vector.dot(self.major) / self.semi_major, vector.dot(self.minor) / self.semi_minor]
    }

    fn coordinates(&self, point: Vec3) -> [f64; 2] {
        self.local_vector(point.sub(self.center))
    }

    fn at(&self, t: f64) -> Vec3 {
        let (sin, cos) = t.sin_cos();
        self.center.add(self.major.scale(self.semi_major * cos)).add(self.minor.scale(self.semi_minor * sin))
    }

    fn angle(&self, point: Vec3) -> f64 {
        let [x, y] = self.coordinates(point);
        y.atan2(x)
    }

    fn gradient(&self, point: Vec3) -> Option<Vec3> {
        let [x, y] = self.coordinates(point);
        self.major.scale(x / self.semi_major).add(self.minor.scale(y / self.semi_minor)).normalized().ok()
    }

    fn chord(&self, x: f64, origin: Vec3, u: Vec3, v: Vec3) -> Option<[f64; 2]> {
        let shift = self.center.sub(origin);
        let u0 = self.local_vector(u);
        let v0 = self.local_vector(v);
        let c = dot(v0, v0);
        let b = dot(u0, v0);
        let dx = x - shift.dot(u);
        let width2 = (1.0 - (dot(u0, u0) - b * b / c) * dx * dx) / c;
        if width2 <= 0.0 { return None; }
        let mid = shift.dot(v) - b * dx / c;
        let half = width2.sqrt();
        Some([mid - half, mid + half])
    }
}

fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn intersections(a: &Ellipse, b: &Ellipse, roundoff: f64) -> Option<[Vec3; 2]> {
    let d = b.coordinates(a.center);
    let p = b.local_vector(a.major.scale(a.semi_major));
    let q = b.local_vector(a.minor.scale(a.semi_minor));
    // Substitute cos(theta)=(1-t²)/(1+t²), sin(theta)=2t/(1+t²)
    // in the second ellipse's unit-circle equation. A nondegenerate
    // leading coefficient also rules out a root at the excluded pole.
    let start = [d[0] + p[0], d[1] + p[1]];
    let mid = [2.0 * q[0], 2.0 * q[1]];
    let end = [d[0] - p[0], d[1] - p[1]];
    let roots = brep_geometry::poly::real_roots(&[
        dot(start, start) - 1.0,
        2.0 * dot(start, mid),
        dot(mid, mid) + 2.0 * dot(start, end) - 2.0,
        2.0 * dot(mid, end),
        dot(end, end) - 1.0,
    ])?;
    let [ta, tb] = roots.as_slice() else {
        return None;
    };
    let hits = [a.at(2.0 * ta.atan()), a.at(2.0 * tb.atan())];
    for hit in hits {
        let uv = b.coordinates(hit);
        if (dot(uv, uv) - 1.0).abs() > 1e-12
            || hit.sub(b.at(b.angle(hit))).length() > roundoff
            || a.gradient(hit)?.cross(b.gradient(hit)?).length() <= 1e-5
        {
            return None;
        }
    }
    (hits[0].sub(hits[1]).length() > 8.0 * roundoff).then_some(hits)
}

struct Arc {
    start: Vec3,
    end: Vec3,
    angle: f64,
}

fn retained_arc(ellipse: &Ellipse, other: &Ellipse, hits: [Vec3; 2]) -> Option<Arc> {
    let mut angles = hits.map(|hit| ellipse.angle(hit));
    angles.sort_by(f64::total_cmp);
    let [start, stop] = angles;
    let between = other.coordinates(ellipse.at(0.5 * (start + stop)));
    let around = other.coordinates(ellipse.at(0.5 * (start + stop + TAU)));
    let between = dot(between, between);
    let around = dot(around, around);
    let (a, b) = match (between < 1.0 - 1e-12, around < 1.0 - 1e-12) {
        (true, false) if around > 1.0 + 1e-12 => (start, stop),
        (false, true) if between > 1.0 + 1e-12 => (stop, start + TAU),
        _ => return None,
    };
    Some(Arc { start: ellipse.at(a), end: ellipse.at(b), angle: b - a })
}

pub(super) struct Section {
    pub(super) area: f64,
    ellipses: [Ellipse; 2],
    hits: [Vec3; 2],
    unit: Vec3,
}

/// Read the source before a split can identify two distinct seam pierces.
/// Each pierce must lie strictly inside the other cylinder, on the arc
/// retained by the two transverse intersections of the ellipses.
pub(super) fn source(solid: &BrepSolid, origin: Vec3, normal: Vec3) -> Option<Section> {
    let unit = normal.normalized().ok()?;
    let (cylinders, pierces) = brep_boolean::split::source_section_lens(solid, origin, unit)?;
    let samples = [(0, pierces[0]), (1, pierces[1])];
    for (owner, point) in samples {
        let other = cylinders[1 - owner];
        let radial = other.axis.cross(point.sub(other.origin)).length();
        if radial >= other.radius || !radial.is_finite() {
            return None;
        }
    }
    integrate(cylinders, origin, unit, &samples, None)
}

pub(super) fn section(solid: &BrepSolid, origin: Vec3, normal: Vec3, cut: &BrepSolid, cap: usize) -> Option<Section> {
    let unit = normal.normalized().ok()?;
    let proof = complete_section_lens(solid, origin, unit, cut, cap)?;
    integrate(proof.cylinders, origin, unit, &proof.samples, Some((proof.junctions, proof.band)))
}

fn integrate(
    cylinders: [SectionLensCylinder; 2],
    origin: Vec3,
    unit: Vec3,
    samples: &[(usize, Vec3)],
    cap: Option<([Vec3; 2], f64)>,
) -> Option<Section> {
    let [first, second] = cylinders;
    let a = Ellipse::section(first, origin, unit)?;
    let b = Ellipse::section(second, origin, unit)?;
    let extent = a.center.sub(origin).length().max(b.center.sub(origin).length()).max(a.semi_major).max(b.semi_major).max(1.0);
    let roundoff = 512.0 * f64::EPSILON * extent;
    let hits = intersections(&a, &b, roundoff)?;

    if let Some(([p, q], band)) = cap {
        let [x, y] = hits;
        // At a shallow crossing, the two carrier distances bound an incidence,
        // while the cap junction can be displaced along the rails. Limit that
        // displacement separately and require disjoint matching neighborhoods.
        let pairing_limit = 2.0 * band;
        if x.sub(y).length() <= 2.0 * pairing_limit {
            return None;
        }
        let near = |point: Vec3, root: Vec3| {
            point.sub(root).length() <= pairing_limit
                && [first, second].iter().all(|cylinder| {
                    let radial = cylinder.axis.cross(point.sub(cylinder.origin)).length();
                    (radial - cylinder.radius).abs() <= band
                })
        };
        if !((near(p, x) && near(q, y)) || (near(p, y) && near(q, x))) {
            return None;
        }
    }
    let ellipses = [a, b];
    for &(owner, point) in samples {
        let source = &ellipses[owner];
        let other = &ellipses[1 - owner];
        let uv = other.coordinates(source.at(source.angle(point)));
        if dot(uv, uv) >= 1.0 - 1e-12 { return None; }
    }

    let [a, b] = &ellipses;
    let left = retained_arc(a, b, hits)?;
    let right = retained_arc(b, a, hits)?;
    if left.end.sub(right.start).length() > roundoff || right.end.sub(left.start).length() > roundoff {
        return None;
    }
    // Both arcs share a chord. Their areas are affine images of circular
    // segments. Evaluate theta - sin(theta) without losing the cubic term
    // in a shallow lens.
    let segment = |ellipse: &Ellipse, arc: &Arc| {
        let t = arc.angle;
        let t2 = t * t;
        let delta = if t < 0.1 {
            t * t2 * (1.0/6.0 - t2 * (1.0/120.0 - t2 * (1.0/5040.0 - t2/362880.0)))
        } else {
            t - t.sin()
        };
        0.5 * ellipse.semi_major * ellipse.semi_minor * delta
    };
    let area = segment(a, &left) + segment(b, &right);
    let noise = roundoff * hits[0].sub(hits[1]).length();
    (area.is_finite() && area > 16.0 * noise && noise <= 0.125 * 1e-10_f64.max(1e-7 * area))
        .then_some(Section { area, ellipses, hits, unit })
}

fn gauss(f: &impl Fn(f64) -> f64, low: f64, high: f64) -> f64 {
    let middle = 0.5 * (low + high);
    let half = 0.5 * (high - low);
    half * GAUSS_X.iter().zip(GAUSS_W).map(|(x, w)| w * f(middle + half * x)).sum::<f64>()
}

fn quadrature(f: &impl Fn(f64) -> f64, low: f64, high: f64, whole: f64, tolerance: f64, depth: u32) -> Option<f64> {
    let middle = 0.5 * (low + high);
    let left = gauss(f, low, middle);
    let right = gauss(f, middle, high);
    if !whole.is_finite() || !left.is_finite() || !right.is_finite() {
        return None;
    }
    if (left + right - whole).abs() <= tolerance { return Some(left + right); }
    if depth == 18 { return None; }
    Some(quadrature(f, low, middle, left, tolerance * 0.5, depth + 1)?
        + quadrature(f, middle, high, right, tolerance * 0.5, depth + 1)?)
}

impl Section {
    pub(super) fn independent_area(&self) -> Option<f64> {
        let [a, b] = &self.ellipses;
        let origin = self.hits[0].add(self.hits[1]).scale(0.5);
        let u = a.major;
        let v = self.unit.cross(u);
        let width = |x| {
            match (a.chord(x, origin, u, v), b.chord(x, origin, u, v)) {
                (Some([a0, a1]), Some([b0, b1])) => (a1.min(b1) - a0.max(b0)).max(0.0),
                _ => 0.0,
            }
        };
        let bounds = |ellipse: &Ellipse| {
            let center = ellipse.center.sub(origin).dot(u);
            let half = (ellipse.semi_major * ellipse.major.dot(u)).hypot(ellipse.semi_minor * ellipse.minor.dot(u));
            [center - half, center + half]
        };
        let [a0, a1] = bounds(a);
        let [b0, b1] = bounds(b);
        let lo = a0.max(b0);
        let hi = a1.min(b1);
        if lo >= hi { return None; }
        let mut stops = vec![lo, hi];
        stops.extend(self.hits.iter().map(|hit| hit.sub(origin).dot(u)).filter(|x| lo < *x && *x < hi));
        stops.sort_by(f64::total_cmp);
        let tolerance = 1e-13_f64.max(1e-10 * self.area) / (stops.len() - 1) as f64;
        stops.windows(2).try_fold(0.0, |area, interval| {
            let span = interval[1] - interval[0];
            // A sine-squared map smooths square-root chord widths at an
            // ellipse extremum. At a crossing, each interval uses one chord.
            let smooth_width = |t: f64| {
                let (sine, cosine) = (std::f64::consts::FRAC_PI_2 * t).sin_cos();
                width(interval[0] + span * sine * sine) * std::f64::consts::PI * span * sine * cosine
            };
            let whole = gauss(&smooth_width, 0.0, 1.0);
            Some(area + quadrature(&smooth_width, 0.0, 1.0, whole, tolerance, 0)?)
        })
    }
}

