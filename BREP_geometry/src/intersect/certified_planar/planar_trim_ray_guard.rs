//! The generic containment reader substitutes a curve tangent near its
//! nearest sampled chord. The cavity witness only uses rays for which every
//! possible UV query is outside that branch and has the certified parity.

use super::{cross, difference, norm_bounds, xyz, BilinearPlanarChart, Point, Vec3, I};
use super::affine_ray::AffineRayDomain;
use crate::tolerance::FP_FLOOR;

fn hull(values: impl IntoIterator<Item = I>) -> I {
    values
        .into_iter()
        .fold(I::range(f64::INFINITY, f64::NEG_INFINITY), |a, b| {
            I::range(a.lo.min(b.lo), a.hi.max(b.hi))
        })
}

fn native(normalized: I, [low, high]: [f64; 2]) -> I {
    let range = I::point(low) + (I::point(high) - I::point(low)) * normalized;
    I::range(range.lo.max(low), range.hi.min(high))
}

fn square(x: I) -> I {
    let a = I::point(x.lo) * I::point(x.lo);
    let b = I::point(x.hi) * I::point(x.hi);
    let low = if x.contains_zero() {
        0.0
    } else {
        a.lo.min(b.lo)
    };
    I::range(low, a.hi.max(b.hi))
}

fn dot2(a: [I; 2], b: [I; 2]) -> I {
    a[0] * b[0] + a[1] * b[1]
}

fn length_squared(v: [I; 2]) -> I {
    square(v[0]) + square(v[1])
}

/// Enclose the arithmetic of Vec2::distance_to_segment and segment length.
fn clears_chord(point: [I; 2], a: [f64; 2], b: [f64; 2], band: f64) -> bool {
    let a = a.map(I::point);
    let b = b.map(I::point);
    let diff = |a: [I; 2], b: [I; 2]| [a[0] - b[0], a[1] - b[1]];
    let segment = diff(b, a);
    let segment_squared = length_squared(segment);
    if !segment_squared.finite() {
        return false;
    }
    let offset = diff(point, a);
    let residual = if segment_squared.hi <= 1e-30 {
        offset
    } else {
        if segment_squared.lo <= 1e-30 {
            return false;
        }
        let Some(parameter) = dot2(offset, segment).divide(segment_squared) else {
            return false;
        };
        let t = I::range(parameter.lo.clamp(0.0, 1.0), parameter.hi.clamp(0.0, 1.0));
        diff(point, [a[0] + segment[0] * t, a[1] + segment[1] * t])
    };
    let distance_squared = length_squared(residual);
    if !distance_squared.finite() || distance_squared.lo < 0.0 {
        return false;
    }
    distance_squared.lo.sqrt().next_down() > band.max(segment_squared.hi.sqrt().next_up())
}

/// Enclose the same horizontal crossing test as the generic scan,
/// including the rounded subtraction, division and interpolation.
fn crosses(point: [I; 2], a: [f64; 2], b: [f64; 2]) -> Option<bool> {
    let above = |height: f64| {
        if height > point[1].hi {
            Some(true)
        } else if height <= point[1].lo {
            Some(false)
        } else {
            None
        }
    };
    if above(a[1])? == above(b[1])? {
        return Some(false);
    }
    let t = (point[1] - I::point(a[1])).divide(I::point(b[1]) - I::point(a[1]))?;
    let x = I::point(a[0]) + t * (I::point(b[0]) - I::point(a[0]));
    if !x.finite() {
        return None;
    }
    if x.lo > point[0].hi && a[0].max(b[0]) >= point[0].hi {
        // The latter inequality also makes this crossing visible to the
        // prepared chord index's x bound.
        Some(true)
    } else if x.hi <= point[0].lo {
        Some(false)
    } else {
        None
    }
}

fn polygon_answer(point: [I; 2], rings: &[Vec<[f64; 2]>], tolerance: f64) -> Option<bool> {
    if point.iter().any(|interval| !interval.finite()) {
        return None;
    }
    let mut inside = false;
    for ring in rings {
        for (&a, &b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
            if !clears_chord(point, a, b, tolerance) {
                return None;
            }
            inside ^= crosses(point, a, b)?;
        }
    }
    Some(inside)
}

impl BilinearPlanarChart {
    fn rounded_lift_box(&self, native: [I; 2]) -> Option<Point> {
        // Replay the one-span degree-one basis recurrence and the homogeneous
        // accumulation in NurbsSurface::evaluate, in its actual row order.
        let basis = |axis: usize| {
            let [start, end] = self.domains[axis];
            let left = native[axis] - I::point(start);
            let right = I::point(end) - native[axis];
            let denominator = right + left;
            if denominator.lo <= FP_FLOOR {
                return None;
            }
            let t = I::point(1.0).divide(denominator)?;
            Some([right * t, left * t])
        };
        let [u, v] = [basis(0)?, basis(1)?];
        let [a, b, c, d] = self.poles;
        let mut accum = [I::point(0.0); 4];
        for (pole, weight) in [
            (a, u[0] * v[0]),
            (c, u[0] * v[1]),
            (b, u[1] * v[0]),
            (d, u[1] * v[1]),
        ] {
            for (out, value) in accum.iter_mut().zip([pole.x, pole.y, pole.z, pole.w]) {
                *out = *out + I::point(value) * weight;
            }
        }
        let [x, y, z, w] = accum;
        if w.lo <= FP_FLOOR {
            return None;
        }
        Some([x.divide(w)?, y.divide(w)?, z.divide(w)?])
    }

    /// Every native UV whose exact or rounded image lies within the given
    /// spatial band of the witness line must give the expected ordinary trim
    /// result. Begin with the direct affine enclosure when it is proved.
    /// Otherwise cover the whole domain. An outward line-distance test must
    /// exclude both the exact and evaluator images before discarding a box.
    pub fn ray_trim_agrees(
        &self,
        origin: Vec3,
        direction: Vec3,
        rings: &[Vec<[f64; 2]>],
        spatial_band: f64,
        uv_band: f64,
        material: bool,
    ) -> bool {
        const NODE_LIMIT: usize = 512;
        const DEPTH_LIMIT: usize = 40;
        if !spatial_band.is_finite() || !uv_band.is_finite() || spatial_band < 0.0 || uv_band < 0.0
        {
            return false;
        }
        let origin = xyz(origin);
        let direction = xyz(direction);
        let Some(speed) = norm_bounds(direction) else {
            return false;
        };
        if speed.lo <= 0.0 {
            return false;
        }
        let band = I::point(spatial_band) * speed;
        if !band.finite() {
            return false;
        }

        let affine_domain = self.affine_ray.as_ref().and_then(|bounds| {
            bounds.domain(self.corners, origin, direction, speed.lo, band)
        });
        let initial = match affine_domain {
            Some(AffineRayDomain::Box(uv)) => uv,
            Some(AffineRayDomain::Empty) if !material => return true,
            // A carrier miss cannot replace a positive reference-trim hit.
            _ => [I::range(0.0, 1.0); 2],
        };
        let mut pending = vec![(initial, 0)];
        for _ in 0..NODE_LIMIT {
            let Some(([u, v], depth)) = pending.pop() else {
                return true;
            };
            let uv = [native(u, self.domains[0]), native(v, self.domains[1])];
            let residual = |point| cross(difference(point, origin), direction);
            let corners = [(u.lo, v.lo), (u.lo, v.hi), (u.hi, v.lo), (u.hi, v.hi)]
                .map(|(s, t)| residual(self.lift(I::point(s), I::point(t))));
            let away = |p: Point| {
                p.into_iter()
                    .any(|r| r.finite() && (r.lo > band.hi || r.hi < -band.hi))
            };
            let exact = std::array::from_fn(|i| hull(corners.map(|p| p[i])));
            if away(exact) && self.rounded_lift_box(uv).is_some_and(|p| away(residual(p))) {
                continue;
            }
            if polygon_answer(uv, rings, uv_band) == Some(material) {
                continue;
            }
            if depth == DEPTH_LIMIT {
                return false;
            }
            let axis = depth % 2;
            let mut left = [u, v];
            let mut right = left;
            let mid = left[axis].mid();
            if mid <= left[axis].lo || mid >= left[axis].hi {
                return false;
            }
            left[axis].hi = mid;
            right[axis].lo = mid;
            pending.push((right, depth + 1));
            pending.push((left, depth + 1));
        }
        pending.is_empty()
    }
}
