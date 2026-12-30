//! Outward ray bounds for an exactly affine, equal-weight bilinear chart.

use super::{cross, difference, norm_bounds, Point, I};
use crate::{tolerance::FP_FLOOR, Vec4};

pub(super) struct AffineRayBounds {
    position_error: Point,
    position_magnitude: Point,
    pub(super) partial_length_lower: f64,
}

pub(super) enum AffineRayDomain {
    Empty,
    Box([I; 2]),
}

fn abs_upper(interval: I) -> f64 {
    interval.lo.abs().max(interval.hi.abs())
}

fn round_bound(magnitude: I) -> I {
    // The full epsilon covers binade boundaries. The minimum normal also
    // covers rounding of subnormal operands and results.
    magnitude * I::point(f64::EPSILON) + I::point(f64::MIN_POSITIVE)
}

struct BasisBounds {
    reciprocal_span: I,
    reciprocal_error: I,
    value_error: I,
}

fn basis_bounds([start, end]: [f64; 2]) -> Option<BasisBounds> {
    let span = I::point(end) - I::point(start);
    if !span.finite() || span.lo <= FP_FLOOR {
        return None;
    }
    // In the one-span degree-one recurrence the exact left and right terms
    // sum to the span. Charge the two rounded subtractions and the rounded sum.
    let offset_error = round_bound(span);
    let sum_error = offset_error + offset_error + round_bound(span + offset_error + offset_error);
    let lower_sum = I::point((span - sum_error).lo);
    if lower_sum.lo <= FP_FLOOR {
        return None;
    }
    let reciprocal = I::point(1.0).divide(lower_sum)?;
    let reciprocal_error = sum_error.divide(span * lower_sum)? + round_bound(reciprocal);
    let value_error = span * reciprocal_error
        + offset_error * reciprocal
        + round_bound((span + offset_error) * reciprocal);
    Some(BasisBounds {
        reciprocal_span: I::point(1.0).divide(span)?,
        reciprocal_error,
        value_error,
    })
}

fn product_error(a: I, ea: I, b: I, eb: I) -> I {
    ea * (b + eb) + a * eb + round_bound((a + ea) * (b + eb))
}

fn accumulation_error(poles: [f64; 4], weight: I, weight_error: I) -> I {
    let mut magnitude = I::point(0.0);
    let mut error = magnitude;
    for pole in poles {
        let pole = I::point(pole.abs());
        let term = pole * (weight + weight_error);
        let multiply_error = round_bound(term);
        let add_error = round_bound(magnitude + term + multiply_error);
        magnitude = magnitude + term + multiply_error + add_error;
        error = error + pole * weight_error + multiply_error + add_error;
    }
    error
}

impl AffineRayBounds {
    pub(super) fn new([a, b, c, d]: [Vec4; 4], domains: [[f64; 2]; 2]) -> Option<Self> {
        // The chart constructor has checked the degrees, clamping and common
        // positive weight. Certify the mixed difference in homogeneous space.
        // A planar projection alone would also admit a nonaffine bilinear map.
        let poles = [a, c, b, d].map(|p| [p.x, p.y, p.z]);
        for axis in 0..3 {
            let [a, c, b, d] = poles.map(|p| I::point(p[axis]));
            let mixed = (d - b) - (c - a);
            if mixed.lo != 0.0 || mixed.hi != 0.0 {
                return None;
            }
        }

        let [u, v] = [basis_bounds(domains[0])?, basis_bounds(domains[1])?];
        let one = I::point(1.0);
        let tensor_error = product_error(one, u.value_error, one, v.value_error);
        let weight = I::point(a.w);
        let weight_error = accumulation_error([a.w; 4], one, tensor_error).hi;
        let rounded_weight = weight + I::range(-weight_error, weight_error);
        if !rounded_weight.finite() || rounded_weight.lo <= FP_FLOOR {
            return None;
        }
        let lower_weight = I::point(rounded_weight.lo);
        let rounded_reciprocal = one.divide(rounded_weight)?;
        let mut position_error = [I::point(0.0); 3];
        let mut position_magnitude = position_error;
        let mut derivative_position_magnitude = position_error;
        let mut partial_length_lower = f64::INFINITY;
        for axis in 0..3 {
            let h = poles.map(|p| p[axis]);
            let magnitude = I::point(h.into_iter().map(f64::abs).fold(0.0, f64::max));
            let error = accumulation_error(h, one, tensor_error);
            let evaluated = (magnitude + error).divide(lower_weight)?;
            position_magnitude[axis] = evaluated + round_bound(evaluated);
            position_error[axis] = error.divide(lower_weight)?
                + (magnitude * I::point(weight_error)).divide(weight * lower_weight)?
                + round_bound(evaluated);
            // derivatives_small uses reciprocal multiplication for its
            // position, unlike the direct division in evaluate.
            derivative_position_magnitude[axis] = (magnitude + error) * rounded_reciprocal;
        }
        for (axis, along, across) in [(2, &u, &v), (1, &v, &u)] {
            let factor = along.reciprocal_span;
            let derivative_error =
                product_error(factor, along.reciprocal_error, one, across.value_error);
            let weight_derivative_error = accumulation_error([a.w; 4], factor, derivative_error);
            let partial = std::array::from_fn(|j| {
                let h = poles.map(|p| p[j]);
                let exact = (I::point(h[axis]) - I::point(h[0])) * factor;
                let error = accumulation_error(h, factor, derivative_error);
                // The exact homogeneous weight derivative is zero. Charge its
                // rounded residual, the subtraction and the reciprocal scale.
                let correction = derivative_position_magnitude[j] * weight_derivative_error;
                let error = error
                    + correction
                    + round_bound(I::point(abs_upper(exact)) + error + correction);
                (exact + I::range(-error.hi, error.hi)) * rounded_reciprocal
            });
            // The interval covers the rounded squares, ordered sums and sqrt
            // of the actual Vec3::length call.
            partial_length_lower = partial_length_lower.min(norm_bounds(partial)?.lo);
        }
        (position_error
            .iter()
            .chain(&position_magnitude)
            .all(|x| x.finite())
            && partial_length_lower.is_finite())
        .then_some(Self {
            position_error,
            position_magnitude,
            partial_length_lower,
        })
    }

    pub(super) fn domain(
        &self,
        [a, b, c, _]: [Point; 4],
        origin: Point,
        direction: Point,
        speed_lower: f64,
        cross_band: I,
    ) -> Option<AffineRayDomain> {
        if origin.iter().chain(&direction).any(|coordinate| !coordinate.finite())
            || !speed_lower.is_finite()
            || speed_lower <= 0.0
        {
            return None;
        }
        // Bound the rounded residual's two products and final subtraction,
        // including the subtraction of the ray origin from the evaluated point.
        let cross_error = (0..3).try_fold(0.0_f64, |bound, i| {
            let product = |j: usize, k: usize| {
                let offset = self.position_magnitude[j] + I::point(abs_upper(origin[j]));
                let offset_error = round_bound(offset);
                let factor = I::point(abs_upper(direction[k]));
                let term = (offset + offset_error) * factor;
                let error = round_bound(term);
                (term + error, offset_error * factor + error)
            };
            let (j, k) = ((i + 1) % 3, (i + 2) % 3);
            let (a, ea) = product(j, k);
            let (b, eb) = product(k, j);
            let error = ea + eb + round_bound(a + b);
            error.finite().then_some(bound.max(error.hi))
        })?;
        // The component-wise cross test bounds the Euclidean distance to the
        // line by sqrt(3) times the cross band divided by its speed.
        let radius = (I::point(3.0_f64.sqrt().next_up()) * (cross_band + I::point(cross_error)))
            .divide(I::point(speed_lower))?;
        let (u, v, back) = (difference(b, a), difference(c, a), direction.map(|x| -x));
        let determinant = |x: Point, y, z| {
            let normal = cross(y, z);
            x[0] * normal[0] + x[1] * normal[1] + x[2] * normal[2]
        };
        let denominator = determinant(u, v, back);
        if !denominator.finite() || denominator.contains_zero() {
            return None;
        }

        // Inflate the right-hand side before solving or clipping. This covers
        // the evaluator image as well as the exact affine image.
        let rhs = std::array::from_fn(|i| {
            let allowance = (radius + self.position_error[i]).hi;
            origin[i] - a[i] + I::range(-allowance, allowance)
        });
        let uv = [
            determinant(rhs, v, back).divide(denominator)?,
            determinant(u, rhs, back).divide(denominator)?,
        ];
        if uv.iter().any(|q| !q.finite()) {
            return None;
        }
        if uv.iter().any(|q| q.hi < 0.0 || q.lo > 1.0) {
            return Some(AffineRayDomain::Empty);
        }
        Some(AffineRayDomain::Box(
            uv.map(|q| I::range(q.lo.max(0.0), q.hi.min(1.0))),
        ))
    }
}
