//! A conservative spatial bound for replacing a periodic rim by a level.
use crate::{FaceRecord, LoopRecord, NurbsSurface, Vec3, Vec4};

/// The first index is the swept coordinate of the carrier (u=0, v=1).
/// The second index identifies one of the two retained boundary loops.
pub(super) fn certified_levels(
    face: &FaceRecord,
    retained: [usize; 2],
    coordinate_extents: [f64; 2],
) -> [[bool; 2]; 2] {
    let mut levels = [[false; 2]; 2];
    for (axis, result) in levels.iter_mut().enumerate() {
        let mut speed = None;
        for (&index, answer) in retained.iter().zip(result) {
            let controls = face.loops[index]
                .coedges
                .iter()
                .flat_map(|coedge| &coedge.pcurve.control_points);
            let Some((span, constant)) = coordinate_span(controls, axis) else {
                continue;
            };
            // Exact iso pcurves need neither a surface net walk nor derivatives.
            if constant {
                *answer = true;
                continue;
            }
            // A broad control hull is already unsuitable for the legacy
            // level lane. This also avoids bounding the carrier speed along
            // the direction in which a normal rim makes its full turn.
            if span > 0.05 * coordinate_extents[axis] {
                continue;
            }
            let speed = *speed.get_or_insert_with(|| surface_speed_bound(&face.surface, axis));
            // The whole possible cross-parameter range times a maximum carrier
            // speed bounds the error of replacing the rim with any sampled
            // level in that range. Leave two orders of magnitude of room for
            // the normal 1e-7 mm spatial identity tolerance.
            *answer = speed.is_some_and(|motion| {
                motion * span <= brep_geometry::tolerance::DEFAULT_MODEL * 0.01
            });
        }
    }
    levels
}

/// A collapsed puncture cannot bound material. Beyond this exact control
/// representation the caller must retain the loop, however small it samples.
pub(super) fn point_loop(rim: &LoopRecord) -> bool {
    if rim.coedges.is_empty() || rim.coedges.iter().any(|edge| edge.pcurve.domain().is_err()) {
        return false;
    }
    let controls = || {
        rim.coedges
            .iter()
            .flat_map(|edge| &edge.pcurve.control_points)
    };
    (0..2).all(|axis| coordinate_span(controls(), axis).is_some_and(|(_, exact)| exact))
}

fn coordinate_span<'a>(
    controls: impl Iterator<Item = &'a Vec4>,
    axis: usize,
) -> Option<(f64, bool)> {
    let coordinate = |p: &Vec4| if axis == 0 { p.x } else { p.y };
    let mut controls = controls.peekable();
    let first = *controls.peek()?;
    let first_numerator = coordinate(first);
    let (mut lo, mut hi, mut exact) = (f64::INFINITY, f64::NEG_INFINITY, true);
    for p in controls {
        if !p.w.is_finite() || p.w <= 0.0 {
            return None;
        }
        let numerator = coordinate(p);
        let q = numerator / p.w;
        if !q.is_finite() {
            return None;
        }
        lo = lo.min(q);
        hi = hi.max(q);
        exact &= numerator == first_numerator && (p.w == first.w || numerator == 0.0);
    }
    // Positive rational basis weights keep every curve point in the hull
    // of its Euclidean controls. Expand the computed bounds for division.
    let pad = 8.0 * f64::EPSILON * hi.abs().max(lo.abs());
    Some(((hi - lo) + 2.0 * pad, exact))
}

fn euclidean(p: Vec4) -> Option<Vec3> {
    if !p.w.is_finite() || p.w <= 0.0 {
        return None;
    }
    let point = Vec3::new(p.x / p.w, p.y / p.w, p.z / p.w);
    [point.x, point.y, point.z]
        .into_iter()
        .all(f64::is_finite)
        .then_some(point)
}

/// Bound one parametric derivative of the rational tensor spline on its
/// active domain. Homogeneous derivative control points are first differences
/// scaled by degree over knot span. For S = H/w, bound S' by
/// (max |H'| + max |S| max |w'|) / min w, with coordinates translated near the
/// body to make the bound insensitive to its placement.
fn surface_speed_bound(surface: &NurbsSurface, axis: usize) -> Option<f64> {
    let net = &surface.control_points;
    let origin = euclidean(*net.first()?.first()?)?;
    let (mut min_weight, mut radius, mut roundoff) = (f64::INFINITY, 0.0_f64, 0.0_f64);
    for &p in net.iter().flatten() {
        let offset = euclidean(p)?.sub(origin);
        radius = radius.max(offset.length());
        min_weight = min_weight.min(p.w);
        roundoff = roundoff.max(
            (Vec3::new(p.x, p.y, p.z).length() + origin.length() * p.w) * (32.0 * f64::EPSILON),
        );
    }
    let (knots, degree) = if axis == 0 {
        (&surface.knots_u, surface.degree_u)
    } else {
        (&surface.knots_v, surface.degree_v)
    };
    let (mut speed_h, mut speed_w) = (0.0_f64, 0.0_f64);
    let mut record = |index: usize, a: Vec4, b: Vec4| -> Option<()> {
        let span = knots.get(index + degree + 1)? - knots.get(index + 1)?;
        // A discontinuity could invalidate a speed bound, even with finite
        // derivatives on both neighboring spans.
        if !span.is_finite() || span <= 0.0 || degree == 0 {
            return None;
        }
        let dw = b.w - a.w;
        let dh = Vec3::new(b.x - a.x, b.y - a.y, b.z - a.z).sub(origin.scale(dw));
        let scale = degree as f64 / span;
        speed_h = speed_h.max(scale * (dh.length() + roundoff));
        speed_w = speed_w.max(scale * (dw.abs() + 8.0 * f64::EPSILON * a.w.max(b.w)));
        Some(())
    };
    if axis == 0 {
        for (index, rows) in net.windows(2).enumerate() {
            if rows[0].len() != rows[1].len() {
                return None;
            }
            for (&a, &b) in rows[0].iter().zip(&rows[1]) {
                record(index, a, b)?;
            }
        }
    } else {
        for row in net {
            for (index, pair) in row.windows(2).enumerate() {
                record(index, pair[0], pair[1])?;
            }
        }
    }
    let speed = (speed_h + (radius + roundoff / min_weight) * speed_w) / min_weight;
    (speed.is_finite() && speed > 0.0).then_some(speed * (1.0 + 64.0 * f64::EPSILON))
}
