use crate::curve::interior_knot_count;
use crate::{project_point_to_surface, NurbsCurve, NurbsSurface, Vec3};
use serde::Serialize;

const EPSILON: f64 = crate::tolerance::FP_FLOOR;

use crate::spatial::Aabb as Bounds;


/// The box of the carrier's control points, in their order; the first control
/// point that is not a point is the error. Read without collecting them: it
/// is paid on every call, and a view ray through a fitted carrier of a gear
/// asks it thousands of times.
fn surface_bounds(surface: &NurbsSurface) -> Result<Bounds, String> {
    let mut bounds = Bounds::from_points([]);
    for point in surface.control_points.iter().flatten() {
        let point = point.point()?;
        bounds.minimum.x = bounds.minimum.x.min(point.x);
        bounds.minimum.y = bounds.minimum.y.min(point.y);
        bounds.minimum.z = bounds.minimum.z.min(point.z);
        bounds.maximum.x = bounds.maximum.x.max(point.x);
        bounds.maximum.y = bounds.maximum.y.max(point.y);
        bounds.maximum.z = bounds.maximum.z.max(point.z);
    }
    Ok(bounds)
}


/// The box of each knot-span patch's control points: the surface over span
/// `[u_i, u_i+1) x [v_j, v_j+1)` lies in the convex hull of the
/// `(p + 1) x (q + 1)` control points that support it (positive weights), so
/// a curve segment clear of every span box is clear of the surface.
///
/// The whole-net box cannot say that for a carrier that winds: an eight-turn
/// helical tube's box is the whole coil, every sample segment of a ray through
/// the coil passes it, and every one seeded a Newton that starts from a global
/// projection onto a 1280-point net — 21 of the 26 s the 2026-09-26 coil
/// fillet report's interference check took, for about one hit in forty seeds.
fn span_bounds(surface: &NurbsSurface) -> Result<Vec<Bounds>, String> {
    let (p, q) = (surface.degree_u, surface.degree_v);
    let rows = surface.control_points.len();
    let columns = surface.control_points.first().map_or(0, Vec::len);
    let spans = |knots: &[f64], degree: usize, count: usize| -> Vec<usize> {
        (degree..count).filter(|&i| i + 1 < knots.len() && knots[i] < knots[i + 1]).collect()
    };
    let (spans_u, spans_v) = (spans(&surface.knots_u, p, rows), spans(&surface.knots_v, q, columns));
    // A malformed net has no span structure to trust: the whole-net box stands.
    if spans_u.is_empty() || spans_v.is_empty() {
        return Ok(vec![surface_bounds(surface)?]);
    }
    let mut boxes = Vec::with_capacity(spans_u.len() * spans_v.len());
    for &i in &spans_u {
        for &j in &spans_v {
            let mut bounds = Bounds::from_points([]);
            for row in &surface.control_points[i - p..=i] {
                for control in &row[j - q..=j] {
                    let point = control.point()?;
                    bounds.minimum.x = bounds.minimum.x.min(point.x);
                    bounds.minimum.y = bounds.minimum.y.min(point.y);
                    bounds.minimum.z = bounds.minimum.z.min(point.z);
                    bounds.maximum.x = bounds.maximum.x.max(point.x);
                    bounds.maximum.y = bounds.maximum.y.max(point.y);
                    bounds.maximum.z = bounds.maximum.z.max(point.z);
                }
            }
            boxes.push(bounds);
        }
    }
    Ok(boxes)
}

fn fit_parameter(value: f64, minimum: f64, maximum: f64, closed: bool) -> f64 {
    crate::projection::fit_parameter(value, minimum, maximum, closed)
}

/// The 3x3 solve and whether the legacy bar would have called it singular (switch
/// `BREP_CS_SOLVE_RELATIVE_SINGULAR`: with the switch on a small, well-conditioned system the
/// legacy bar rejects is solved, and the caller compares the two steps).
fn solve_three(matrix: [[f64; 3]; 3], rhs: Vec3, mode: crate::env_read::Mode) -> (Option<[f64; 3]>, bool) {
    let a = matrix;
    let determinant = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
        - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    let scale: f64 = a.iter().flatten().map(|value| value.abs()).sum();
    let (singular, legacy_singular) = crate::relative_floor::cs_singular(mode, determinant, scale);
    if singular {
        return (None, legacy_singular);
    }
    (solve_three_at(a, rhs, determinant), legacy_singular)
}

fn solve_three_at(a: [[f64; 3]; 3], rhs: Vec3, determinant: f64) -> Option<[f64; 3]> {
    let x = (rhs.x * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
        - a[0][1] * (rhs.y * a[2][2] - a[1][2] * rhs.z)
        + a[0][2] * (rhs.y * a[2][1] - a[1][1] * rhs.z))
        / determinant;
    let y = (a[0][0] * (rhs.y * a[2][2] - a[1][2] * rhs.z)
        - rhs.x * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * rhs.z - rhs.y * a[2][0]))
        / determinant;
    let z = (a[0][0] * (a[1][1] * rhs.z - rhs.y * a[2][1])
        - a[0][1] * (a[1][0] * rhs.z - rhs.y * a[2][0])
        + rhs.x * (a[1][0] * a[2][1] - a[1][1] * a[2][0]))
        / determinant;
    Some([x, y, z])
}

/// The Newton's opening foot of `point`: local or the whole surface's nearest.
///
/// On a classifier's ray ([`intersect_ray_surface`]), each seed's Newton opens
/// from the local foot of its curve point
/// ([`crate::projection::project_point_to_surface_local`]: Newton from the
/// seed grid's nearest sample) instead of the nearest point of the whole
/// surface. The opening foot is only a start: the Newton then solves
/// curve = surface on its own, and the gap filter and duplicate guard read its
/// answer as before. On a ray through a winding carrier the global stage was
/// nine tenths of each Newton's cost.
fn opening_foot(surface: &NurbsSurface, point: Vec3, local: bool) -> Result<[f64; 2], String> {
    if !local {
        let projection = project_point_to_surface(surface, point)?;
        return Ok([projection.u, projection.v]);
    }
    let projection = crate::projection::project_point_to_surface_local(surface, point)?;
    Ok([projection.u, projection.v])
}

/// The legacy step taken when the 3x3 system is singular: a 1-D Newton step along the curve,
/// then the surface foot continued from the current one. `None` where the legacy loop returns
/// the current iterate (a still curve, or a step that does not move).
fn one_dimensional_step(
    curve: &NurbsCurve,
    surface: &NurbsSurface,
    [t, u, v]: [f64; 3],
    residual: Vec3,
    tangent: Vec3,
    [t0, t1]: [f64; 2],
) -> Result<Option<[f64; 3]>, String> {
    if tangent.length_squared() <= EPSILON {
        return Ok(None);
    }
    let next_t = (t - residual.dot(tangent) / tangent.length_squared()).clamp(t0, t1);
    if (next_t - t).abs() <= 1e-15 * (t1 - t0) {
        return Ok(None);
    }
    // The next iterate's foot, continued from this one's: the Newton
    // is on ONE sheet, and the nearest point of the whole surface to
    // the stepped curve point can be on another.
    let projection = crate::projection::project_point_to_surface_from_seed(surface, curve.evaluate(next_t)?, [u, v])?;
    Ok(Some([next_t, projection.u, projection.v]))
}

fn newton_curve_surface(
    curve: &NurbsCurve,
    surface: &NurbsSurface,
    seed: f64,
    local_start: bool,
) -> Result<[f64; 3], String> {
    let [t0, t1] = curve.domain()?;
    let [u0, u1] = surface.domain_u()?;
    let [v0, v1] = surface.domain_v()?;
    let (closed_u, closed_v) = surface.closed_directions()?;
    let mut t = seed;
    let [mut u, mut v] = opening_foot(surface, curve.evaluate(t)?, local_start)?;
    let mode = crate::relative_floor::cs_solve_mode();
    for _ in 0..60 {
        let (curve_point, tangent) = curve.deriv1(t)?;
        let (surface_point, du, dv) = surface.deriv1(u, v)?;
        let residual = curve_point.sub(surface_point);
        if residual.length() <= EPSILON {
            return Ok([t, u, v]);
        }
        let (solved, legacy_singular) = solve_three(
            [
                [tangent.x, -du.x, -dv.x],
                [tangent.y, -du.y, -dv.y],
                [tangent.z, -du.z, -dv.z],
            ],
            residual.scale(-1.0),
            mode,
        );
        let Some([mut step_t, mut step_u, mut step_v]) = solved else {
            match one_dimensional_step(curve, surface, [t, u, v], residual, tangent, [t0, t1])? {
                None => return Ok([t, u, v]),
                Some(next) => [t, u, v] = next,
            }
            continue;
        };
        step_t = step_t.clamp(-(t1 - t0) / 4.0, (t1 - t0) / 4.0);
        step_u = step_u.clamp(-(u1 - u0) / 4.0, (u1 - u0) / 4.0);
        step_v = step_v.clamp(-(v1 - v0) / 4.0, (v1 - v0) / 4.0);
        let next_t = (t + step_t).clamp(t0, t1);
        let next_u = fit_parameter(u + step_u, u0, u1, closed_u);
        let next_v = fit_parameter(v + step_v, v0, v1, closed_v);
        if legacy_singular {
            // Fallback: the legacy bar would have taken the 1-D step here. The Newton
            // step stands only when it leaves a strictly smaller residual.
            let legacy = one_dimensional_step(curve, surface, [t, u, v], residual, tangent, [t0, t1])?;
            let legacy_residual = match legacy {
                None => residual.length(),
                Some([lt, lu, lv]) => curve.evaluate(lt)?.sub(surface.evaluate(lu, lv)?).length(),
            };
            let newton_residual = curve.evaluate(next_t)?.sub(surface.evaluate(next_u, next_v)?).length();
            if !(newton_residual < legacy_residual) {
                match legacy {
                    None => return Ok([t, u, v]),
                    Some(next) => [t, u, v] = next,
                }
                continue;
            }
        }
        let stalled = (next_t - t).abs() <= 1e-15 * (t1 - t0)
            && (next_u - u).abs() <= 1e-15 * (u1 - u0)
            && (next_v - v).abs() <= 1e-15 * (v1 - v0);
        t = next_t;
        u = next_u;
        v = next_v;
        if stalled {
            return Ok([t, u, v]);
        }
    }
    Ok([t, u, v])
}

#[derive(Clone, Copy, Debug, Serialize)]
pub struct CurveSurfaceIntersection {
    pub t: f64,
    pub u: f64,
    pub v: f64,
    pub point: Vec3,
    pub gap: f64,
    pub tangential: bool,
}

pub fn intersect_curve_surface(
    curve: &NurbsCurve,
    surface: &NurbsSurface,
    tolerance: f64,
) -> Result<Vec<CurveSurfaceIntersection>, String> {
    let _lap = crate::projection_profile::Lap::enter(crate::projection_profile::LANE_INTERSECT_CURVE_SURFACE, surface);
    let seeds = sampled_seeds(curve, surface, tolerance)?;
    intersect_curve_surface_from_seeds(curve, surface, tolerance, seeds)
}

/// The general search's Newton seeds: the midpoint of every sample segment
/// of the curve whose box meets the surface's box and one of its span boxes.
fn sampled_seeds(curve: &NurbsCurve, surface: &NurbsSurface, tolerance: f64) -> Result<Vec<f64>, String> {
    let [t0, t1] = curve.domain()?;
    let surface_box = surface_bounds(surface)?.expanded(tolerance * 10.0);
    let sample_count =
        32usize.max((interior_knot_count(&curve.knots, curve.degree) + 1) * (curve.degree + 1) * 4);
    let mut samples = Vec::with_capacity(sample_count + 1);
    for index in 0..=sample_count {
        let t = t0 + (t1 - t0) * index as f64 / sample_count as f64;
        samples.push((t, curve.evaluate(t)?));
    }
    // The surface's held span boxes, pruned by their runs; built afresh only
    // where the surface holds none. Same seeds either way.
    let Some(spans) = surface.span_boxes() else {
        return seeds_from_span_bounds(&samples, surface, surface_box, tolerance);
    };
    Ok(seeds_from_span_cache(&samples, spans, surface_box, tolerance))
}

/// [`sampled_seeds`]' filter over the span boxes [`span_bounds`] builds on
/// every call.
fn seeds_from_span_bounds(
    samples: &[(f64, Vec3)],
    surface: &NurbsSurface,
    surface_box: Bounds,
    tolerance: f64,
) -> Result<Vec<f64>, String> {
    let span_boxes = span_bounds(surface)?;
    let mut seeds = Vec::new();
    for pair in samples.windows(2) {
        let segment_box = Bounds::from_points([pair[0].1, pair[1].1]).expanded(tolerance * 10.0);
        if segment_box.intersects_exact(surface_box)
            && span_boxes.iter().any(|span_box| segment_box.intersects_exact(span_box.expanded(tolerance * 10.0)))
        {
            seeds.push((pair[0].0 + pair[1].0) * 0.5);
        }
    }
    Ok(seeds)
}

/// The same filter over the surface's held span boxes
/// ([`NurbsSurface::span_boxes`]): built by [`crate::spatial::SurfaceSpanBoxes::of`]
/// from the same controls with the same `min`/`max` in the same order, they are
/// [`span_bounds`]' boxes bit for bit wherever it gives them (finite controls,
/// positive weights, a valid layout; elsewhere the caller builds them). A run's
/// box holds each member's, and subtracting or adding the same pad keeps the
/// order of the bounds, so a segment box that misses a run's padded box misses
/// every member's: skipping that run keeps the answer.
fn seeds_from_span_cache(
    samples: &[(f64, Vec3)],
    spans: &crate::spatial::SurfaceSpanBoxes,
    surface_box: Bounds,
    tolerance: f64,
) -> Vec<f64> {
    let pad = tolerance * 10.0;
    let boxes = spans.boxes();
    let meets = |segment_box: Bounds| {
        spans.runs().iter().enumerate().any(|(run, run_box)| {
            segment_box.intersects_exact(run_box.expanded(pad))
                && boxes[run * crate::spatial::SPAN_RUN..]
                    .iter()
                    .take(crate::spatial::SPAN_RUN)
                    .any(|span_box| segment_box.intersects_exact(span_box.expanded(pad)))
        })
    };
    let mut seeds = Vec::new();
    for pair in samples.windows(2) {
        let segment_box = Bounds::from_points([pair[0].1, pair[1].1]).expanded(pad);
        if segment_box.intersects_exact(surface_box) && meets(segment_box) {
            seeds.push((pair[0].0 + pair[1].0) * 0.5);
        }
    }
    seeds
}

/// [`intersect_curve_surface`] from the caller's own Newton seeds (curve
/// parameters): the same Newton, gap filter, duplicate guard and tangency
/// reading as the general search, only the seeds differ. The classifier's
/// exact ray lane (`crate::exact_line_surface`) seeds it with the closed-form
/// roots of a straight segment against an analytic carrier.
pub fn intersect_curve_surface_from_seeds(
    curve: &NurbsCurve,
    surface: &NurbsSurface,
    tolerance: f64,
    seeds: Vec<f64>,
) -> Result<Vec<CurveSurfaceIntersection>, String> {
    solve_counted(curve, surface, tolerance, &seeds, false)
}

/// [`intersect_curve_surface`] for a point classifier's ray: the same search,
/// with each Newton opened from the local foot. Only a ray caller may take it: it reads
/// the parity of transversal crossings and casts another direction on a
/// grazing hit, so a cluster of roots where a curve runs along the surface (an
/// edge on a face, where the two starts can keep different members of the
/// cluster) never decides its answer.
pub fn intersect_ray_surface(
    curve: &NurbsCurve,
    surface: &NurbsSurface,
    tolerance: f64,
) -> Result<Vec<CurveSurfaceIntersection>, String> {
    let _lap = crate::projection_profile::Lap::enter(crate::projection_profile::LANE_INTERSECT_CURVE_SURFACE, surface);
    let seeds = sampled_seeds(curve, surface, tolerance)?;
    let Some(kept) = hull_seeds(curve, surface, tolerance, &seeds) else {
        return solve_counted(curve, surface, tolerance, &seeds, true);
    };
    solve_counted(curve, surface, tolerance, &kept, true)
}

/// The seeds of [`intersect_ray_surface`] whose segment meets the stretch of a
/// straight `curve` inside a hull piece of `surface`;
/// `None` when the curve is not a straight segment or the patches cannot be
/// read, and every seed stays.
fn hull_seeds(curve: &NurbsCurve, surface: &NurbsSurface, tolerance: f64, seeds: &[f64]) -> Option<Vec<f64>> {
    // The piece boxes are read through one [`crate::curve_clear::PatchPieceReader`]
    // (no allocation per piece).
    if seeds.is_empty() || curve.degree != 1 || curve.control_points.len() != 2 {
        return None;
    }
    let [t0, t1] = curve.domain().ok()?;
    let (start, end) = (curve.control_points[0].point().ok()?, curve.control_points[1].point().ok()?);
    let (spans_u, spans_v) = crate::curve_clear::patch_span_counts(surface)?;
    // The span counts read the patches, so the reader finds them too.
    let mut reader = crate::curve_clear::PatchPieceReader::new(surface)?;
    // The seed segments of `sampled_seeds`, in the ray's own parameter s in [0, 1].
    let sample_count = 32usize.max((interior_knot_count(&curve.knots, curve.degree) + 1) * (curve.degree + 1) * 4);
    let step = 1.0 / sample_count as f64;
    let pad = tolerance * 10.0;
    let direction = end.sub(start);
    // The ray's stretch [s0, s1] inside a box padded by `pad` (slab clipping).
    let stretch = |lo: [f64; 3], hi: [f64; 3]| -> Option<[f64; 2]> {
        let (mut s0, mut s1) = (0.0f64, 1.0f64);
        for (k, (origin, delta)) in [(start.x, direction.x), (start.y, direction.y), (start.z, direction.z)].into_iter().enumerate() {
            let (low, high) = (lo[k] - pad, hi[k] + pad);
            if delta.abs() <= f64::MIN_POSITIVE {
                if origin < low || origin > high {
                    return None;
                }
                continue;
            }
            let (a, b) = ((low - origin) / delta, (high - origin) / delta);
            s0 = s0.max(a.min(b));
            s1 = s1.min(a.max(b));
            if s0 > s1 {
                return None;
            }
        }
        Some([s0, s1])
    };
    let mut stretches: Vec<[f64; 2]> = Vec::new();
    let mut pending: Vec<(usize, usize, [f64; 2], [f64; 2], u32)> =
        (0..spans_u).flat_map(|i| (0..spans_v).map(move |j| (i, j, [0.0, 1.0], [0.0, 1.0], 0))).collect();
    // A ray running along the surface keeps meeting pieces: past this many the
    // seeds all stay.
    let mut visits = 0usize;
    while let Some((i, j, range_u, range_v, depth)) = pending.pop() {
        visits += 1;
        if visits > 4096 {
            return None;
        }
        let (lo, hi) = reader.piece_box(i, j, range_u, range_v)?;
        let Some(along) = stretch(lo, hi) else {
            continue;
        };
        if along[1] - along[0] <= step || depth >= 12 {
            stretches.push(along);
            continue;
        }
        let (mu, mv) = (0.5 * (range_u[0] + range_u[1]), 0.5 * (range_v[0] + range_v[1]));
        for (u, v) in [([range_u[0], mu], [range_v[0], mv]), ([mu, range_u[1]], [range_v[0], mv]), ([range_u[0], mu], [mv, range_v[1]]), ([mu, range_u[1]], [mv, range_v[1]])] {
            pending.push((i, j, u, v, depth + 1));
        }
    }
    let span = t1 - t0;
    Some(
        seeds
            .iter()
            .copied()
            .filter(|&seed| {
                let s = (seed - t0) / span;
                stretches.iter().any(|&[a, b]| s + step >= a && s - step <= b)
            })
            .collect(),
    )
}

fn solve_counted(
    curve: &NurbsCurve,
    surface: &NurbsSurface,
    tolerance: f64,
    seeds: &[f64],
    ray: bool,
) -> Result<Vec<CurveSurfaceIntersection>, String> {
    if !ray {
        return solve_from_seeds(curve, surface, tolerance, seeds, false);
    }
    solve_from_seeds(curve, surface, tolerance, seeds, true)
}


fn solve_from_seeds(
    curve: &NurbsCurve,
    surface: &NurbsSurface,
    tolerance: f64,
    seeds: &[f64],
    local_start: bool,
) -> Result<Vec<CurveSurfaceIntersection>, String> {
    let [t0, t1] = curve.domain()?;
    let mut results: Vec<CurveSurfaceIntersection> = Vec::new();
    for &seed in seeds {
        let [t, u, v] = newton_curve_surface(curve, surface, seed, local_start)?;
        let on_curve = curve.evaluate(t)?;
        let on_surface = surface.evaluate(u, v)?;
        let gap = on_curve.sub(on_surface).length();
        if gap > tolerance {
            continue;
        }
        let tangent = curve.deriv1(t)?.1;
        // Two hits are the SAME hit when they are at the same PLACE, and the
        // chord test below is what measures that. This parameter test only has
        // to absorb two seeds landing on one root a few ulps apart — and it
        // converts the caller's 3D tolerance into a parameter tolerance by
        // dividing by the curve's speed, a quotient that is unbounded where the
        // speed is not. At a stationary parameter the `EPSILON` floor makes it
        // `1e-7 / 1e-12 * 10 = 1e6`, wider than any curve's domain, so every
        // earlier hit on the curve reads as a duplicate and a legitimate
        // intersection AT a cusp is discarded unless it happens to be first.
        // An involute flank's speed is `r_base * t`, so a gear profile carries
        // one such cusp per flank per tooth: this is the 2026-09-14 herringbone
        // report's root cause one lane over, where it is silent rather than
        // loud.
        //
        // The cap is the curve's OWN domain, which is the only scale this test
        // has: 1e-6 of it keeps the ulp-absorbing job (nine orders above the
        // `1e-15 * (t1 - t0)` stall the Newton above exits on, three above the
        // 1e-9 floor this rule already had) and drops the unbounded one. Two
        // seeds on the same cusp root can land further apart than that in
        // parameter, but not in space, and the chord test catches them.
        let uncapped = ((tolerance / tangent.length().max(EPSILON)) * 10.0).max((t1 - t0) * 1e-9);
        let parameter_tolerance = uncapped.min((t1 - t0) * 1e-6);
        if results.iter().any(|result| {
            (result.t - t).abs() <= parameter_tolerance
                || result.point.sub(on_curve).length() <= tolerance * 10.0
        }) {
            continue;
        }
        let normal = surface.normal(u, v).ok();
        let tangential = normal
            .and_then(|normal| {
                tangent
                    .normalized()
                    .ok()
                    .map(|unit| normal.dot(unit).abs() <= 1e-3)
            })
            .unwrap_or(false);
        results.push(CurveSurfaceIntersection {
            t,
            u,
            v,
            point: on_curve.add(on_surface).scale(0.5),
            gap,
            tangential,
        });
    }
    results.sort_by(|a, b| a.t.total_cmp(&b.t));
    Ok(results)
}

