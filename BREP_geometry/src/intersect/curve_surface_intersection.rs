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

fn solve_three(matrix: [[f64; 3]; 3], rhs: Vec3) -> Option<[f64; 3]> {
    let a = matrix;
    let determinant = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
        - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    let scale: f64 = a.iter().flatten().map(|value| value.abs()).sum();
    if determinant.abs() <= 1e-14 * scale.max(1.0).powi(3) {
        return None;
    }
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

/// `BREP_CS_NEWTON_LOCAL_START` (default on; =0 opens from the global foot): on a classifier's ray
/// ([`intersect_ray_surface`]), each seed's Newton opens from
/// the local foot of its curve point ([`crate::projection::project_point_to_surface_local`]:
/// Newton from the seed grid's nearest sample) instead of the nearest point of
/// the whole surface. The opening foot is only a start: the Newton then solves
/// curve = surface on its own, and the gap filter and duplicate guard read its
/// answer as before. On a ray through a winding carrier the global stage was
/// nine tenths of each Newton's cost.
pub fn newton_local_start_enabled() -> bool {
    switch!("BREP_CS_NEWTON_LOCAL_START", true)
}

/// `BREP_CS_NEWTON_LOCAL_START_CHECK=1` (with the start switch on): solve every
/// call from both starts, return the local one's answer, and count (and print)
/// each opening foot more than the model tolerance from the global one's and
/// each call whose hits differ ([`newton_start_check_counts`]).
fn newton_local_start_check() -> bool {
    switch!("BREP_CS_NEWTON_LOCAL_START_CHECK", false)
}

static START_CHECK_CALLS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static START_CHECK_FEET: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static START_CHECK_FOOT_DISAGREEMENTS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static START_CHECK_HIT_DISAGREEMENTS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// What the check mode has compared in this process: `(calls, opening feet,
/// feet apart by more than the model tolerance, calls whose hits differ)`.
pub fn newton_start_check_counts() -> (u64, u64, u64, u64) {
    use std::sync::atomic::Ordering::Relaxed;
    (
        START_CHECK_CALLS.load(Relaxed),
        START_CHECK_FEET.load(Relaxed),
        START_CHECK_FOOT_DISAGREEMENTS.load(Relaxed),
        START_CHECK_HIT_DISAGREEMENTS.load(Relaxed),
    )
}

/// The Newton's opening foot of `point`: local or the whole surface's nearest.
/// In check mode the local start also reads the global foot and counts the two
/// apart by more than the model tolerance.
fn opening_foot(surface: &NurbsSurface, point: Vec3, local: bool, check: bool) -> Result<[f64; 2], String> {
    if !local {
        let projection = project_point_to_surface(surface, point)?;
        return Ok([projection.u, projection.v]);
    }
    let projection = crate::projection::project_point_to_surface_local(surface, point)?;
    if check {
        use std::sync::atomic::Ordering::Relaxed;
        START_CHECK_FEET.fetch_add(1, Relaxed);
        let nearest = project_point_to_surface(surface, point)?;
        let apart = projection.point.sub(nearest.point).length();
        if apart > crate::tolerance::DEFAULT_MODEL {
            START_CHECK_FOOT_DISAGREEMENTS.fetch_add(1, Relaxed);
            eprintln!(
                "cs newton start check: foot apart {apart:.3e} (local {:.3e} at ({:.9},{:.9}), nearest {:.3e} at ({:.9},{:.9}))",
                projection.distance, projection.u, projection.v, nearest.distance, nearest.u, nearest.v
            );
        }
    }
    Ok([projection.u, projection.v])
}

fn newton_curve_surface(
    curve: &NurbsCurve,
    surface: &NurbsSurface,
    seed: f64,
    local_start: bool,
    check: bool,
) -> Result<[f64; 3], String> {
    let [t0, t1] = curve.domain()?;
    let [u0, u1] = surface.domain_u()?;
    let [v0, v1] = surface.domain_v()?;
    let (closed_u, closed_v) = surface.closed_directions()?;
    let mut t = seed;
    let [mut u, mut v] = opening_foot(surface, curve.evaluate(t)?, local_start, check)?;
    for _ in 0..60 {
        let (curve_point, tangent) = curve.deriv1(t)?;
        let (surface_point, du, dv) = surface.deriv1(u, v)?;
        let residual = curve_point.sub(surface_point);
        if residual.length() <= EPSILON {
            return Ok([t, u, v]);
        }
        let Some([mut step_t, mut step_u, mut step_v]) = solve_three(
            [
                [tangent.x, -du.x, -dv.x],
                [tangent.y, -du.y, -dv.y],
                [tangent.z, -du.z, -dv.z],
            ],
            residual.scale(-1.0),
        ) else {
            if tangent.length_squared() <= EPSILON {
                return Ok([t, u, v]);
            }
            let next_t = (t - residual.dot(tangent) / tangent.length_squared()).clamp(t0, t1);
            if (next_t - t).abs() <= 1e-15 * (t1 - t0) {
                return Ok([t, u, v]);
            }
            t = next_t;
            // The next iterate's foot, continued from this one's: the Newton
            // is on ONE sheet, and the nearest point of the whole surface to
            // the stepped curve point can be on another.
            let projection =
                crate::projection::project_point_to_surface_from_seed(surface, curve.evaluate(t)?, [u, v])?;
            u = projection.u;
            v = projection.v;
            continue;
        };
        step_t = step_t.clamp(-(t1 - t0) / 4.0, (t1 - t0) / 4.0);
        step_u = step_u.clamp(-(u1 - u0) / 4.0, (u1 - u0) / 4.0);
        step_v = step_v.clamp(-(v1 - v0) / 4.0, (v1 - v0) / 4.0);
        let next_t = (t + step_t).clamp(t0, t1);
        let next_u = fit_parameter(u + step_u, u0, u1, closed_u);
        let next_v = fit_parameter(v + step_v, v0, v1, closed_v);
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

/// Whether the duplicate guard's parameter tolerance is capped by the curve's
/// domain. `BREP_CS_DUPLICATE_CAP=0` restores the uncapped tolerance, which at
/// a stationary parameter is 1e6 and swallows every other hit on the curve.
fn duplicate_cap_enabled() -> bool {
    switch!("BREP_CS_DUPLICATE_CAP", true)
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
    let (cached, check) = (sampled_seeds_span_cache_enabled(), sampled_seeds_span_cache_check());
    if !(cached || check) {
        return seeds_from_span_bounds(&samples, surface, surface_box, tolerance);
    }
    let Some(spans) = surface.span_boxes() else {
        return seeds_from_span_bounds(&samples, surface, surface_box, tolerance);
    };
    let read = seeds_from_span_cache(&samples, spans, surface_box, tolerance);
    if !check {
        return Ok(read);
    }
    let built = seeds_from_span_bounds(&samples, surface, surface_box, tolerance)?;
    let bits = |seeds: &[f64]| seeds.iter().map(|seed| seed.to_bits()).collect::<Vec<_>>();
    // One write per line: worker processes share the stream.
    let line = format!("SAMPLED_SEEDS_SPAN_CACHE seeds={} disagree={} applied={cached}\n", built.len(), bits(&built) != bits(&read));
    let _ = std::io::Write::write_all(&mut std::io::stderr(), line.as_bytes());
    Ok(if cached { read } else { built })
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

/// `BREP_SAMPLED_SEEDS_SPAN_CACHE` (default on since 0.37.0, `=0` restores the old path): the general search's seed
/// filter reads the surface's held span boxes, pruned by their runs, instead
/// of building the span boxes on every call. Same seeds
/// ([`seeds_from_span_cache`]).
fn sampled_seeds_span_cache_enabled() -> bool {
    switch!("BREP_SAMPLED_SEEDS_SPAN_CACHE", true)
}

/// `BREP_SAMPLED_SEEDS_SPAN_CACHE_CHECK=1`: both filters run and one
/// `SAMPLED_SEEDS_SPAN_CACHE` line per call compares the seeds bit for bit;
/// the answer is the one `BREP_SAMPLED_SEEDS_SPAN_CACHE` selects.
fn sampled_seeds_span_cache_check() -> bool {
    switch!("BREP_SAMPLED_SEEDS_SPAN_CACHE_CHECK", false)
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
/// with each Newton opened from the local foot when
/// `BREP_CS_NEWTON_LOCAL_START` is on. Only a ray caller may take it: it reads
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
    if !ray_hull_seeds_enabled() {
        return solve_counted(curve, surface, tolerance, &seeds, true);
    }
    let Some(kept) = hull_seeds(curve, surface, tolerance, &seeds) else {
        return solve_counted(curve, surface, tolerance, &seeds, true);
    };
    let hits = solve_counted(curve, surface, tolerance, &kept, true)?;
    if ray_hull_seeds_check() {
        let every = solve_counted(curve, surface, tolerance, &seeds, true)?;
        assert!(
            same_hits(&hits, &every, tolerance),
            "BREP_RAY_HULL_SEEDS_CHECK: {} of {} seeds read t {:?}, every seed read t {:?}",
            kept.len(),
            seeds.len(),
            hits.iter().map(|hit| hit.t).collect::<Vec<_>>(),
            every.iter().map(|hit| hit.t).collect::<Vec<_>>()
        );
    }
    Ok(hits)
}

/// `BREP_RAY_HULL_SEEDS` (default on; `=0` keeps every seed): a straight ray's Newton seeds are kept
/// only where the ray meets the surface's Bezier hulls. Each knot-span patch is
/// halved (de Casteljau) while the ray passes through its control box, down to
/// boxes whose stretch of the ray is under one seed segment; a seed whose
/// segment meets none of those stretches cannot reach a hit there, since the
/// surface lies in the hull of each piece's controls (positive weights). A
/// classifier's ray across a height-field slab took 32 seeds, each a Newton
/// opened by a point projection, for about one hit.
/// `BREP_RAY_HULL_SEEDS_CHECK=1` turns it on and also solves from every seed,
/// stopping where the hits differ.
fn ray_hull_seeds_enabled() -> bool {
    ray_hull_seeds_check() || switch!("BREP_RAY_HULL_SEEDS", true)
}

fn ray_hull_seeds_check() -> bool {
    switch!("BREP_RAY_HULL_SEEDS_CHECK", false)
}

/// The seeds of [`intersect_ray_surface`] whose segment meets the stretch of a
/// straight `curve` inside a hull piece of `surface` ([`ray_hull_seeds_enabled`]);
/// `None` when the curve is not a straight segment or the patches cannot be
/// read, and every seed stays.
fn hull_seeds(curve: &NurbsCurve, surface: &NurbsSurface, tolerance: f64, seeds: &[f64]) -> Option<Vec<f64>> {
    let (flat, check) = (ray_hull_flat_enabled(), ray_hull_flat_check());
    if !check {
        return hull_seeds_with(curve, surface, tolerance, seeds, flat);
    }
    let (nested, read) = (hull_seeds_with(curve, surface, tolerance, seeds, false), hull_seeds_with(curve, surface, tolerance, seeds, true));
    let bits = |kept: &Option<Vec<f64>>| kept.as_ref().map(|kept| kept.iter().map(|seed| seed.to_bits()).collect::<Vec<_>>());
    // One write per line: worker processes share the stream.
    let line = format!("RAY_HULL_FLAT kept={} disagree={} applied={flat}\n", nested.as_ref().map_or(-1, |kept| kept.len() as i64), bits(&nested) != bits(&read));
    let _ = std::io::Write::write_all(&mut std::io::stderr(), line.as_bytes());
    if flat { read } else { nested }
}

/// `BREP_RAY_HULL_FLAT` (default on since 0.37.0, `=0` restores the old path): [`hull_seeds`] reads its piece boxes
/// through one [`crate::curve_clear::PatchPieceReader`] (no allocation per
/// piece) instead of [`crate::curve_clear::patch_piece_box`]; every box is
/// the same, so the kept seeds are.
fn ray_hull_flat_enabled() -> bool {
    switch!("BREP_RAY_HULL_FLAT", true)
}

/// `BREP_RAY_HULL_FLAT_CHECK=1`: both readings run and one `RAY_HULL_FLAT`
/// line per ray compares the kept seeds bit for bit; the answer is the one
/// `BREP_RAY_HULL_FLAT` selects.
fn ray_hull_flat_check() -> bool {
    switch!("BREP_RAY_HULL_FLAT_CHECK", false)
}

fn hull_seeds_with(curve: &NurbsCurve, surface: &NurbsSurface, tolerance: f64, seeds: &[f64], flat: bool) -> Option<Vec<f64>> {
    if seeds.is_empty() || curve.degree != 1 || curve.control_points.len() != 2 {
        return None;
    }
    let [t0, t1] = curve.domain().ok()?;
    let (start, end) = (curve.control_points[0].point().ok()?, curve.control_points[1].point().ok()?);
    let (spans_u, spans_v) = crate::curve_clear::patch_span_counts(surface)?;
    // The span counts read the patches, so the reader finds them too.
    let mut reader = if flat { Some(crate::curve_clear::PatchPieceReader::new(surface)?) } else { None };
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
        let (lo, hi) = match reader.as_mut() {
            Some(reader) => reader.piece_box(i, j, range_u, range_v)?,
            None => crate::curve_clear::patch_piece_box(surface, i, j, range_u, range_v)?,
        };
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
    if !ray || !newton_local_start_enabled() {
        return solve_from_seeds(curve, surface, tolerance, seeds, false, false);
    }
    if !newton_local_start_check() {
        return solve_from_seeds(curve, surface, tolerance, seeds, true, false);
    }
    let local = solve_from_seeds(curve, surface, tolerance, seeds, true, true)?;
    let global = solve_from_seeds(curve, surface, tolerance, seeds, false, false)?;
    START_CHECK_CALLS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    if !same_hits(&local, &global, tolerance) {
        START_CHECK_HIT_DISAGREEMENTS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let read = |hits: &[CurveSurfaceIntersection]| hits.iter().map(|hit| hit.t).collect::<Vec<_>>();
        eprintln!(
            "cs newton start check: hits differ: local t {:?} global t {:?}",
            read(&local),
            read(&global)
        );
    }
    Ok(local)
}

/// The two starts read the same hits: as many, each at the same place within
/// the duplicate guard's chord (`tolerance * 10`), with the same tangency.
fn same_hits(first: &[CurveSurfaceIntersection], second: &[CurveSurfaceIntersection], tolerance: f64) -> bool {
    first.len() == second.len()
        && first.iter().zip(second).all(|(a, b)| {
            a.point.sub(b.point).length() <= tolerance * 10.0 && a.tangential == b.tangential
        })
}

fn solve_from_seeds(
    curve: &NurbsCurve,
    surface: &NurbsSurface,
    tolerance: f64,
    seeds: &[f64],
    local_start: bool,
    check: bool,
) -> Result<Vec<CurveSurfaceIntersection>, String> {
    let [t0, t1] = curve.domain()?;
    let mut results: Vec<CurveSurfaceIntersection> = Vec::new();
    for &seed in seeds {
        let [t, u, v] = newton_curve_surface(curve, surface, seed, local_start, check)?;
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
        // Escape hatch for tamper-verification:
        // BREP_CS_DUPLICATE_CAP=0 restores the uncapped tolerance.
        let uncapped = ((tolerance / tangent.length().max(EPSILON)) * 10.0).max((t1 - t0) * 1e-9);
        let capped = uncapped.min((t1 - t0) * 1e-6);
        let parameter_tolerance = if duplicate_cap_enabled() { capped } else { uncapped };
        if let Some(result) = results.iter().find(|result| {
            (result.t - t).abs() <= parameter_tolerance
                || result.point.sub(on_curve).length() <= tolerance * 10.0
        }) {
            // The only drops the cap changes: a PARAMETER-only match (the two
            // hits are apart in space) that the capped tolerance would keep. A
            // hit dropped here leaves no trace anywhere else, so name it when
            // asked: `BREP_DEBUG_CS_DUPLICATE=1`. With the cap on this prints
            // nothing by construction; under `BREP_CS_DUPLICATE_CAP=0` it counts
            // what the cap recovers.
            let chord = result.point.sub(on_curve).length();
            let gap = (result.t - t).abs();
            if chord > tolerance * 10.0
                && gap > capped
                && crate::env_read::var("BREP_DEBUG_CS_DUPLICATE").is_ok()
            {
                eprintln!(
                    "cs-duplicate: dropped t={t:.12} against t={:.12} gap={gap:.6e} ptol={parameter_tolerance:.6e} \
                     chord={chord:.6e} |tangent|={:.6e} domain=[{t0:.6},{t1:.6}] tolerance={tolerance:.3e}",
                    result.t,
                    tangent.length(),
                );
            }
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

