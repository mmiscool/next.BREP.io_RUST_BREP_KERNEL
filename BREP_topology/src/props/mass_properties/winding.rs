use super::*;

/// How far a loop travels along its own pcurves in one parameter: nothing, one
/// period forward or back, or something this path does not handle (a partial
/// or double wind, a loop broken by a jump inside a coedge).
fn winding(travel: f64, period: f64) -> Option<i32> {
    let tolerance = 1e-3 * period.abs().max(1e-300);
    if travel.abs() < tolerance {
        Some(0)
    } else if (travel - period).abs() < tolerance {
        Some(1)
    } else if (travel + period).abs() < tolerance {
        Some(-1)
    } else {
        None
    }
}

/// Integrate `kinds` over a periodic face whose loops WIND — every loop either
/// closes in the covering plane or runs one full period in the surface's
/// periodic direction (a rim, a pole line, a wavy full-wrap cut) — or return
/// None when the face is not that shape.
///
/// Such loops bound no region of the covering plane, which is why the chord
/// polygon paths treat them by rebuilding a proxy region. This path needs no
/// region: with `G(u, v) = ∫_{v0}^{v} g(u, s) ds` the integral of `g` over
/// the material between u-winding loops is `∮ −G du` along the loops' pcurves
/// alone (Green's theorem in the covering plane; the two cuts along the seam
/// carry `G` at `u0` and `u0 + period`, equal because `g` is periodic, and
/// cancel; a collapsed pole line at `v0` contributes nothing and one at `v1`
/// the whole column). A v-winding face swaps the roles (`H(u, v) = ∫_{u0}^{u}
/// g(s, v) ds`, `∮ H dv`). Every station is a pcurve Gauss point with the
/// antiderivative taken by Gauss across the surface's knot spans, so the
/// trim is read exactly as given — no chord, no proxy, no sample count.
/// Loops that do not wind (a hole inside the band) integrate the same way.
/// The overall orientation is normalised through the area, as the polygon
/// path does, and `same_sense` enters through the weighted normal.
///
/// Singly periodic surfaces only. On a torus two winding loops bound two
/// strips — between them and across the other seam — and only the loops'
/// orientation says which one is material; normalising through the area
/// would always pick the strip between them. Those faces stay with the
/// biperiodic band analysis (`biperiodic_band_range`), which reads the
/// orientation against `same_sense` for exactly that choice.
pub fn winding_band_integral(
    face: &FaceRecord,
    kinds: &[Integrand],
) -> Result<Option<Vec<f64>>, String> {
    winding_band_integral_with(face, kinds, 1)
}

/// `winding_band_integral` with every pcurve span (after the surface-knot
/// cuts) subdivided `refine` times — a convergence check for the tests; the
/// integrator itself runs at 1.
pub fn winding_band_integral_with(
    face: &FaceRecord,
    kinds: &[Integrand],
    refine: usize,
) -> Result<Option<Vec<f64>>, String> {
    static POLE_GAUGE: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    let pole_gauge = *POLE_GAUGE.get_or_init(|| {
        brep_geometry::env_read::var("BREP_MASS_SPHERE_POLE_GAUGE").as_deref() != Ok("0")
    });
    winding_band_integral_with_pole_gauge(face, kinds, refine, pole_gauge)
}

pub fn winding_band_integral_with_pole_gauge(
    face: &FaceRecord,
    kinds: &[Integrand],
    refine: usize,
    pole_gauge: bool,
) -> Result<Option<Vec<f64>>, String> {
    let (closed_u, closed_v) = face.surface.closed_directions()?;
    if closed_u == closed_v {
        return Ok(None);
    }
    let [u0, u1] = face.surface.domain_u()?;
    let [v0, v1] = face.surface.domain_v()?;
    let (mut winds_u, mut winds_v) = (false, false);
    let mut net_u = 0;
    for loop_record in &face.loops {
        let (mut travel_u, mut travel_v) = (0.0, 0.0);
        for coedge in &loop_record.coedges {
            let [t0, t1] = coedge.pcurve.domain()?;
            let start = coedge.pcurve.evaluate(t0)?;
            let end = coedge.pcurve.evaluate(t1)?;
            travel_u += end.x - start.x;
            travel_v += end.y - start.y;
        }
        match (winding(travel_u, u1 - u0), winding(travel_v, v1 - v0)) {
            (Some(0), Some(0)) => {}
            (Some(w), Some(0)) if closed_u => {
                winds_u = true;
                net_u += w;
            }
            (Some(0), Some(_)) if closed_v => winds_v = true,
            _ => return Ok(None),
        }
    }
    let p_is_u = match (winds_u, winds_v) {
        (true, false) => true,
        (false, true) => false,
        _ => return Ok(None),
    };
    if pole_gauge && p_is_u && net_u != 0 && complete_sphere(face)? {
        // A rim enclosing a pole is closed on the sphere but open in its
        // chart. Base the primitive at the retained pole: taking the sign
        // of a primitive based at v0 always selects the v0 cap. Choosing v1
        // is equivalent to adding the whole-carrier gauge contribution,
        // without cancellation when the retained cap is very small.
        // Balanced rims, including explicit pole lines, need no correction.
        let sign = if face.same_sense { 1.0 } else { -1.0 };
        if net_u.abs() == 1 {
            let from_upper = sign * net_u as f64 > 0.0;
            let mut values = winding_loops_integral_oriented(face, kinds, true, refine, false, from_upper, false)?;
            for value in &mut values {
                *value *= sign;
            }
            return Ok(Some(values));
        }
    }
    // ONE-POLE CARRIERS (`BREP_MASS_SINGLE_POLE_GAUGE`, default on, =0
    // restores): a rim on a surface that collapses to a point at exactly one
    // end of its cross parameter (a dome written as a rational B-spline with a
    // row of control points at the pole, step-conformance's dome_nurbs) bounds
    // the cap between it and that pole, the only side the loop closes. The
    // primitive is based at the pole. Based at v0 while the pole is at v1, it
    // read the strip from v0 to a rim lying at v0: area and volume 0.
    if p_is_u && net_u != 0 && crate::switch!("BREP_MASS_SINGLE_POLE_GAUGE", true) {
        if let Some(pole_at_v1) = single_pole_end(face, [u0, u1], [v0, v1])? {
            return Ok(Some(winding_loops_integral_oriented(face, kinds, true, refine, true, pole_at_v1, false)?));
        }
    }
    Ok(Some(winding_loops_integral(face, kinds, p_is_u, refine)?))
}

/// Whether the carrier collapses to one point along exactly one of its end
/// iso lines `v = v0`, `v = v1`: `Some(true)` for `v1`, `Some(false)` for
/// `v0`, `None` for neither or both. Collapsed means 33 stations along the
/// line within a billionth of the carrier's size of each other.
fn single_pole_end(face: &FaceRecord, [u0, u1]: [f64; 2], [v0, v1]: [f64; 2]) -> Result<Option<bool>, String> {
    let line = |v: f64| -> Result<Vec<Vec3>, String> {
        (0..=32).map(|k| face.surface.evaluate(u0 + (u1 - u0) * k as f64 / 32.0, v)).collect()
    };
    let (low, high) = (line(v0)?, line(v1)?);
    let size = low.iter().chain(&high).map(|p| p.sub(low[0]).length()).fold(0.0f64, f64::max).max(1e-300);
    let collapsed = |points: &[Vec3]| points.iter().all(|p| p.sub(points[0]).length() <= 1e-9 * size);
    Ok(match (collapsed(&low), collapsed(&high)) {
        (false, true) => Some(true),
        (true, false) => Some(false),
        _ => None,
    })
}

/// The boundary integral itself: `∮ −G du` (or `∮ H dv`) over every loop of
/// `face`, `G` the antiderivative across the cross parameter from the domain
/// start, every pcurve span cut at the surface's knot levels. Orientation is
/// normalised through the area, so the result is the material between the
/// winding loops read positively. `refine` subdivides every span (a
/// convergence check); the integrators call with 1.
///
/// The caller decides that the face's loops wind in `p_is_u` and that the
/// region between them is the one wanted: [`winding_band_integral_with`]
/// for a singly periodic surface (where the choice is forced), and the
/// bi-periodic band path (`biperiodic_band_integral`) for a torus strip
/// whose rims are not iso lines, where `complement` has already been read
/// off the rims' orientation and only the strip's quadrature is needed.
pub fn winding_loops_integral(
    face: &FaceRecord,
    kinds: &[Integrand],
    p_is_u: bool,
    refine: usize,
) -> Result<Vec<f64>, String> {
    winding_loops_integral_oriented(face, kinds, p_is_u, refine, true, false, false)
}

pub(super) fn lifted_loops_integral(face: &FaceRecord, kinds: &[Integrand], p_is_u: bool, refine: usize) -> Result<Vec<f64>, String> {
    winding_loops_integral_oriented(face, kinds, p_is_u, refine, true, false, true)
}

fn winding_loops_integral_oriented(
    face: &FaceRecord,
    kinds: &[Integrand],
    p_is_u: bool,
    refine: usize,
    normalize: bool,
    from_upper: bool,
    periodic_cross: bool,
) -> Result<Vec<f64>, String> {
    let [u0, u1] = face.surface.domain_u()?;
    let [v0, v1] = face.surface.domain_v()?;
    let sign = if face.same_sense { 1.0 } else { -1.0 };
    let (u_breaks, v_breaks) = surface_breaks(&face.surface)?;
    let primitive = if periodic_cross { periodic_antiderivative } else { antiderivative };
    // Along a pcurve the integrand is `G(u(t), v(t))`, and `G` changes
    // polynomial piece wherever `u(t)` crosses one of the SURFACE's u-knots
    // (a rational sphere's four arcs, say); the pcurve's own knots know
    // nothing of those. A single-span pole line or rim over four surface
    // spans read by one Gauss rule was 0.3% off — so every span is cut at
    // the crossings too.
    let (level_breaks, level_period) = if p_is_u { (&u_breaks, u1 - u0) } else { (&v_breaks, v1 - v0) };
    // Every requested kind plus the area, which fixes the orientation.
    let all_kinds: Vec<Integrand> = kinds
        .iter()
        .copied()
        .chain(std::iter::once(Integrand::Area))
        .collect();
    let mut totals = vec![0.0f64; all_kinds.len()];
    let mut inner = vec![0.0f64; all_kinds.len()];
    // The antiderivative crosses the same knot spans at every station; its
    // weight roots are read once per cell here.
    let mut rules = rule::SurfaceRules::new(&face.surface)?;
    for loop_record in &face.loops {
        let mut joins = Vec::new();
        if switch!("BREP_MASS_TRIM_JOINS", true) {
            for (index, coedge) in loop_record.coedges.iter().enumerate() {
                let next = &loop_record.coedges[(index + 1) % loop_record.coedges.len()];
                let end = coedge.pcurve.evaluate(coedge.pcurve.domain()?[1])?;
                let mut start = next.pcurve.evaluate(next.pcurve.domain()?[0])?;
                // Reconnect in the covering chart. A whole-period seam jump
                // is not a closing chord, but the remaining real gap is.
                if p_is_u || periodic_cross {
                    start.x += ((end.x - start.x) / (u1 - u0)).round() * (u1 - u0);
                }
                if !p_is_u || periodic_cross {
                    start.y += ((end.y - start.y) / (v1 - v0)).round() * (v1 - v0);
                }
                // The primitive's differential is du (or dv). A join with
                // exactly zero travel in that direction contributes zero.
                if if p_is_u { end.x != start.x } else { end.y != start.y } {
                    joins.push(crate::make_line(
                        Vec3::new(end.x, end.y, 0.0), Vec3::new(start.x, start.y, 0.0),
                    )?);
                }
            }
        }
        for curve in loop_record.coedges.iter().map(|coedge| &coedge.pcurve).chain(joins.iter()) {
            let mut spans = split_at_surface_breaks(curve, curve_breaks(curve)?, level_breaks, level_period, p_is_u, true)?;
            if refine > 1 {
                let coarse = std::mem::take(&mut spans);
                for pair in coarse.windows(2) {
                    for k in 0..refine {
                        spans.push(pair[0] + (pair[1] - pair[0]) * k as f64 / refine as f64);
                    }
                }
                spans.push(*coarse.last().unwrap());
            }
            for pair in spans.windows(2) {
                // The pcurve's own weights decide this span's panels and
                // order; the antiderivative across the cross parameter asks
                // the SURFACE's weights the same question.
                for panel in rule::curve_panels(curve, pair[0], pair[1])? {
                    for (parameter, weight) in panel.stations() {
                        let (uv, tangent) = curve.deriv1(parameter)?;
                        if p_is_u {
                            primitive(face, &all_kinds, uv.x, if from_upper { v1 } else { v0 }, uv.y, &v_breaks, sign, true, &mut inner, &mut rules)?;
                            for (total, value) in totals.iter_mut().zip(&inner) {
                                *total -= weight * tangent.x * value;
                            }
                        } else {
                            primitive(face, &all_kinds, uv.y, u0, uv.x, &u_breaks, sign, false, &mut inner, &mut rules)?;
                            for (total, value) in totals.iter_mut().zip(&inner) {
                                *total += weight * tangent.y * value;
                            }
                        }
                    }
                }
            }
        }
    }
    let orientation = if normalize { totals[kinds.len()].signum() } else { 1.0 };
    Ok(totals[..kinds.len()].iter().map(|v| v * orientation).collect())
}

/// The gauge correction requires both poles of the spherical support, in
/// increasing latitude order. Partial carriers keep their existing reading.
fn complete_sphere(face: &FaceRecord) -> Result<bool, String> {
    let Some(crate::AnalyticSurface::Sphere { frame, radius }) = face.surface.analytic() else {
        return Ok(false);
    };
    let [u0, _] = face.surface.domain_u()?;
    let [v0, v1] = face.surface.domain_v()?;
    let south = face.surface.evaluate(u0, v0)?;
    let north = face.surface.evaluate(u0, v1)?;
    let pole = frame.axis.scale(*radius);
    let tolerance = 1e-8 * radius;
    Ok(south.sub(frame.origin.sub(pole)).length() <= tolerance
        && north.sub(frame.origin.add(pole)).length() <= tolerance)
}

/// The pcurve's spans cut further wherever its `u` (`take_u`) or `v`
/// coordinate crosses one of the surface's knot levels, taken modulo the
/// period so a pcurve carried beyond the domain (a crease crossing the seam)
/// meets the same levels. Crossings are bracketed on 32 samples per span
/// and bisected; a segment lying on a level is not a crossing.
///
/// `cut_on_level` decides what a sample sitting exactly ON a level is. For
/// this module's integrand it is a cut: the antiderivative `G` is taken
/// ACROSS the surface's knot spans, so a trim lying on a level changes piece
/// there. For a caller whose integrand is a function of the point and the
/// tangent alone — `brep/soundness.rs`'s vector-area closure — it is not:
/// nothing about the integrand changes ALONG a level, and cutting there turns
/// one iso-line trim into thirty-one spans that integrate to what one span
/// already read.
///
/// Both readings still cut where the trim CROSSES a level, which is the cut
/// that carries the accuracy: the surface's derivative jumps across a knot
/// line, so a Gauss rule read straight through one has a kink inside it.
/// Measured on the notched cap's `F7` (`vector_area_census document`, 18
/// faces), the three readings of the same shell:
///
/// ```text
/// no cut at a knot at all      residual 4.941978e-6   error bar 6.820e-7      0.72 s
/// cut at every on-level sample residual 5.106706e-6   error bar 4.196e-10   807,012 spans, 9.37 s
/// this, the lying-on skipped   residual 5.106706e-6   error bar 4.204e-10    29,428 spans, 0.34 s
/// ```
///
/// The residual is the same number to seven figures either way it is cut, and
/// the error bar under it is the same 4.2e-10; what the skip drops is 27x the
/// spans and 27x the wall clock. Without any cut the residual is only seven
/// times its own error bar, which is not a measurement.
pub fn split_at_surface_breaks(
    pcurve: &NurbsCurve,
    spans: Vec<f64>,
    levels: &[f64],
    period: f64,
    take_u: bool,
    cut_on_level: bool,
) -> Result<Vec<f64>, String> {
    let interior: Vec<f64> = levels[1..levels.len().saturating_sub(1)].to_vec();
    // The same levels, sorted, for the windowed walk below (`BREP_SURFACE_BREAKS_WINDOW`)
    // and the hull test (`BREP_SURFACE_BREAKS_HULL`).
    let window = surface_breaks_window();
    // The hull test needs a valid curve (so no sample below could have
    // failed) and a finite positive period (so the level images are a
    // finite, ordered family).
    let hull = surface_breaks_hull()
        && !levels.is_empty()
        && period.is_finite()
        && period > 0.0
        && pcurve.domain().is_ok();
    let sorted: Vec<f64> = if window || hull {
        let mut sorted: Vec<f64> = interior.iter().copied().chain(levels.first().copied()).collect();
        sorted.sort_by(f64::total_cmp);
        sorted
    } else {
        Vec::new()
    };
    let coordinate = |t: f64| -> Result<f64, String> {
        let uv = pcurve.evaluate(t)?;
        Ok(if take_u { uv.x } else { uv.y })
    };
    let mut out = Vec::with_capacity(spans.len() * 2);
    for pair in spans.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        out.push(a);
        if b - a <= 0.0 {
            continue;
        }
        if hull && hull_clears_levels(pcurve, a, b, &sorted, period, take_u) {
            continue;
        }
        const SAMPLES: usize = 32;
        // Taken up front because the on-level decision below reads the NEXT
        // sample as well as the previous one.
        let mut sampled = Vec::with_capacity(SAMPLES + 1);
        for k in 0..=SAMPLES {
            sampled.push(coordinate(a + (b - a) * k as f64 / SAMPLES as f64)?);
        }
        let mut previous_t = a;
        let mut previous_c = sampled[0];
        let mut cuts = Vec::new();
        for k in 1..=SAMPLES {
            let t = a + (b - a) * k as f64 / SAMPLES as f64;
            let c = sampled[k];
            let (lo, hi) = (previous_c.min(c), previous_c.max(c));
            // Every level image `l + n·period` inside (lo, hi).
            let first = ((lo - levels[0]) / period).floor() as i64 - 1;
            let last = ((hi - levels[0]) / period).ceil() as i64 + 1;
            for n in first..=last {
                // Only a level whose image lies in [lo, hi] can pass either test
                // below (equal to a sample, or strictly between two). The window
                // walks just those, through the same tests in the same
                // arithmetic; the full walk reads every level of the surface for
                // every one of the 32 sub-spans of every span (most of the
                // closure gate's time on a dense carrier). The margin covers the
                // rounding of `l + n·period` against `l`.
                let candidates: &[f64] = if window {
                    let shift = n as f64 * period;
                    let margin = 1e-9 * (hi - lo) + 16.0 * f64::EPSILON * (lo.abs() + hi.abs() + shift.abs() + period.abs() + 1.0);
                    let (low, high) = (lo - shift - margin, hi - shift + margin);
                    let start = sorted.partition_point(|value| *value < low);
                    let end = sorted.partition_point(|value| *value <= high);
                    &sorted[start..end.max(start)]
                } else {
                    &[]
                };
                // The full walk: every interior level, then the first.
                let (head, tail): (&[f64], Option<&f64>) =
                    if window { (candidates, None) } else { (&interior[..], Some(&levels[0])) };
                for &l in head.iter().chain(tail) {
                    let level = l + n as f64 * period;
                    if c == level {
                        // A sample sitting on the level (a pole line's quarter
                        // points on 32 samples) is the crossing itself; the
                        // span ends are cut already.
                        //
                        // Which of the two readings applies is the caller's
                        // `cut_on_level`. For the antiderivative every such
                        // sample is a piece boundary. For a boundary integral
                        // only a sample where the curve LEAVES the level is —
                        // a neighbour off the level — so a trim lying along an
                        // iso-line takes no cut at all while one that crosses
                        // at a sample still takes its one. Without that second
                        // clause the crossing would be lost entirely: this
                        // sample pushes nothing and the next one sees
                        // `previous_c == level` and skips the bisection.
                        let leaves_the_level = previous_c != level
                            || sampled.get(k + 1).map(|next| *next != level).unwrap_or(true);
                        if k < SAMPLES && (cut_on_level || leaves_the_level) {
                            cuts.push(t);
                        }
                    } else if previous_c != level && (previous_c - level) * (c - level) < 0.0 {
                        let (mut t0, mut t1, mut c0) = (previous_t, t, previous_c);
                        for _ in 0..40 {
                            let tm = 0.5 * (t0 + t1);
                            let cm = coordinate(tm)?;
                            if (c0 - level) * (cm - level) <= 0.0 {
                                t1 = tm;
                            } else {
                                t0 = tm;
                                c0 = cm;
                            }
                        }
                        cuts.push(0.5 * (t0 + t1));
                    }
                }
            }
            previous_t = t;
            previous_c = c;
        }
        cuts.sort_by(|x, y| x.partial_cmp(y).unwrap());
        for cut in cuts {
            if cut - out.last().copied().unwrap_or(a) > 1e-12 * (b - a) && b - cut > 1e-12 * (b - a) {
                out.push(cut);
            }
        }
    }
    if let Some(&last) = spans.last() {
        out.push(last);
    }
    Ok(out)
}

/// `BREP_SURFACE_BREAKS_WINDOW` (default on; `0` walks every level): [`split_at_surface_breaks`]
/// walks, per sub-span, only the knot levels whose image can fall inside it
/// (binary search on the sorted levels) instead of every level of the surface.
/// The tests a level passes, the bisections and the cuts are the full walk's,
/// so the breaks are the same numbers.
fn surface_breaks_window() -> bool {
    crate::switch!("BREP_SURFACE_BREAKS_WINDOW", true)
}

/// `BREP_SURFACE_BREAKS_HULL` (default on; `0` samples every span): [`split_at_surface_breaks`]
/// skips the 32 samples of a span whose control-point hull, in the taken
/// coordinate, holds no level image. Every sample (and every bisection
/// point) of such a span is a convex combination of those control points, so
/// none can equal a level or lie on either side of one; the walk would cut
/// nothing, and the span's breaks are the same numbers unread.
fn surface_breaks_hull() -> bool {
    crate::switch!("BREP_SURFACE_BREAKS_HULL", true)
}

/// Whether no level image `l + n·period` (`l` in `sorted`, computed as the
/// walk computes it) can fall within reach of `pcurve`'s `take_u` coordinate
/// on `[a, b]`.
///
/// Reach is the hull of the control points of every knot span a parameter
/// in `[a, b]` evaluates on, plus the next one (a sample computed as
/// `a + (b − a)·k/32` can round a few ulps past `b`, onto the next span),
/// widened by a margin far above the evaluation's rounding: the basis
/// functions are products of non-negative factors and the weights are within
/// a factor of 1e3 of each other, so a computed sample departs from the exact
/// convex combination by a few ulps of the largest coordinate times that
/// ratio, against a margin of 1e-9 of it. Anything this cannot bound (a knot
/// that steps back, a knot support too wide to subtract, a span narrower than the basis recurrence's own floor, a
/// wide weight ratio, a non-finite value, a hull crossing many periods)
/// answers `false` and the span is sampled as before.
#[doc(hidden)]
pub fn hull_clears_levels(pcurve: &NurbsCurve, a: f64, b: f64, sorted: &[f64], period: f64, take_u: bool) -> bool {
    let (Some(&first_level), Some(&last_level)) = (sorted.first(), sorted.last()) else {
        return false;
    };
    if !(a.is_finite() && b.is_finite()) {
        return false;
    }
    let degree = pcurve.degree;
    let knots = &pcurve.knots;
    let points = &pcurve.control_points;
    let first_span = crate::curve::knot_find_span(knots, degree, a);
    let last_span = crate::curve::knot_find_span(knots, degree, b);
    if last_span < first_span || first_span < degree {
        return false;
    }
    let last_index = (last_span + 1).min(points.len() - 1);
    // The basis on a span `s` reads knots `s + 1 − degree ..= s + degree`.
    // Validation admits a knot vector that steps back by up to its own
    // floor; there a basis function can turn negative and a sample leave
    // the hull, so every knot those spans read must be non-decreasing.
    let support = &knots[first_span + 1 - degree.min(first_span + 1)..=(last_span + 1 + degree).min(knots.len() - 1)];
    if support.windows(2).any(|pair| !(pair[0] <= pair[1])) {
        return false;
    }
    // Every denominator of that recurrence is a difference of two of these
    // knots, at most the support's width: a finite width keeps the basis
    // (and so the evaluation's success) free of overflow.
    if !(support[support.len() - 1] - support[0]).is_finite() {
        return false;
    }
    for span in first_span..=(last_span + 1).min(knots.len() - 2) {
        let width = knots[span + 1] - knots[span];
        if width > 0.0 && width <= 1e-9 {
            return false;
        }
    }
    let (mut low, mut high, mut largest) = (f64::INFINITY, f64::NEG_INFINITY, 0.0f64);
    let (mut lightest, mut heaviest) = (f64::INFINITY, 0.0f64);
    for point in &points[first_span - degree..=last_index] {
        let value = (if take_u { point.x } else { point.y }) / point.w;
        if !value.is_finite() || !(point.w > 0.0) {
            return false;
        }
        low = low.min(value);
        high = high.max(value);
        largest = largest.max(value.abs());
        lightest = lightest.min(point.w);
        heaviest = heaviest.max(point.w);
    }
    if lightest <= 1e-9 || heaviest > 1e3 * lightest {
        return false;
    }
    let margin = 1e-9 * (largest + 1.0);
    let (low, high) = (low - margin, high + margin);
    let first_turn = ((low - last_level) / period).floor() - 1.0;
    let last_turn = ((high - first_level) / period).ceil() + 1.0;
    if !(first_turn.is_finite() && last_turn.is_finite()) || last_turn - first_turn > 64.0 {
        return false;
    }
    let (first_turn, last_turn) = (first_turn as i64, last_turn as i64);
    for n in first_turn..=last_turn {
        let shift = n as f64 * period;
        // Candidates by a widened binary search, each then judged on the
        // walk's own arithmetic `l + n·period`.
        let slack = margin + 64.0 * f64::EPSILON * (low.abs() + high.abs() + shift.abs() + first_level.abs() + last_level.abs() + 1.0);
        let start = sorted.partition_point(|value| *value < low - shift - slack);
        let end = sorted.partition_point(|value| *value <= high - shift + slack);
        for &l in &sorted[start..end.max(start)] {
            let level = l + n as f64 * period;
            if !(level < low || level > high) {
                return false;
            }
        }
    }
    true
}

/// `∫_{from}^{to} g(fixed, s) ds` (or `g(s, fixed)` when `across_v` is false)
/// for every kind, Gauss–Legendre over the surface's knot spans clipped to
/// the range; a station past the domain wraps through the periodic extension.
#[allow(clippy::too_many_arguments)]
pub fn antiderivative(
    face: &FaceRecord,
    kinds: &[Integrand],
    fixed: f64,
    from: f64,
    to: f64,
    breaks: &[f64],
    sign: f64,
    across_v: bool,
    out: &mut [f64],
    rules: &mut rule::SurfaceRules,
) -> Result<(), String> {
    for value in out.iter_mut() {
        *value = 0.0;
    }
    let (lo, hi) = (from.min(to), from.max(to));
    if hi - lo <= 0.0 {
        return Ok(());
    }
    let direction = if to >= from { 1.0 } else { -1.0 };
    let eps = 1e-9 * (hi - lo);
    let mut edges = vec![lo];
    for &b in breaks {
        if b > lo + eps && b < hi - eps {
            edges.push(b);
        }
    }
    edges.push(hi);
    for pair in edges.windows(2) {
        let panels = rules.direction_panels(&face.surface, !across_v, pair[0], pair[1], fixed)?;
        for panel in panels {
            for (s, span_weight) in panel.stations() {
                let (u, v) = if across_v { (fixed, s) } else { (s, fixed) };
                let (point, su, sv) = face.surface.deriv1_extended(u, v)?;
                let weighted_normal = su.cross(sv).scale(sign);
                let weight = span_weight * direction;
                for (slot, kind) in kinds.iter().enumerate() {
                    out[slot] += weight * integrand_value(*kind, point, weighted_normal);
                }
            }
        }
    }
    Ok(())
}

/// Split the primitive at every periodic image of the domain seam, then use
/// the base-domain knot grid and weight rules on each piece. Both parameters
/// wrap: a translated trim must see the same rational quadrature as its image.
#[allow(clippy::too_many_arguments)]
fn periodic_antiderivative(
    face: &FaceRecord, kinds: &[Integrand], fixed: f64, from: f64, to: f64,
    breaks: &[f64], sign: f64, across_v: bool, out: &mut [f64],
    rules: &mut rule::SurfaceRules,
) -> Result<(), String> {
    out.fill(0.0);
    let domain = if across_v { face.surface.domain_u()? } else { face.surface.domain_v()? };
    let fixed = domain[0] + (fixed - domain[0]).rem_euclid(domain[1] - domain[0]);
    let base = breaks[0];
    let period = breaks[breaks.len() - 1] - base;
    let lo = from.min(to);
    let hi = from.max(to);
    let direction = if to >= from { 1.0 } else { -1.0 };
    let mut part = vec![0.0; kinds.len()];
    let first = ((lo - base) / period).floor() as i64;
    let last = ((hi - base) / period).ceil() as i64;
    for turn in first..last {
        let shift = turn as f64 * period;
        let a = lo.max(base + shift) - shift;
        let b = hi.min(base + period + shift) - shift;
        if b <= a { continue; }
        antiderivative(face, kinds, fixed, a, b, breaks, sign, across_v, &mut part, rules)?;
        for (total, value) in out.iter_mut().zip(&part) { *total += direction * value; }
    }
    Ok(())
}

