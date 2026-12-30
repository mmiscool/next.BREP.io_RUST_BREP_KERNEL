use super::*;

// ---------------------------------------------------------------------------
// Geometry helpers
// ---------------------------------------------------------------------------

pub(super) fn distance2(a: (f64, f64), b: (f64, f64)) -> f64 {
    ((a.0 - b.0).powi(2) + (a.1 - b.1).powi(2)).sqrt()
}

/// A STEP POLYLINE (open chain of straight segments) as a kernel curve: a plain
/// line for two points, otherwise a clamped degree-1 NURBS interpolating them.
pub(super) fn polyline_curve(points: &[Vec3]) -> Result<NurbsCurve, String> {
    match points.len() {
        0 | 1 => Err("step_import: POLYLINE needs at least two points".into()),
        2 => make_line(points[0], points[1]),
        n => {
            // Clamped degree-1 knot vector: [0,0,1,2,...,n-1,n-1] (length n+2).
            let mut knots = Vec::with_capacity(n + 2);
            knots.push(0.0);
            for index in 0..n {
                knots.push(index as f64);
            }
            knots.push((n - 1) as f64);
            let control_points = points.iter().map(|p| Vec4::from_point(*p, 1.0)).collect();
            NurbsCurve::new(1, knots, control_points)
        }
    }
}

pub(super) fn surface_scale(surface: &NurbsSurface) -> Result<f64, String> {
    let mut scale = 0.0f64;
    for row in &surface.control_points {
        for control in row {
            scale = scale.max(control.point()?.length());
        }
    }
    Ok(scale.max(1.0))
}

/// The pcurve fit target for every trim on `surface`: the kernel's absolute
/// refinement floor, [`crate::PCURVE_REFINEMENT_TOLERANCE`].
///
/// Until 2026-09-26 this was `min(1e-6·(1 + scale), 0.5·pcurve_consistency)`,
/// a bar relative to the part: 2.0e-3 on a building model, 1.5e-4 on a 172 mm
/// engine block. The 2026-09-18 fidelity census read 5286 imported pcurves as
/// the fitter's own error, 3633 of them UNDER that ask, and showed the ask,
/// not the fitter, was the defect: the same builder asked for 1e-9 improved
/// 312 of the worst 400 by ten times or more. The ask is now the floor every
/// other fitter in the kernel refines to, the builder measures what it
/// reached out of sample and refuses over the ask plus the stations' own
/// standoff (`crate::pcurve::accept_fit`), and a file whose curve is not on
/// its carrier is fitted to its own standoff instead of chased to the sample
/// cap.
///
/// `surface` is taken so a size-dependent floor can be argued from it later;
/// today the floor is absolute, as measured for the kernel's other fitters.
pub(super) fn loop_pcurve_tolerance(surface: &NurbsSurface) -> Result<f64, String> {
    // The REFINEMENT target, restored to the size-derived formula the importer
    // carried until 2026-09-26. For one landing it was the absolute 1e-7
    // floor: a station fitter chasing the feet of a curve that stands 1e-5 to
    // 1e-3 off its carrier down to 1e-7 fits the file's noise — the soundness
    // scan then reads more self-crossing loops on abc_00000011/12/13/23 (4, 4,
    // 4, 7 against 3, 3, 3, 6) and an offset-shell stage indexes past its
    // rail. The 1e-7 floor is the DETECTOR the fit is read against, reported
    // per trim on the import (`builder/loops.rs`), not the target it chases.
    let scale = surface_scale(surface)?;
    Ok((1e-6 * (1.0 + scale))
        .min(0.5 * crate::KernelTolerances::for_scale(scale, 1e-7).pcurve_consistency))
}

/// The bar every derived trim is READ against and reported over: the
/// kernel's absolute refinement floor, plus the stations' own standoff (no
/// pcurve can image a curve closer than it stands off its carrier).
pub(super) fn trim_detector_bar(report: &crate::PcurveFitReport) -> f64 {
    crate::PCURVE_REFINEMENT_TOLERANCE + report.off_surface
}

/// What a derived trim reads BETWEEN the fit's stations (2026-10-03).
///
/// `PcurveFitReport::residual` is the fit's own out-of-sample sweep, the
/// quarter points of every span between its nodes, and `off_surface` the
/// file curve's standoff at the nodes. Both under-read where the file's curve
/// does something narrower than a quarter span: `abc_00000011` edge 237's fit
/// (67 nodes, every quarter point within 6.8e-5) misses the curve by 7.4e-4
/// inside a 6e-5-wide knot span at the trim's end, and the class the
/// 2026-09-27 census called "the fitter's miss" on 84 rows was the bar's
/// standoff term read at the nodes while the curve stands further off between
/// them. This read is the band-free floor `validate()` uses, taken here on
/// both sides of the bar:
///
/// * `residual`: the image-to-edge distance at the quarter points of every
///   knot span of the pcurve AND at the midpoint of every knot span of the
///   edge curve inside the coedge, through `evaluate_extended` — an
///   interpolant is extremal between its own knots, and the file's curve
///   changes polynomial at its own.
/// * `standoff`: at the same stations, the file curve's distance from the
///   carrier as the TIGHTER of the global projection and a Newton foot seeded
///   at the trim's own parameter; both are points on the surface, so the
///   smaller is still an upper bound on the true distance.
///
/// Since 2026-10-05 it also reads the NATIVE probes of the pcurve and of the
/// clipped edge curve (`pcurve::range_use_probes`: endpoints, quarters, 16
/// interior points per knot span, exact knots), and says how many it read.
///
/// Finite stations, so a global maximum is not certified: the read is
/// exact at its stations and a lower bound on the trim's true deviation
/// (and an upper bound on the standoff) elsewhere. The 8193-fraction census
/// (`examples/import_miss_census.rs`) found no corpus row whose uniform read
/// exceeded this one by more than the quarter-point grid's own aliasing.
#[derive(Clone, Copy, Debug)]
pub(super) struct TrimReading {
    pub(super) residual: f64,
    pub(super) standoff: f64,
    /// How many fractions were read: the reading is the maximum at THESE
    /// samples, not a certified maximum.
    pub(super) probes: usize,
}

/// A maximum that keeps an unread (non-finite) value instead of dropping it:
/// `f64::max` returns the finite operand when the other is NaN, so a NaN
/// reading would vanish into a clean-looking maximum.
/// Both operands are tested: an infinite `worst` is as unread as a NaN one.
pub(super) fn fold_reading(worst: f64, value: f64) -> f64 {
    if !worst.is_finite() || !value.is_finite() { f64::NAN } else { worst.max(value) }
}

/// The derived lane's TRACKING keep: the floor fit replaces the ask fit only
/// by `pcurve::floor_admits`, the same admission the range challenger and the
/// inherited stage use, on the same probes against the same shared admitted
/// feet (`pcurve::range_common_read_with_excess`): all six readings
/// (tracking, deviation, pointwise excess over the foot's distance, for both
/// fits) finite, the floor fit's tracking strictly lower, and EITHER its
/// deviation no worse OR the floor fit within the ORIGINAL 1e-7 floor on both
/// tracking and excess. When images follow the shared admitted feet, deviation
/// can be dominated by standoff, and a strict comparison can refuse a
/// floor-meeting fit on rounding (next5 fixture 25: +1.2e-14 .. +6.7e-13).
/// This is a measured shared-foot comparison, not a global nearest-point proof.
/// `None` (unread) keeps the ask fit.
// Unused by the import lane since the tracking trigger and keep were withdrawn
// for this merge; kept, with its controls, for their re-proposal.
#[cfg_attr(not(test), allow(dead_code))]
pub(super) fn derived_tracking_keep(read: Option<([f64; 3], [f64; 3])>) -> bool {
    matches!(read, Some((old, new)) if crate::pcurve::floor_admits(old, new))
}

pub(super) fn trim_floor_reading(
    surface: &NurbsSurface,
    pcurve: &NurbsCurve,
    curve: &NurbsCurve,
    t0: f64,
    t1: f64,
    forward: bool,
    read_standoff: bool,
) -> Result<TrimReading, String> {
    let [q0, q1] = pcurve.domain()?;
    let station = |fraction: f64| -> Result<Vec3, String> {
        let along = if forward { fraction } else { 1.0 - fraction };
        curve.evaluate(t0 + (t1 - t0) * along)
    };
    let mut fractions: Vec<f64> = Vec::new();
    if q1 > q0 {
        let mut previous = q0;
        for &knot in pcurve.knots.iter().chain(std::iter::once(&q1)) {
            if knot > previous && knot <= q1 {
                for local in [0.25, 0.5, 0.75] {
                    fractions.push((previous + (knot - previous) * local - q0) / (q1 - q0));
                }
                previous = knot;
            }
        }
    }
    let span = t1 - t0;
    if span.is_finite() && span != 0.0 {
        let (low, high) = (t0.min(t1), t0.max(t1));
        let mut previous = low;
        for &knot in curve.knots.iter().chain(std::iter::once(&high)) {
            if knot > previous && knot <= high {
                let along = (0.5 * (previous + knot) - t0) / span;
                fractions.push(if forward { along } else { 1.0 - along });
                previous = knot;
            }
        }
    }
    // The NATIVE probes as well (2026-10-05): every knot span of the pcurve
    // and of the edge curve clipped to the coedge, at its endpoints, quarters
    // and 16 interior points, and the exact knots. The quarter/midpoint grid
    // above alone left an on-carrier miss unreported: abc_00001167 face #140
    // edge 67 read 1.943e-5 at an independent native witness (next3, full-408
    // census) with the trim reported on its bar.
    let unit = |c: &NurbsCurve| -> Option<NurbsCurve> {
        if q0 == 0.0 && q1 == 1.0 {
            return Some(c.clone());
        }
        let knots = c.knots.iter().map(|k| (k - q0) / (q1 - q0)).collect();
        NurbsCurve::new(c.degree, knots, c.control_points.clone()).ok()
    };
    // The native probes are REQUIRED: a pcurve domain that is not a proper
    // interval, a normalization that cannot be built, or probes that cannot
    // be formed make the whole reading UNREAD (NaN, never a clean maximum or
    // a proof of the floor), not a reading of whatever samples remain.
    let mut native_unread = !(q1 > q0);
    if !native_unread {
        match unit(pcurve).map(|on_unit| crate::pcurve::range_use_probes(&[&on_unit], curve, t0, t1, forward)) {
            Some(Ok(probes)) if !probes.is_empty() => fractions.extend(probes),
            _ => native_unread = true,
        }
    }
    fractions.sort_by(f64::total_cmp);
    fractions.dedup();
    let mut reading = TrimReading { residual: 0.0, standoff: 0.0, probes: 0 };
    for fraction in fractions {
        if !(0.0..=1.0).contains(&fraction) {
            continue;
        }
        let uv = pcurve.evaluate(q0 + (q1 - q0) * fraction)?;
        let image = surface.evaluate_extended(uv.x, uv.y)?;
        let point = station(fraction)?;
        reading.probes += 1;
        reading.residual = fold_reading(reading.residual, image.sub(point).length());
        if read_standoff {
            let global = crate::project_point_to_surface(surface, point)?.distance;
            let seeded = crate::project_point_to_surface_seeded(surface, point, uv.x, uv.y)
                .map(|projection| projection.distance)
                .unwrap_or(f64::INFINITY);
            reading.standoff = fold_reading(reading.standoff, global.min(seeded));
        }
    }
    if native_unread || reading.probes == 0 {
        reading.residual = f64::NAN;
        if read_standoff {
            reading.standoff = f64::NAN;
        }
    }
    Ok(reading)
}

/// The on-surface seam ruling between two rim seam-vertices of a periodic
/// BAND face (see `stitch_seam_circle_loops`). When the two rim circles ride
/// the SAME seam meridian (constant u) at different v — a toroidal/spherical
/// band — the ruling is the surface's u-iso meridian arc between them; the
/// symmetric case (same v, different u) yields the v-iso arc. Returns `None`
/// when the two vertices do not share an iso line (a genuinely diagonal
/// pairing the caller must reject rather than forge a chord across the face).
pub(super) fn curved_seam_ruling(
    surface: &NurbsSurface,
    p1: Vec3,
    p2: Vec3,
) -> Result<Option<NurbsCurve>, String> {
    let (closed_u, closed_v) = surface.closed_directions()?;
    let proj1 = crate::project_point_to_surface(surface, p1)?;
    let proj2 = crate::project_point_to_surface(surface, p2)?;
    let [u0, u1] = surface.domain_u()?;
    let [v0, v1] = surface.domain_v()?;
    let u_span = u1 - u0;
    let v_span = v1 - v0;
    // Wrapped signed difference on a period (so a 0 vs 2π seam reads as ~0).
    let period_diff = |a: f64, span: f64| -> f64 {
        if span <= 0.0 {
            return a;
        }
        a - (a / span).round() * span
    };
    let scale = surface_scale(surface)?;
    let endpoint_tol = 1e-6 * (1.0 + scale);

    let try_arc = |iso: NurbsCurve, from: f64, to: f64| -> Result<Option<NurbsCurve>, String> {
        let Some(arc) = subarc_between(&iso, from, to)? else {
            return Ok(None);
        };
        let dom = arc.domain()?;
        let start = arc.evaluate(dom[0])?;
        let end = arc.evaluate(dom[1])?;
        if start.sub(p1).length() <= endpoint_tol && end.sub(p2).length() <= endpoint_tol {
            Ok(Some(arc))
        } else {
            Ok(None)
        }
    };

    // Same seam meridian (constant u), ruling varies in v: toroidal band.
    if closed_u && u_span > 0.0 {
        let same_u = period_diff(proj1.u - proj2.u, u_span).abs() <= 1e-3 * u_span;
        let distinct_v = (proj1.v - proj2.v).abs() > 1e-6 * v_span.abs().max(1.0);
        if same_u && distinct_v {
            let iso = surface.iso_curve_u(proj1.u)?;
            if let Some(arc) = try_arc(iso, proj1.v, proj2.v)? {
                return Ok(Some(arc));
            }
        }
    }

    // Same parallel (constant v), ruling varies in u.
    if closed_v && v_span > 0.0 {
        let same_v = period_diff(proj1.v - proj2.v, v_span).abs() <= 1e-3 * v_span;
        let distinct_u = (proj1.u - proj2.u).abs() > 1e-6 * u_span.abs().max(1.0);
        if same_v && distinct_u {
            let iso = surface.iso_curve_v(proj1.v)?;
            if let Some(arc) = try_arc(iso, proj1.u, proj2.u)? {
                return Ok(Some(arc));
            }
        }
    }

    Ok(None)
}

/// Extract the sub-arc of `curve` whose FORWARD domain runs from parameter
/// `from` to `to` (reversing when `from > to`), used to cut a seam meridian
/// down to the band it rules. Returns `None` for a degenerate span.
fn subarc_between(curve: &NurbsCurve, from: f64, to: f64) -> Result<Option<NurbsCurve>, String> {
    let [d0, d1] = curve.domain()?;
    let full = (d1 - d0).abs().max(1.0);
    let lo = from.min(to).clamp(d0, d1);
    let hi = from.max(to).clamp(d0, d1);
    if hi - lo <= 1e-9 * full {
        return Ok(None);
    }
    let mut arc = curve.clone();
    if lo > d0 + 1e-9 * full {
        arc = arc.split(lo)?.1;
    }
    let mid = arc.domain()?;
    if hi < mid[1] - 1e-9 * full {
        arc = arc.split(hi)?.0;
    }
    if from > to {
        arc = arc.reversed()?;
    }
    Ok(Some(arc))
}

/// Build a bounded kernel plane covering the projected span of `samples`, with
/// the placement's normal so the STEP face `same_sense` maps through directly.
pub(super) fn build_plane_over(frame: &Frame, samples: &[Vec3]) -> Result<NurbsSurface, String> {
    let (mut u_lo, mut u_hi) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut v_lo, mut v_hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for point in samples {
        let delta = point.sub(frame.origin);
        let u = delta.dot(frame.x);
        let v = delta.dot(frame.y);
        u_lo = u_lo.min(u);
        u_hi = u_hi.max(u);
        v_lo = v_lo.min(v);
        v_hi = v_hi.max(v);
    }
    if !u_lo.is_finite() {
        (u_lo, u_hi, v_lo, v_hi) = (0.0, 1.0, 0.0, 1.0);
    }
    // A plane is affine, so its trimmed mass integration is exact regardless of
    // patch size — an over-generous margin (covering any conic-sample undersizing)
    // costs nothing and guarantees the face's edges project inside the domain.
    let margin = 0.05 * (u_hi - u_lo).max(v_hi - v_lo).max(1.0) + 1e-9;
    let origin = frame
        .origin
        .add(frame.x.scale(u_lo - margin))
        .add(frame.y.scale(v_lo - margin));
    make_plane(
        origin,
        frame.x,
        frame.y,
        (u_hi - u_lo) + 2.0 * margin,
        (v_hi - v_lo) + 2.0 * margin,
    )
}

/// The base point, height, and the base's axial coordinate (relative to the
/// frame origin) needed to cover `samples` along the frame axis, with a small
/// margin so face edges land inside the domain rather than exactly on it.
pub(super) fn axial_extent(frame: &Frame, samples: &[Vec3]) -> (Vec3, f64, f64) {
    let (mut c_min, mut c_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for point in samples {
        let c = point.sub(frame.origin).dot(frame.z);
        c_min = c_min.min(c);
        c_max = c_max.max(c);
    }
    if !c_min.is_finite() {
        (c_min, c_max) = (0.0, 1.0);
    }
    let margin = 1e-4 * (c_max - c_min).max(1.0) + 1e-9;
    let c_start = c_min - margin;
    let height = (c_max - c_min) + 2.0 * margin;
    (frame.origin.add(frame.z.scale(c_start)), height, c_start)
}

/// Model scale from the vertex cloud (bounding-box half-diagonal), used to
/// scale reconciliation bands the way `surface_scale` scales surface bands.
pub(super) fn solid_like_scale(vertices: &[VertexRecord]) -> f64 {
    let mut low = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut high = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for vertex in vertices {
        low.x = low.x.min(vertex.point.x);
        low.y = low.y.min(vertex.point.y);
        low.z = low.z.min(vertex.point.z);
        high.x = high.x.max(vertex.point.x);
        high.y = high.y.max(vertex.point.y);
        high.z = high.z.max(vertex.point.z);
    }
    if !low.x.is_finite() {
        return 0.0;
    }
    0.5 * high.sub(low).length()
}

/// Parameter where an open `edge` crosses the seam of a periodic `surface`
/// direction (u when `along_u`, else v), or None. The projected
/// principal-domain coordinate jumps by ~a whole period at a crossing;
/// bisection pins the crossing parameter. An edge whose ENDPOINT sits on the
/// seam merely touches it — not a crossing.
pub(super) fn seam_crossing_parameter(
    surface: &NurbsSurface,
    edge: &EdgeRecord,
    along_u: bool,
) -> Result<Option<f64>, String> {
    let [d0, d1] = if along_u {
        surface.domain_u()?
    } else {
        surface.domain_v()?
    };
    let span = d1 - d0;
    if span.abs() <= 1e-12 {
        return Ok(None);
    }
    let coordinate = |t: f64| -> Result<f64, String> {
        let point = edge.curve.evaluate(t)?;
        let projection = crate::project_point_to_surface(surface, point)?;
        Ok(if along_u { projection.u } else { projection.v })
    };
    // Distance of a coordinate from the seam locus (the shared d0 == d1
    // boundary of the periodic direction).
    let seam_distance = |c: f64| (c - d0).abs().min((d1 - c).abs());
    // 32 stations, or 8 per knot span of the edge's curve within its range
    // when 32 skip whole windings. A helix
    // winding many turns round a cylinder, at 32 stations, moves about a whole
    // period between stations and reads as never crossing the seam (ABC
    // 00000778 6-32x1: a thread root of 32 turns advanced one turn a station,
    // was never split, and its single trim met its neighbours 16 periods
    // away; the loop was refused as open). The 3D polyline through the
    // stations tells: 8 a span (a curve needs a few spans a turn) runs far
    // longer than 32 stations when those skip turns, and as long when they do
    // not, so only an edge whose 32 stations miss its windings is sampled
    // densely and every other edge's split stays as it was.
    let samples = dense_seam_samples(edge)?.unwrap_or(32);
    let mut ts = Vec::with_capacity(samples + 1);
    let mut cs = Vec::with_capacity(samples + 1);
    for index in 0..=samples {
        let t = edge.t0 + (edge.t1 - edge.t0) * index as f64 / samples as f64;
        ts.push(t);
        cs.push(coordinate(t)?);
    }
    // Only split an edge that genuinely cannot be carried by a SINGLE continuous
    // pcurve — one whose projected parameter, unwrapped, spans MORE than a full
    // period (it wraps the seam repeatedly). An edge that kisses the seam, or
    // even straddles it once, unwraps into a run narrower than one period; on a
    // GENERAL (B-spline) carrier the pcurve fitter keeps that run continuous
    // (slightly out of domain) and the periodic evaluator/integrator wrap it, so
    // splitting would only graft a spurious seam edge that mis-trims the face
    // (ABC helmet 00000011/12 side channels wrap their side seam via such
    // straddling edges). Analytic carriers keep the exact split behaviour.
    if surface.analytic().is_none() {
        let mut unwrapped = cs.clone();
        for index in 1..unwrapped.len() {
            let mut delta = unwrapped[index] - unwrapped[index - 1];
            while delta > 0.5 * span.abs() {
                unwrapped[index] -= span.abs();
                delta = unwrapped[index] - unwrapped[index - 1];
            }
            while delta < -0.5 * span.abs() {
                unwrapped[index] += span.abs();
                delta = unwrapped[index] - unwrapped[index - 1];
            }
        }
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for &value in &unwrapped {
            lo = lo.min(value);
            hi = hi.max(value);
        }
        if hi - lo < 0.9 * span.abs() {
            return Ok(None);
        }
    }
    for index in 1..=samples {
        if (cs[index] - cs[index - 1]).abs() <= 0.5 * span.abs() {
            continue;
        }
        // Both sides of the candidate crossing must REACH away from the
        // seam: an edge that merely overshoots the seam by projection noise
        // (or a micro piece produced by a previous split, whose samples all
        // hug the seam) is a touch, not a crossing — splitting it would
        // recurse on ever-smaller slivers.
        let reach_floor = 1e-4 * span.abs();
        let before_reach = cs[..index]
            .iter()
            .fold(0.0f64, |best, c| best.max(seam_distance(*c)));
        let after_reach = cs[index..]
            .iter()
            .fold(0.0f64, |best, c| best.max(seam_distance(*c)));
        if before_reach < reach_floor || after_reach < reach_floor {
            continue;
        }
        // An angle is no distance: near a pole an edge that runs along the seam
        // itself reads any angle at all, and is cut a hair from the pole.
        if super::builder::equator_tori::enabled() {
            let clear = |range: std::ops::Range<usize>| -> Result<bool, String> {
                for &t in &ts[range] {
                    let point = edge.curve.evaluate(t)?;
                    let at = crate::project_point_to_surface(surface, point)?;
                    let seam = if along_u { surface.evaluate(d0, at.v)? } else { surface.evaluate(at.u, d0)? };
                    if seam.sub(surface.evaluate(at.u, at.v)?).length() > IMPORT_IDENTITY_TOLERANCE {
                        return Ok(true);
                    }
                }
                Ok(false)
            };
            if !clear(0..index)? || !clear(index..ts.len())? {
                continue;
            }
        }
        // Bisect the jump interval down to the crossing parameter,
        // re-anchoring the reference coordinate on the no-jump side.
        let (mut lo, mut hi) = (ts[index - 1], ts[index]);
        let mut lo_c = cs[index - 1];
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            let mid_c = coordinate(mid)?;
            if (mid_c - lo_c).abs() > 0.5 * span.abs() {
                hi = mid;
            } else {
                lo = mid;
                lo_c = mid_c;
            }
        }
        let t_split = 0.5 * (lo + hi);
        // NurbsCurve::split needs a strictly interior parameter; a crossing
        // pinned numerically onto an endpoint is a touch.
        if split_parameter_is_strictly_interior(t_split, edge.t0, edge.t1) {
            if super::builder::equator_tori::enabled() && !crosses_seam_at(surface, edge.curve.evaluate(t_split)?, along_u)? {
                continue;
            }
            return Ok(Some(t_split));
        }
    }
    Ok(None)
}

/// Whether `point`, where an edge's angle was found to jump, is a crossing: it
/// lies on the seam, and the seam is not a pole there. An edge through a pole
/// jumps by half a period, which rounding reads as more than half, and the
/// search for the crossing then ends somewhere beyond the pole. The point's
/// foot is what is asked about: a file's edge may stand off its surface. The
/// seam has two sides, which a free surface may leave a gap between. And the
/// jump is found up to the tolerance short of the seam, since a point that near
/// it is projected onto it.
fn crosses_seam_at(surface: &NurbsSurface, point: Vec3, along_u: bool) -> Result<bool, String> {
    let at = crate::project_point_to_surface(surface, point)?;
    let [d0, d1] = if along_u { surface.domain_u()? } else { surface.domain_v()? };
    let half = 0.5 * (d0 + d1);
    let on = |period: f64| if along_u { surface.evaluate(period, at.v) } else { surface.evaluate(at.u, period) };
    let (seam, far_side, across) = (on(d0)?, on(d1)?, on(half)?);
    let foot = surface.evaluate(at.u, at.v)?;
    let off = seam.sub(foot).length().min(far_side.sub(foot).length());
    Ok(off <= 2.0 * IMPORT_IDENTITY_TOLERANCE + seam.sub(far_side).length() && seam.sub(across).length() > IMPORT_IDENTITY_TOLERANCE)
}

/// Parameter where an open `edge` passes through a pole of `surface`, a domain
/// end whose iso row is one point, within `band` of it, and goes on: or None.
/// One coedge's trim cannot run through a pole, where the trim's angle
/// changes by half a turn at a point, so an edge kept whole through one (a
/// half ball's rim through both of its poles) bounds the other half of the
/// face. An edge that only reaches a pole at an end is not cut.
pub(super) fn pole_passage_parameter(surface: &NurbsSurface, edge: &EdgeRecord, band: f64) -> Result<Option<f64>, String> {
    let ([u0, u1], [v0, v1]) = (surface.domain_u()?, surface.domain_v()?);
    let mut poles: Vec<Vec3> = Vec::new();
    for row in [surface.iso_curve_v(v0)?, surface.iso_curve_v(v1)?, surface.iso_curve_u(u0)?, surface.iso_curve_u(u1)?] {
        let first = row.control_points[0].point()?;
        let mut size = 0.0_f64;
        for control in &row.control_points {
            size = size.max(control.point()?.sub(first).length());
        }
        if size <= band {
            poles.push(first);
        }
    }
    if poles.is_empty() {
        return Ok(None);
    }
    // As many stations as the search for a seam crossing takes on an edge of
    // many windings.
    let count = dense_seam_samples(edge)?.unwrap_or(0).max(64);
    let station = |index: usize| edge.t0 + (edge.t1 - edge.t0) * index as f64 / count as f64;
    let points = (0..=count).map(|index| edge.curve.evaluate(station(index))).collect::<Result<Vec<_>, String>>()?;
    let step = points.windows(2).fold(0.0_f64, |most, pair| most.max(pair[1].sub(pair[0]).length()));
    for pole in poles {
        let distances: Vec<f64> = points.iter().map(|point| point.sub(pole).length()).collect();
        if distances[0] <= band || distances[count] <= band {
            continue;
        }
        let at = |t: f64| -> Result<f64, String> { Ok(edge.curve.evaluate(t)?.sub(pole).length()) };
        // Every station no farther from the pole than its neighbours, the ends
        // among them, has a nearest point beside it: on a closed edge whose
        // vertex lies near the pole both ends are such, and only one of them
        // has the pole on its side. A station many steps off has no passage
        // beside it (a circle about the pole is as near at all of them).
        for index in 0..=count {
            let (before, after) = (index.saturating_sub(1), (index + 1).min(count));
            let here = distances[index];
            if here > distances[before] || here > distances[after] || here > 4.0 * step + band {
                continue;
            }
            let (mut lo, mut hi) = (station(before), station(after));
            let ratio = 0.5 * (5.0_f64.sqrt() - 1.0);
            for _ in 0..100 {
                let (a, b) = (hi - ratio * (hi - lo), lo + ratio * (hi - lo));
                if at(a)? <= at(b)? {
                    hi = b;
                } else {
                    lo = a;
                }
            }
            let t = 0.5 * (lo + hi);
            if at(t)? <= band && split_parameter_is_strictly_interior(t, edge.t0, edge.t1) {
                return Ok(Some(t));
            }
        }
    }
    Ok(None)
}

/// Stations for a search along an edge when 32 skip the windings of
/// `edge`: 8 per knot span within its range (32..=4096), when the 3D polyline
/// through that many points is more than half as long again as the one
/// through 32; else None.
fn dense_seam_samples(edge: &EdgeRecord) -> Result<Option<usize>, String> {
    let [lo_t, hi_t] = [edge.t0.min(edge.t1), edge.t0.max(edge.t1)];
    let spans = edge.curve.knots.windows(2).filter(|pair| pair[1] > pair[0] && pair[1] > lo_t && pair[0] < hi_t).count();
    let dense = (8 * spans).clamp(32, 4096);
    if dense <= 32 {
        return Ok(None);
    }
    let polyline = |count: usize| -> Result<f64, String> {
        let mut previous = edge.curve.evaluate(edge.t0)?;
        let mut length = 0.0;
        for index in 1..=count {
            let point = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * index as f64 / count as f64)?;
            length += point.sub(previous).length();
            previous = point;
        }
        Ok(length)
    };
    Ok((polyline(dense)? > 1.5 * polyline(32)?).then_some(dense))
}

/// Match `NurbsCurve::split`'s absolute knot-identity exclusion at the ends of
/// the parameter domain. Scaling that exclusion only by the domain span makes
/// it vanishingly small on vendor micro-domains and admits a seam crossing that
/// the curve primitive must then reject.
pub(super) fn split_parameter_is_strictly_interior(parameter: f64, start: f64, end: f64) -> bool {
    let margin =
        crate::curve::KNOT_IDENTITY_TOL.max(crate::curve::KNOT_IDENTITY_TOL * (end - start).abs());
    parameter > start + margin && parameter < end - margin
}

/// Size a SURFACE_OF_LINEAR_EXTRUSION carrier to cover the face. The STEP
/// extrusion VECTOR is typically UNIT length with the surface unbounded along
/// it, so — exactly like the cylinder/cone axial sizing — the covered band
/// must come from the face's sampled boundary. Each sample's sweep coordinate
/// is measured against its closest profile point in the direction-orthogonal
/// metric (a curved profile makes a single global projection wrong), then the
/// profile is shifted to the padded minimum and extruded across the padded
/// range so every trim lands inside the surface domain.
pub(super) fn build_linear_extrusion(
    profile: &NurbsCurve,
    direction: Vec3,
    samples: &[Vec3],
) -> Result<NurbsSurface, String> {
    let sweep = direction.normalized()?;
    let [u0, u1] = profile.domain()?;
    let profile_points = (0..=64)
        .map(|index| profile.evaluate(u0 + (u1 - u0) * index as f64 / 64.0))
        .collect::<Result<Vec<_>, String>>()?;
    let (mut c_min, mut c_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for point in samples {
        let mut best_residual = f64::INFINITY;
        let mut coordinate = 0.0;
        for anchor in &profile_points {
            let delta = point.sub(*anchor);
            let along = delta.dot(sweep);
            let residual = delta.sub(sweep.scale(along)).length();
            if residual < best_residual {
                best_residual = residual;
                coordinate = along;
            }
        }
        c_min = c_min.min(coordinate);
        c_max = c_max.max(coordinate);
    }
    if !c_min.is_finite() {
        (c_min, c_max) = (0.0, 1.0);
    }
    // A PERCENT-level pad, not the analytic surfaces' 1e-4: the sweep
    // coordinate of each boundary sample is measured against a SAMPLED
    // closest profile point, and a curved boundary edge can dip below the
    // sampled extent between samples (a pocket-bottom arc's lowest point).
    // The carrier is conceptually unbounded along the sweep, so padding is
    // free; a short carrier CLAMPS projections at the domain edge and every
    // downstream pcurve inherits the error.
    let margin = 0.05 * (c_max - c_min).max(1.0) + 1e-6;
    let start = c_min - margin;
    let height = (c_max - c_min) + 2.0 * margin;
    let shift = sweep.scale(start);
    // Translate the profile homogeneously (weighted control points move by
    // w·shift) so the extrusion's v = 0 row sits at the padded minimum.
    let shifted_controls = profile
        .control_points
        .iter()
        .map(|control| Vec4 {
            x: control.x + control.w * shift.x,
            y: control.y + control.w * shift.y,
            z: control.z + control.w * shift.z,
            w: control.w,
        })
        .collect::<Vec<_>>();
    let shifted = NurbsCurve::new(profile.degree, profile.knots.clone(), shifted_controls)?;
    make_extrusion(&shifted, sweep.scale(height))
}

/// Normalize an imported B-spline surface whose PERIODIC direction is v
/// (v = revolution angle, u = open generatrix/meridian) into the kernel's
/// universal convention where the periodic direction is u.
///
/// Every import-time rim-stitch / seam-ruling path
/// (`relocate_face_rim_seams`, `revolution_seam_ruling`,
/// `stitch_seam_circle_loops`) assumes u = angle and v = generatrix — the
/// layout the kernel's own `make_revolution`/cylinder/cone/sphere builders
/// all emit. A vendor RATIONAL_B_SPLINE_SURFACE for a surface of revolution
/// can instead put the closed angle on v and the open meridian on u (ABC
/// case 00000021's dome caps). Left as-is, its pole-cap loops (a rim wrapping
/// the full angle plus a degenerate VERTEX_LOOP apex) never merge, so the face
/// integrates the wrong side of the trim (the base-side strip, not the polar
/// cap) — collapsing area/volume ~3.5x and self-intersecting the tessellation.
///
/// The remap is a pure re-parameterization: TRANSPOSE (swap u/v) then REVERSE
/// the new v direction. Transpose alone negates the surface normal du×dv; the
/// reversal negates it back, so geometry AND orientation are preserved
/// bit-for-bit. Only which direction is called "u" changes — `same_sense`,
/// the 3D edges, and every downstream projection are untouched (pcurves are
/// derived AFTER, from this surface). Skips carriers already u-periodic,
/// non-periodic, bi-periodic (tori: closed_u true), or recognized analytic.
pub(super) fn u_periodic_normalized(surface: NurbsSurface) -> Result<NurbsSurface, String> {
    let (closed_u, closed_v) = surface.closed_directions()?;
    if closed_u || !closed_v || surface.analytic().is_some() {
        return Ok(surface);
    }
    let pu = surface.degree_u;
    let pv = surface.degree_v;
    let nu = surface.control_points.len();
    let nv = surface.control_points[0].len();
    // New v knots = old u knots reflected end-for-end (a direction reversal):
    // reverse the order and mirror each value through the domain so the
    // sequence stays increasing, clamped, and spans the same interval.
    let (u_lo, u_hi) = (
        surface.knots_u[0],
        surface.knots_u[surface.knots_u.len() - 1],
    );
    let knots_v_new: Vec<f64> = surface
        .knots_u
        .iter()
        .rev()
        .map(|k| u_lo + u_hi - k)
        .collect();
    let knots_u_new = surface.knots_v.clone();
    // new_cp[a][b] = old_cp[nu-1-b][a]: a indexes new u (= old v), b indexes
    // new v (= old u, reversed).
    let control_points: Vec<Vec<Vec4>> = (0..nv)
        .map(|a| {
            (0..nu)
                .map(|b| surface.control_points[nu - 1 - b][a])
                .collect()
        })
        .collect();
    NurbsSurface::new(pv, pu, knots_u_new, knots_v_new, control_points)
}

/// Revolve a profile (generatrix) curve a full 360° about an axis into a
/// periodic NURBS wall — the general form the cylinder/cone/sphere/torus
/// builders above are all special cases of. Like those, a partial face must
/// keep its u = 0 seam OUT of the covered angular range: rotate the whole
/// generatrix about the axis so the seam falls in the gap the face's sampled
/// boundary leaves open. A full-wrap face keeps the profile where the file put
/// it, so its meridian aligns with the file's doubled seam edge (`seam_meridian`
/// returns the frame's x direction, which the rotation then leaves untouched).
pub(super) fn build_revolution(
    profile: &NurbsCurve,
    axis_point: Vec3,
    axis_dir: Vec3,
    samples: &[Vec3],
) -> Result<NurbsSurface, String> {
    let axis = axis_dir.normalized()?;
    let x = axis.perpendicular()?;
    let y = axis.cross(x).normalized()?;
    let frame = Frame {
        origin: axis_point,
        x,
        y,
        z: axis,
    };
    let seam = seam_meridian(&frame, samples);
    let profile = if seam.sub(frame.x).length() > 1e-12 {
        // A genuine gap: put u = 0 at its middle. `seam_meridian` returned a
        // direction in the axis-perpendicular plane; its azimuth is the target,
        // and the profile's own representative azimuth is where u = 0 sits now.
        let target = seam.dot(frame.y).atan2(seam.dot(frame.x));
        let current = revolution_profile_azimuth(profile, &frame);
        rotate_curve_about_axis(profile, axis_point, axis, target - current)?
    } else {
        profile.clone()
    };
    make_revolution(axis_point, axis, &profile, TAU)
}

/// Representative azimuth of a revolution profile about the frame axis: the
/// angular position of its control point farthest from the axis (the most
/// numerically reliable — near-axis points have an ill-defined azimuth). This
/// is where `make_revolution` puts the u = 0 seam.
fn revolution_profile_azimuth(profile: &NurbsCurve, frame: &Frame) -> f64 {
    let mut best_radius = 0.0;
    let mut best_azimuth = 0.0;
    for control in &profile.control_points {
        let Ok(point) = control.point() else { continue };
        let delta = point.sub(frame.origin);
        let radial = delta.sub(frame.z.scale(delta.dot(frame.z))).length();
        if radial > best_radius {
            if let Some(a) = azimuth(frame, point) {
                best_radius = radial;
                best_azimuth = a;
            }
        }
    }
    best_azimuth
}

/// Rotate a point `angle` radians about the line (`axis_point`, unit `axis`),
/// right-hand rule (Rodrigues' rotation).
fn rotate_point_about_axis(point: Vec3, axis_point: Vec3, axis: Vec3, angle: f64) -> Vec3 {
    axis_point.add(point.sub(axis_point).rotate_about(axis, angle))
}

/// Rotate every control point of a curve about the axis line, preserving
/// weights (rotation is homogeneous). Used to re-place a revolution seam.
fn rotate_curve_about_axis(
    curve: &NurbsCurve,
    axis_point: Vec3,
    axis: Vec3,
    angle: f64,
) -> Result<NurbsCurve, String> {
    let controls = curve
        .control_points
        .iter()
        .map(|control| {
            let point = control.point()?;
            Ok(Vec4::from_point(
                rotate_point_about_axis(point, axis_point, axis, angle),
                control.w,
            ))
        })
        .collect::<Result<Vec<_>, String>>()?;
    NurbsCurve::new(curve.degree, curve.knots.clone(), controls)
}

/// Re-place a revolution frame's u = 0 seam so it falls in the angular GAP the
/// face's edges leave uncovered. A partial cylindrical/conical/spherical/toroidal
/// face (e.g. a 262° patch) then keeps all its pcurves inside [0,1]
/// and never crosses the seam; a full-wrap face (dense coverage, or a seam-only
/// meridian sample) keeps the placement's ref_direction, where its doubled seam
/// edge lives, for the existing seam-pair handling.
pub(super) fn reseam(frame: &Frame, samples: &[Vec3]) -> Frame {
    let seam = seam_meridian(frame, samples);
    let y = frame.z.cross(seam).normalized().unwrap_or(frame.y);
    Frame {
        origin: frame.origin,
        x: seam,
        y,
        z: frame.z,
    }
}

/// Pointed cones carry an explicit VERTEX_LOOP at the axis and one circular
/// rim. Put the periodic seam through that rim edge's STEP vertex. This avoids
/// forcing a shared rim circle to satisfy two different carrier-surface seams
/// (for example where the cone meets a cylindrical counterbore).
pub(super) fn reseam_cone(frame: &Frame, samples: &[Vec3]) -> Frame {
    let has_axis_sample = samples.iter().any(|point| {
        let delta = point.sub(frame.origin);
        delta.sub(frame.z.scale(delta.dot(frame.z))).length() <= 1e-7
    });
    if has_axis_sample {
        if let Some(x) = samples.iter().find_map(|point| {
            let delta = point.sub(frame.origin);
            let radial = delta.sub(frame.z.scale(delta.dot(frame.z)));
            (radial.length() > 1e-7)
                .then(|| radial.normalized().ok())
                .flatten()
        }) {
            let y = frame.z.cross(x).normalized().unwrap_or(frame.y);
            return Frame {
                origin: frame.origin,
                x,
                y,
                z: frame.z,
            };
        }
    }
    reseam(frame, samples)
}

/// Azimuthal angle of a point about the frame axis, or None if it is on the
/// axis (radius ~ 0).
fn azimuth(frame: &Frame, point: Vec3) -> Option<f64> {
    let delta = point.sub(frame.origin);
    let radial = delta.sub(frame.z.scale(delta.dot(frame.z)));
    if radial.length() < 1e-9 {
        return None;
    }
    let mut angle = radial.dot(frame.y).atan2(radial.dot(frame.x));
    if angle < 0.0 {
        angle += TAU;
    }
    Some(angle)
}

/// For a closed great-circle edge through both poles of a sphere, return the
/// center meridian of the hemisphere on the RIGHT of the authored boundary.
/// The face material is on the left, so this is the unique safe place to cut
/// the periodic carrier when the two geometric angular gaps are exactly tied.
pub(super) fn equal_gap_great_circle_seam(
    frame: &Frame,
    radius: f64,
    edge: &EdgeRecord,
    forward: bool,
    face_same_sense: bool,
) -> Result<Option<Vec3>, String> {
    let [t0, t1] = edge.curve.domain()?;
    let tolerance = 1e-5 * radius.max(1e-12);

    // Pick a reliable non-pole station. At a pole the azimuth and hence the
    // hemisphere side are undefined, while any interior great-circle station
    // away from the axis gives a stable tangent/radial frame.
    let mut station = None;
    for index in 1..16 {
        let fraction = index as f64 / 16.0;
        let t = t0 + (t1 - t0) * fraction;
        let (point, derivative) = edge.curve.deriv1(t)?;
        let radial = point.sub(frame.origin);
        let off_axis = radial.sub(frame.z.scale(radial.dot(frame.z))).length();
        if off_axis > 0.25 * radius && derivative.length() > 1e-12 * radius {
            station = Some((radial, derivative));
            break;
        }
    }
    let Some((radial, derivative)) = station else {
        return Ok(None);
    };
    if (radial.length() - radius).abs() > tolerance {
        return Ok(None);
    }
    let tangent = derivative
        .scale(if forward { 1.0 } else { -1.0 })
        .normalized()?;
    let face_normal = radial
        .normalized()?
        .scale(if face_same_sense { 1.0 } else { -1.0 });
    if tangent.dot(face_normal).abs() > 1e-4 {
        return Ok(None);
    }
    let excluded = tangent.cross(face_normal).normalized()?;

    // Prove the exact signature rather than inferring it from a closed edge:
    // every station lies on the sphere and in one center-crossing plane, that
    // plane contains the sphere axis (so the edge visits both poles), and the
    // curve makes one ordinary circumference rather than a partial/multi-cover
    // traversal. `excluded` is the oriented plane normal.
    if excluded.dot(frame.z).abs() > 1e-4 {
        return Ok(None);
    }
    let mut axial_lo = f64::INFINITY;
    let mut axial_hi = f64::NEG_INFINITY;
    let mut length = 0.0;
    let mut previous = edge.curve.evaluate(t0)?;
    const SAMPLES: usize = 128;
    for index in 0..=SAMPLES {
        let t = t0 + (t1 - t0) * index as f64 / SAMPLES as f64;
        let point = edge.curve.evaluate(t)?;
        let r = point.sub(frame.origin);
        if (r.length() - radius).abs() > tolerance || r.dot(excluded).abs() > tolerance {
            return Ok(None);
        }
        let axial = r.dot(frame.z);
        axial_lo = axial_lo.min(axial);
        axial_hi = axial_hi.max(axial);
        if index > 0 {
            length += point.sub(previous).length();
        }
        previous = point;
    }
    if axial_lo > -0.98 * radius
        || axial_hi < 0.98 * radius
        || length < 5.5 * radius
        || length > 7.0 * radius
    {
        return Ok(None);
    }
    Ok(Some(excluded))
}

/// `placement` turned so its z axis is `axis`, keeping its origin and handedness.
pub(super) fn frame_about_axis(placement: &Frame, axis: Vec3) -> Result<Frame, String> {
    let z = axis.normalized()?;
    let helper = [placement.x, placement.y, placement.z]
        .into_iter()
        .min_by(|a, b| a.dot(z).abs().total_cmp(&b.dot(z).abs()))
        .unwrap_or(placement.x);
    let x = helper.sub(z.scale(helper.dot(z))).normalized()?;
    Ok(Frame { origin: placement.origin, x, y: z.cross(x).normalized()?, z })
}

/// A sphere axis whose two poles both lie off the face, for a face that holds a
/// pole of its authored axis in its interior with no edge there.
///
/// Such a loop winds around the carrier's closed direction, so it is open in the
/// carrier's chart: the trim hull does not bound the material (the march window
/// loses the cap), and the planar arrangement cannot close the regions of a cut
/// without a seam and pole edge the face does not have (a reported
/// teapot's dome between two planes, whose spout pierced it around the pole).
/// On an axis whose poles are off the face the same boundary is one ordinary
/// closed trim. The sphere is the same point set on any axis.
///
/// `None` keeps the authored axis: a loop that does not wind, a band with both
/// poles excluded, a face with a pole on its boundary or a degenerate pole edge,
/// and a face too large to leave an antipodal pair clear of it (a hemisphere).
pub(super) fn pole_free_axis(
    frame: &Frame,
    loops: &[Vec<(&EdgeRecord, bool)>],
    face_same_sense: bool,
) -> Option<Vec3> {
    const SAMPLES: usize = 64;
    const MIN_CLEARANCE: f64 = 5.0 * std::f64::consts::PI / 180.0;
    const MIN_SEAM_GAP: f64 = 15.0 * std::f64::consts::PI / 180.0;
    let mut polylines: Vec<Vec<Vec3>> = Vec::new();
    for edges in loops {
        let mut polyline: Vec<Vec3> = Vec::new();
        for &(edge, forward) in edges {
            if edge.degenerate {
                return None;
            }
            for index in 0..=SAMPLES {
                let fraction = index as f64 / SAMPLES as f64;
                let fraction = if forward { fraction } else { 1.0 - fraction };
                let t = edge.t0 + (edge.t1 - edge.t0) * fraction;
                let direction = edge.curve.evaluate(t).ok()?.sub(frame.origin).normalized().ok()?;
                if polyline.last().is_none_or(|last: &Vec3| last.sub(direction).length() > 1e-9) {
                    polyline.push(direction);
                }
            }
        }
        if polyline.len() > 1 && polyline[0].sub(polyline[polyline.len() - 1]).length() <= 1e-9 {
            polyline.pop();
        }
        if polyline.len() < 3 {
            return None;
        }
        polylines.push(polyline);
    }
    let clearance = |axis: Vec3| -> f64 {
        polylines
            .iter()
            .flatten()
            .map(|point| point.dot(axis).abs().min(1.0).acos())
            .fold(f64::INFINITY, f64::min)
    };
    let azimuth = |point: Vec3, x: Vec3, y: Vec3| point.dot(y).atan2(point.dot(x));
    let winds = |axis: Vec3| -> Option<bool> {
        let turned = frame_about_axis(frame, axis).ok()?;
        Some(polylines.iter().any(|polyline| {
            let mut total = 0.0;
            for index in 0..polyline.len() {
                let a = azimuth(polyline[index], turned.x, turned.y);
                let b = azimuth(polyline[(index + 1) % polyline.len()], turned.x, turned.y);
                let mut step = b - a;
                if step > std::f64::consts::PI {
                    step -= std::f64::consts::TAU;
                } else if step < -std::f64::consts::PI {
                    step += std::f64::consts::TAU;
                }
                total += step;
            }
            (total / std::f64::consts::TAU).round() != 0.0
        }))
    };
    // Material is left of the traversal on the oriented face: the nearest
    // boundary sample says which side a clear direction is on.
    let on_material = |query: Vec3| -> Option<bool> {
        let mut best: Option<(f64, f64)> = None;
        for polyline in &polylines {
            let count = polyline.len();
            for index in 0..count {
                let point = polyline[index];
                let distance = point.sub(query).length();
                if best.is_some_and(|(nearest, _)| nearest <= distance) {
                    continue;
                }
                let tangent = polyline[(index + 1) % count].sub(polyline[(index + count - 1) % count]);
                let normal = if face_same_sense { point } else { point.scale(-1.0) };
                best = Some((distance, query.sub(point).dot(normal.cross(tangent))));
            }
        }
        best.map(|(_, side)| side > 0.0)
    };
    if clearance(frame.z) < MIN_CLEARANCE || !winds(frame.z)? {
        return None;
    }
    if !on_material(frame.z)? && !on_material(frame.z.scale(-1.0))? {
        return None;
    }
    let mut best: Option<(f64, Vec3)> = None;
    for a in -1i32..=1 {
        for b in -1i32..=1 {
            for c in -1i32..=1 {
                // One of each antipodal pair, and not the authored axis.
                if (a, b, c) <= (0, 0, 0) || (a == 0 && b == 0) {
                    continue;
                }
                let Ok(axis) = frame
                    .x
                    .scale(a as f64)
                    .add(frame.y.scale(b as f64))
                    .add(frame.z.scale(c as f64))
                    .normalized()
                else {
                    continue;
                };
                let margin = clearance(axis);
                if margin < MIN_CLEARANCE
                    || best.is_some_and(|(score, _)| score >= margin)
                    || winds(axis)?
                    || on_material(axis)?
                    || on_material(axis.scale(-1.0))?
                {
                    continue;
                }
                let turned = frame_about_axis(frame, axis).ok()?;
                let mut angles = polylines
                    .iter()
                    .flatten()
                    .map(|point| azimuth(*point, turned.x, turned.y))
                    .collect::<Vec<_>>();
                angles.sort_by(f64::total_cmp);
                let wrap = angles[0] + std::f64::consts::TAU - angles[angles.len() - 1];
                let gap = angles.windows(2).map(|pair| pair[1] - pair[0]).fold(wrap, f64::max);
                if gap >= MIN_SEAM_GAP {
                    best = Some((margin, axis));
                }
            }
        }
    }
    best.map(|(_, axis)| axis)
}

/// Resolve the other spherical equal-gap ambiguity: an outer loop containing
/// an edge that crosses a carrier pole in its INTERIOR. Longitude on the pole
/// is undefined, so the two opposite-meridian limits admit two half-period UV
/// connections, representing complementary spherical regions. Put the carrier
/// seam in the authored RIGHT/excluded side so material-on-the-left becomes a
/// single ordinary in-domain trim for every downstream region consumer.
pub(super) fn interior_pole_loop_seam(
    frame: &Frame,
    radius: f64,
    edges: &[(&EdgeRecord, bool)],
    face_same_sense: bool,
) -> Result<Option<Vec3>, String> {
    if edges.len() < 2 {
        return Ok(None);
    }
    const SAMPLES: usize = 256;
    let sphere_tolerance = 1e-4 * radius.max(1e-12);
    let pole_band = 1e-2 * radius;
    let mut has_bracketed_crossing = false;
    let mut angles = Vec::new();
    let mut excluded_sum = Vec3::default();

    for &(edge, forward) in edges {
        if edge.degenerate {
            continue;
        }
        let mut points = Vec::with_capacity(SAMPLES + 1);
        for index in 0..=SAMPLES {
            let fraction = index as f64 / SAMPLES as f64;
            let fraction = if forward { fraction } else { 1.0 - fraction };
            let t = edge.t0 + (edge.t1 - edge.t0) * fraction;
            let point = edge.curve.evaluate(t)?;
            let radial = point.sub(frame.origin);
            if (radial.length() - radius).abs() > sphere_tolerance {
                return Ok(None);
            }
            let equatorial = radial.sub(frame.z.scale(radial.dot(frame.z)));
            if equatorial.length() > pole_band {
                angles.push(
                    equatorial
                        .dot(frame.y)
                        .atan2(equatorial.dot(frame.x))
                        .rem_euclid(TAU),
                );
            }
            points.push(point);
        }

        let nonsingular = points
            .iter()
            .map(|point| {
                let radial = point.sub(frame.origin);
                radial.sub(frame.z.scale(radial.dot(frame.z))).length() > pole_band
            })
            .collect::<Vec<_>>();
        if let (Some(first), Some(last)) = (
            nonsingular.iter().position(|value| *value),
            nonsingular.iter().rposition(|value| *value),
        ) {
            if let Some(singular) = (first + 1..last).find(|index| !nonsingular[*index]) {
                let before = (first..singular)
                    .rev()
                    .find(|index| nonsingular[*index]);
                let after = (singular + 1..=last).find(|index| nonsingular[*index]);
                if let (Some(before), Some(after)) = (before, after) {
                    let equatorial = |point: Vec3| {
                        let radial = point.sub(frame.origin);
                        radial.sub(frame.z.scale(radial.dot(frame.z))).normalized()
                    };
                    if equatorial(points[before])?.dot(equatorial(points[after])?) < -0.98 {
                        has_bracketed_crossing = true;
                    }
                }
            }
        }

        // Discrete line integral of the authored right-side direction. Segment
        // length is retained as the weight; pole-adjacent segments naturally
        // contribute little and never require an undefined pole normal.
        for pair in points.windows(2) {
            let chord = pair[1].sub(pair[0]);
            let midpoint_radial = pair[0].add(pair[1]).scale(0.5).sub(frame.origin);
            if chord.length() <= 1e-14 * radius || midpoint_radial.length() <= pole_band {
                continue;
            }
            let face_normal = midpoint_radial
                .normalized()?
                .scale(if face_same_sense { 1.0 } else { -1.0 });
            excluded_sum = excluded_sum.add(chord.cross(face_normal));
        }
    }
    if !has_bracketed_crossing || angles.len() < 4 {
        return Ok(None);
    }

    // Prove the geometry-only seam choice was ambiguous: the two largest empty
    // azimuth gaps are nearly tied. A clearly unique gap retains `reseam`.
    angles.sort_by(|a, b| a.total_cmp(b));
    let mut gaps = Vec::with_capacity(angles.len());
    for index in 0..angles.len() {
        let start = angles[index];
        let end = if index + 1 < angles.len() {
            angles[index + 1]
        } else {
            angles[0] + TAU
        };
        gaps.push((end - start, start, end));
    }
    gaps.sort_by(|a, b| b.0.total_cmp(&a.0));
    if gaps.len() < 2 || (gaps[0].0 - gaps[1].0).abs() > 0.2 {
        return Ok(None);
    }

    let equatorial = excluded_sum.sub(frame.z.scale(excluded_sum.dot(frame.z)));
    if equatorial.length() <= 1e-6 * radius {
        return Ok(None);
    }
    let excluded = equatorial.normalized()?;
    let excluded_angle = excluded
        .dot(frame.y)
        .atan2(excluded.dot(frame.x))
        .rem_euclid(TAU);
    // The candidate must lie safely inside one of the tied empty gaps; if the
    // oriented integral points through the boundary, there is no proven safe
    // canonical seam and the historical reseam remains in force.
    let chosen_gap = gaps.iter().take(2).find(|&&(gap, start, end)| {
        let angle = if excluded_angle < start {
            excluded_angle + TAU
        } else {
            excluded_angle
        };
        angle > start + 0.05 && angle < end - 0.05 && gap > 0.1
    });
    let Some(&(_, start, end)) = chosen_gap else {
        return Ok(None);
    };
    let seam_angle = (0.5 * (start + end)).rem_euclid(TAU);
    let seam = frame
        .x
        .scale(seam_angle.cos())
        .add(frame.y.scale(seam_angle.sin()));
    if brep_geometry::env_read::var("BREP_DEBUG_STEP_LOOP").is_ok() {
        eprintln!(
            "sphere interior-pole seam: tied gaps {:.4}/{:.4}, excluded angle {:.4}",
            gaps[0].0, gaps[1].0, seam_angle
        );
    }
    Ok(Some(seam))
}

/// The u = 0 radial direction. For a partial-coverage face (a genuine azimuthal
/// gap, roughly 30°–330°) the seam goes in the middle of the gap so no edge
/// crosses it; for a full wrap it keeps the placement ref_direction (where
/// many files put the rim circles' seam vertices).
fn seam_meridian(frame: &Frame, samples: &[Vec3]) -> Vec3 {
    let mut angles: Vec<f64> = samples.iter().filter_map(|p| azimuth(frame, *p)).collect();
    if args::guarded() {
        angles.retain(|angle| angle.is_finite());
        angles.sort_by(f64::total_cmp);
    } else if angles.len() >= 2 {
        angles.sort_by(|a, b| a.partial_cmp(b).unwrap());
    }
    if angles.len() >= 2 {
        let mut best_gap = 0.0;
        let mut best_mid = 0.0;
        for index in 0..angles.len() {
            let start = angles[index];
            let end = if index + 1 < angles.len() {
                angles[index + 1]
            } else {
                angles[0] + TAU
            };
            let gap = end - start;
            if gap > best_gap {
                best_gap = gap;
                best_mid = start + gap / 2.0;
            }
        }
        if best_gap > 0.52 && best_gap < TAU - 0.52 {
            return frame
                .x
                .scale(best_mid.cos())
                .add(frame.y.scale(best_mid.sin()));
        }
    }
    frame.x
}

/// Full-revolution analytic surfaces built with u = 0 on the frame's x meridian
/// (the STEP ref_direction), so the surface seam aligns with the STEP seam edge.
pub(super) fn build_cylinder(
    frame: &Frame,
    radius: f64,
    base: Vec3,
    height: f64,
) -> Result<NurbsSurface, String> {
    let start = base.add(frame.x.scale(radius));
    let generatrix = make_line(start, start.add(frame.z.scale(height)))?;
    make_revolution(base, frame.z, &generatrix, TAU)
}

pub(super) fn build_cone(
    frame: &Frame,
    base: Vec3,
    radius_bottom: f64,
    radius_top: f64,
    height: f64,
) -> Result<NurbsSurface, String> {
    let start = base.add(frame.x.scale(radius_bottom));
    let end = base
        .add(frame.z.scale(height))
        .add(frame.x.scale(radius_top));
    let generatrix = make_line(start, end)?;
    make_revolution(base, frame.z, &generatrix, TAU)
}

pub(super) fn build_sphere(frame: &Frame, radius: f64) -> Result<NurbsSurface, String> {
    let meridian = make_arc(
        frame.origin,
        frame.x,
        frame.z,
        radius,
        -std::f64::consts::FRAC_PI_2,
        std::f64::consts::FRAC_PI_2,
    )?;
    make_revolution(frame.origin, frame.z, &meridian, TAU)
}

pub(super) fn build_torus(frame: &Frame, major: f64, minor: f64) -> Result<NurbsSurface, String> {
    // A horn (major == minor) or degenerate (major < minor) torus has its tube
    // touching or crossing the axis of revolution at the tube's innermost point
    // (tube angle PI): the inner "equator" collapses to a single point on the
    // axis — a degenerate pole, exactly like a sphere's pole. The classic
    // parameterisation starts the tube at the OUTER equator (angle 0), which for
    // a horn puts that collapsed pole at the interior tube parameter v=0.5 and
    // the outer equator on the v=0 seam. Both are fatal: the interior pinch makes
    // point projection near the outer-equator seam snap to v=0 (an ambiguous
    // branch), which collapses the fitted pcurve of any tube-spanning edge and
    // tears the face loop open ("uv gap ... is not a collapsed pole").
    //
    // Start the tube at the innermost point instead, so the collapse lands on the
    // v-domain boundary (v=0 and v=1, both the same axis point — a sphere-style
    // pole the loop-closer already knows how to synthesise) and the smooth outer
    // equator moves to the well-conditioned interior at v=0.5. A proper ring
    // torus (major > minor) never reaches the axis, so keep its seam at the outer
    // equator as before.
    let start_angle = if major <= minor * (1.0 + 1e-6) {
        std::f64::consts::PI
    } else {
        0.0
    };
    build_torus_from(frame, major, minor, start_angle)
}

/// The torus whose tube circle starts `start_angle` round from its outer
/// equator (towards the frame's z), so its v seam is the circle at that
/// angle: for a face whose holes leave the outer equator no room.
pub(super) fn build_torus_from(frame: &Frame, major: f64, minor: f64, start_angle: f64) -> Result<NurbsSurface, String> {
    let tube_center = frame.origin.add(frame.x.scale(major));
    let tube = make_arc(
        tube_center,
        frame.x,
        frame.z,
        minor,
        start_angle,
        start_angle + TAU,
    )?;
    make_revolution(frame.origin, frame.z, &tube, TAU)
}

/// How far a STEP conic edge's VERTEX_POINT may sit off the conic the edge is
/// trimmed on before the edge is refused as mismatched.
///
/// The reconstructed endpoint is the vertex PROJECTED onto the conic, so the
/// miss measured against it is purely the vertex's distance off the ideal
/// curve. Two regimes are telling it apart: a wrong radius, placement or sense
/// puts the vertex O(semi-axis) off, hence the relative term; vendor vertex
/// noise is an ABSOLUTE export-precision quantity that does not shrink with the
/// arc, hence the floor.
///
/// The floor is [`crate::VERTEX_MATCH_FLOOR`] — the band under which
/// [`crate::BrepSolid::validate`] calls a curve end and its vertex the SAME
/// point — because that is the miss the kernel accepts as-is for every other
/// curve type (`heal_imported_edge_endpoints` leaves misses inside it
/// untouched). Refusing a conic tighter than that refuses geometry the kernel
/// already validates. It used to be floored at `WELD_FLOOR` (1e-5, the boolean
/// assembler's weld radius — a different identity question), which left a
/// small arc with only its relative term: on `raspbery_pi_3.step` body #171923
/// (`MOLEX_672983090` 'Imported3', face #157815) two r = 0.15 mm fillet arcs
/// (#78939, #229506) meet a shared-corner vertex that SolidWorks placed 4.13e-4
/// mm radially off the circle, above the 1.5e-4 mm relative term and a whole
/// body was refused for a 0.4 µm miss.
///
/// A conic miss ABOVE this band is still refused: degree-2 curves are
/// deliberately excluded from `heal_imported_edge_endpoints` (translating a
/// rational conic's control points would deform the exact circle), so there is
/// no heal lane to hand it to.
fn conic_vertex_band(semi_axis: f64) -> f64 {
    (semi_axis * 1e-3).max(crate::VERTEX_MATCH_FLOOR)
}

/// The parameter of the point of the ellipse `(a cos t, b sin t)` nearest to
/// `(x, y)` in its plane.
///
/// `atan2(y / b, x / a)` is exact for a point ON the ellipse and for a
/// circle, but for a point slightly off a very eccentric ellipse it is not the
/// nearest point: on a cylinder's shallow section (a = 145 inch, b = 0.079
/// inch) a vertex 2.8 microns off the curve was placed 0.86 mm away from it,
/// and the edge's end tore its face's parameter loop open. When that estimate
/// misses the point by more than `VERTEX_MATCH_FLOOR`, it is refined by Newton on `(P - E(t)) . E'(t) = 0`, each step
/// halved until the distance decreases.
pub(super) fn nearest_ellipse_angle(a: f64, b: f64, x: f64, y: f64) -> f64 {
    let mut theta = (y / b).atan2(x / a);
    if (a - b).abs() <= 1e-12 * a.max(b) {
        return theta;
    }
    let distance = |t: f64| (x - a * t.cos()).hypot(y - b * t.sin());
    let mut current = distance(theta);
    // Within the vertex-match floor the atan2 point already meets the vertex
    // as closely as validation asks, so it is kept bit for bit.
    if current <= crate::VERTEX_MATCH_FLOOR {
        return theta;
    }
    for _ in 0..64 {
        let (sin, cos) = theta.sin_cos();
        let (ex, ey) = (a * cos, b * sin);
        let (dx, dy) = (-a * sin, b * cos);
        let f = (x - ex) * dx + (y - ey) * dy;
        let slope = (x - ex) * -ex + (y - ey) * -ey - (dx * dx + dy * dy);
        if !(slope.abs() > 0.0) {
            break;
        }
        let mut step = (f / slope).clamp(-0.5, 0.5);
        let mut accepted = false;
        for _ in 0..40 {
            let candidate = distance(theta - step);
            if candidate < current {
                theta -= step;
                current = candidate;
                accepted = true;
                break;
            }
            step *= 0.5;
        }
        if !accepted || step.abs() <= 1e-15 {
            break;
        }
    }
    theta
}

/// Build a circle (`a == b`) or ellipse arc on `frame`, oriented so
/// `evaluate(t0) == p_start` and `evaluate(t1) == p_end`. The STEP conic is
/// parameterised CCW in the placement plane; `same_sense` picks the direction.
/// Only an EDGE_CURVE which repeats the same STEP VERTEX_POINT is `closed`.
pub(super) fn build_conic_edge(
    frame: &Frame,
    a: f64,
    b: f64,
    p_start: Vec3,
    p_end: Vec3,
    same_sense: bool,
    closed: bool,
) -> Result<NurbsCurve, String> {
    let angle = |p: Vec3| {
        let delta = p.sub(frame.origin);
        nearest_ellipse_angle(a, b, delta.dot(frame.x), delta.dot(frame.y))
    };
    let theta_start = angle(p_start);
    let theta_end = angle(p_end);
    let tau = std::f64::consts::TAU;
    // A conic edge between two distinct vertices at
    // one point of the conic is a zero-length edge at that point, built as a
    // degenerate line like a pole's. abc_00017798's threaded bore starts both
    // thread helices at one point of its r 2.51 mm end circle and writes that
    // circle between two vertex entities there: the wall's loop winds zero
    // only with the circle of no length (helices -3.5 and +4.5 turns, far rim
    // -1), and the end face's hole is the thread's cam profile alone. Read as
    // an arc of zero angle the face was refused (`makeArc: endAngle must
    // exceed startAngle`).
    if !closed
        && theta_start == theta_end
        && p_start.sub(p_end).length() <= crate::VERTEX_MATCH_FLOOR
    {
        return crate::make_line(p_start, p_end).map_err(|error| error.to_string());
    }

    let curve = if closed {
        let arc = build_ellipse_arc(frame, a, b, theta_start, theta_start + tau)?;
        if same_sense {
            arc
        } else {
            arc.reversed()?
        }
    } else if same_sense {
        let mut end = theta_end;
        while end < theta_start {
            end += tau;
        }
        build_ellipse_arc(frame, a, b, theta_start, end)?
    } else {
        let mut start = theta_start;
        while start < theta_end {
            start += tau;
        }
        build_ellipse_arc(frame, a, b, theta_end, start)?.reversed()?
    };

    // Verify the trimmed conic actually connects the edge vertices. Note the
    // reconstructed arc endpoints are the vertices PROJECTED onto the conic:
    // both branches evaluate to the on-conic point at `angle(p_start)` /
    // `angle(p_end)`, and the wrap direction only changes which way the arc
    // travels BETWEEN them, never where the endpoints land. So this deviation is
    // purely how far each vertex sits off the ideal conic — genuine CAD
    // modelling noise (the source system placed the vertex, an intersection with
    // a neighbouring edge, a fraction of a micron off the nominal circle), not a
    // parse error.
    //
    // The band is [`conic_vertex_band`]: a wrong radius or placement puts a
    // vertex O(radius) off — orders of magnitude above it — so a genuinely
    // mismatched conic is still rejected, while vertex noise inside the kernel's
    // own "curve end and vertex are the same point" band is accepted exactly as
    // it is for every other curve type. The band only GATES: the returned arc is
    // the same exact conic either way, trimmed at the projected vertices.
    let [t0, t1] = curve.domain()?;
    let tolerance = conic_vertex_band(a.max(b));
    if curve.evaluate(t0)?.sub(p_start).length() > tolerance
        || curve.evaluate(t1)?.sub(p_end).length() > tolerance
    {
        return conic_onto_vertices(&curve, a.max(b), p_start, p_end, closed)?
            .ok_or_else(|| "step_import: conic edge endpoints do not match its vertices".into());
    }
    Ok(curve)
}

/// Largest vertex miss [`conic_onto_vertices`] carries the conic onto, as a
/// fraction of the smaller of the semi-axis and (for an open arc) the chord.
///
/// Ten times the relative term of [`conic_vertex_band`]. The misses this
/// admits are vendor imprecision measured on real exports: vertices out of a
/// circle's plane by 1.0e-3 to 1.9e-3 of the radius (0.0055 mm on a 5.5 mm
/// arc, 0.0066 mm on a 4.25 mm arc, 0.0123 mm on a 6.35 mm arc), where the
/// neighbouring edges meet the vertex exactly. A vertex 6% of the radius off (two parallel circles 0.41 inch
/// apart ending on one vertex between them) is broken geometry and stays
/// refused, as does the identity band's own `1.2 * VERTEX_MATCH_FLOOR` miss on
/// a 0.15 mm arc (4% of its radius).
const CONIC_VERTEX_FIT_FRACTION: f64 = 1e-2;

/// Carry an exact conic arc onto edge vertices it misses by more than
/// [`conic_vertex_band`] but by less than [`CONIC_VERTEX_FIT_FRACTION`] of its
/// size, or `None` when the miss is larger.
///
/// The curve ends at the vertices' projections onto the conic; a vertex off
/// the conic's plane (or radius) by vendor imprecision leaves that miss as an
/// edge-end vs vertex gap the validator refuses. The spline heal
/// (`heal_imported_edge_endpoints`) moves end control points, which would
/// deform a conic; instead the WHOLE arc is mapped by the similarity (uniform
/// scale, the minimal rotation, a translation) that takes its two ends onto the
/// two vertices. A similarity maps a circle to a circle and an ellipse to an
/// ellipse, so the edge stays an exact conic, moved and resized by at most the
/// miss. A closed conic (one vertex) is translated.
fn conic_onto_vertices(
    curve: &NurbsCurve,
    semi_axis: f64,
    p_start: Vec3,
    p_end: Vec3,
    closed: bool,
) -> Result<Option<NurbsCurve>, String> {
    let [t0, t1] = curve.domain()?;
    let (q_start, q_end) = (curve.evaluate(t0)?, curve.evaluate(t1)?);
    let miss = q_start.sub(p_start).length().max(q_end.sub(p_end).length());
    let chord = q_end.sub(q_start);
    let size = if closed {
        semi_axis
    } else {
        semi_axis.min(chord.length())
    };
    if !(miss <= CONIC_VERTEX_FIT_FRACTION * size) {
        return Ok(None);
    }
    let map: Box<dyn Fn(Vec3) -> Vec3> = if closed {
        let shift = p_start.sub(q_start);
        Box::new(move |point: Vec3| point.add(shift))
    } else {
        let target = p_end.sub(p_start);
        let scale = target.length() / chord.length();
        let (from, to) = (chord.normalized()?, target.normalized()?);
        // Rodrigues rotation taking `from` onto `to` about their common normal.
        let axis = from.cross(to);
        let (sin_sq, cos) = (axis.dot(axis), from.dot(to));
        let rotate = move |v: Vec3| {
            if sin_sq <= 1e-30 {
                return v;
            }
            v.scale(cos)
                .add(axis.cross(v))
                .add(axis.scale(axis.dot(v) * (1.0 - cos) / sin_sq))
        };
        Box::new(move |point: Vec3| p_start.add(rotate(point.sub(q_start)).scale(scale)))
    };
    let control_points = curve
        .control_points
        .iter()
        .map(|control| Ok(Vec4::from_point(map(control.point()?), control.w)))
        .collect::<Result<Vec<_>, String>>()?;
    Ok(Some(NurbsCurve::new(curve.degree, curve.knots.clone(), control_points)?))
}

/// Build the bounded positive branch of a STEP HYPERBOLA. ISO 10303 places the
/// curve at `origin + a*cosh(t)*x + b*sinh(t)*y`; unlike an ellipse it is not
/// periodic, so `same_sense` must agree with the endpoint parameter ordering.
pub(super) fn build_hyperbola_edge(
    frame: &Frame,
    a: f64,
    b: f64,
    p_start: Vec3,
    p_end: Vec3,
    same_sense: bool,
    closed: bool,
) -> Result<NurbsCurve, String> {
    if closed {
        return Err("step_import: HYPERBOLA edge cannot be closed".into());
    }
    if !a.is_finite() || a <= 0.0 || !b.is_finite() || b <= 0.0 {
        return Err("step_import: HYPERBOLA semi-axes must be positive".into());
    }
    let t_start = (p_start.sub(frame.origin).dot(frame.y) / b).asinh();
    let t_end = (p_end.sub(frame.origin).dot(frame.y) / b).asinh();
    build_open_conic_edge(
        "HYPERBOLA",
        t_start,
        t_end,
        same_sense,
        conic_vertex_band(a.max(b)),
        p_start,
        p_end,
        |lo, hi| make_hyperbola(frame.origin, frame.x, frame.y, a, b, lo, hi),
    )
}

/// Build a bounded STEP PARABOLA, parameterized in its placement frame as
/// `origin + focal*t^2*x + 2*focal*t*y`.
pub(super) fn build_parabola_edge(
    frame: &Frame,
    focal: f64,
    p_start: Vec3,
    p_end: Vec3,
    same_sense: bool,
    closed: bool,
) -> Result<NurbsCurve, String> {
    if closed {
        return Err("step_import: PARABOLA edge cannot be closed".into());
    }
    if !focal.is_finite() || focal <= 0.0 {
        return Err("step_import: PARABOLA focal distance must be positive".into());
    }
    let t_start = p_start.sub(frame.origin).dot(frame.y) / (2.0 * focal);
    let t_end = p_end.sub(frame.origin).dot(frame.y) / (2.0 * focal);
    build_open_conic_edge(
        "PARABOLA",
        t_start,
        t_end,
        same_sense,
        conic_vertex_band(focal),
        p_start,
        p_end,
        |lo, hi| make_parabola(frame.origin, frame.x, frame.y, focal, lo, hi),
    )
}

fn build_open_conic_edge(
    label: &str,
    t_start: f64,
    t_end: f64,
    same_sense: bool,
    tolerance: f64,
    p_start: Vec3,
    p_end: Vec3,
    build: impl FnOnce(f64, f64) -> Result<NurbsCurve, String>,
) -> Result<NurbsCurve, String> {
    let span = t_end - t_start;
    let parameter_tol = 1e-12 * (1.0 + t_start.abs().max(t_end.abs()));
    if (same_sense && span < -parameter_tol) || (!same_sense && span > parameter_tol) {
        return Err(format!(
            "step_import: {label} edge orientation disagrees with same_sense"
        ));
    }
    if span.abs() <= parameter_tol {
        return Err(format!("step_import: {label} edge has coincident parameters"));
    }
    let curve = if same_sense {
        build(t_start, t_end)?
    } else {
        build(t_end, t_start)?.reversed()?
    };
    // Parameter recovery from one local coordinate also succeeds for points
    // off the carrier, so compare the exact reconstructed endpoints.
    let [u0, u1] = curve.domain()?;
    if curve.evaluate(u0)?.sub(p_start).length() > tolerance
        || curve.evaluate(u1)?.sub(p_end).length() > tolerance
    {
        return Err(format!(
            "step_import: {label} edge endpoints do not match its vertices"
        ));
    }
    Ok(curve)
}

/// A circle arc (`a == b`) directly, or an ellipse arc as the affine image of a
/// unit circle arc (an affine map preserves the exact rational-quadratic form).
pub(super) fn build_ellipse_arc(
    frame: &Frame,
    a: f64,
    b: f64,
    theta_start: f64,
    theta_end: f64,
) -> Result<NurbsCurve, String> {
    if (a - b).abs() <= 1e-12 * a.max(1.0) {
        return make_arc(frame.origin, frame.x, frame.y, a, theta_start, theta_end);
    }
    let unit = make_arc(frame.origin, frame.x, frame.y, 1.0, theta_start, theta_end)?;
    let control_points = unit
        .control_points
        .iter()
        .map(|control| {
            let point = control.point()?;
            let delta = point.sub(frame.origin);
            let mapped = frame
                .origin
                .add(frame.x.scale(a * delta.dot(frame.x)))
                .add(frame.y.scale(b * delta.dot(frame.y)))
                .add(frame.z.scale(delta.dot(frame.z)));
            Ok(Vec4::from_point(mapped, control.w))
        })
        .collect::<Result<Vec<_>, String>>()?;
    NurbsCurve::new(unit.degree, unit.knots.clone(), control_points)
}

/// (u_min, u_max, v_min, v_max) sampled across a pcurve's domain.
pub(super) fn pcurve_extent(pcurve: &NurbsCurve) -> Result<(f64, f64, f64, f64), String> {
    let [t0, t1] = pcurve.domain()?;
    let (mut u_lo, mut u_hi) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut v_lo, mut v_hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for index in 0..=8 {
        let point = pcurve.evaluate(t0 + (t1 - t0) * index as f64 / 8.0)?;
        u_lo = u_lo.min(point.x);
        u_hi = u_hi.max(point.x);
        v_lo = v_lo.min(point.y);
        v_hi = v_hi.max(point.y);
    }
    Ok((u_lo, u_hi, v_lo, v_hi))
}

pub(super) fn pcurve_tracks_edge(
    surface: &NurbsSurface,
    pcurve: &NurbsCurve,
    edge: &NurbsCurve,
    edge_start: f64,
    edge_end: f64,
    forward: bool,
    tolerance: f64,
) -> Result<bool, String> {
    pcurve_tracks_edge_with(
        pcurve, edge, [edge_start, edge_end], forward,
        |u, v| surface.evaluate(u, v),
        |distance| !(distance > tolerance),
    )
}

pub(super) fn pcurve_tracks_edge_with(
    pcurve: &NurbsCurve,
    edge: &NurbsCurve,
    [edge_start, edge_end]: [f64; 2],
    forward: bool,
    evaluate: impl Fn(f64, f64) -> Result<Vec3, String>,
    accepts_distance: impl Fn(f64) -> bool,
) -> Result<bool, String> {
    let [p0, p1] = pcurve.domain()?;
    for index in 0..=64 {
        let fraction = index as f64 / 64.0;
        let uv = pcurve.evaluate(p0 + (p1 - p0) * fraction)?;
        let represented = evaluate(uv.x, uv.y)?;
        let edge_fraction = if forward { fraction } else { 1.0 - fraction };
        let point = edge.evaluate(edge_start + (edge_end - edge_start) * edge_fraction)?;
        if !accepts_distance(represented.sub(point).length()) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Snap a seam pcurve's constant coordinate onto the exact domain boundary.
pub(super) fn pin_pcurve(pcurve: &mut NurbsCurve, pin_u: bool, boundary: f64) -> Result<(), String> {
    let mut control_points = pcurve.control_points.clone();
    for control in &mut control_points {
        if pin_u {
            control.x = boundary * control.w;
        } else {
            control.y = boundary * control.w;
        }
    }
    *pcurve = NurbsCurve::new(pcurve.degree, pcurve.knots.clone(), control_points)?;
    Ok(())
}

/// Move a clamped curve's first/last control points so it interpolates `start`
/// and `end` exactly, but ONLY for an endpoint that currently misses its target
/// by more than `tolerance`. Leaving already-coincident endpoints untouched
/// keeps every import whose ruling already lands on its vertices byte-identical;
/// only a ruling that strayed a fit-tolerance off (near a pole) is corrected.
/// Control points are homogeneous, so scale the target by the weight.
pub(super) fn snap_curve_endpoints(
    curve: &NurbsCurve,
    start: Vec3,
    end: Vec3,
    tolerance: f64,
) -> Result<NurbsCurve, String> {
    let [t0, t1] = curve.domain()?;
    let mut control_points = curve.control_points.clone();
    if curve.evaluate(t0)?.sub(start).length() > tolerance {
        if let Some(first) = control_points.first_mut() {
            let w = first.w;
            *first = Vec4 {
                x: start.x * w,
                y: start.y * w,
                z: start.z * w,
                w,
            };
        }
    }
    if curve.evaluate(t1)?.sub(end).length() > tolerance {
        if let Some(last) = control_points.last_mut() {
            let w = last.w;
            *last = Vec4 {
                x: end.x * w,
                y: end.y * w,
                z: end.z * w,
                w,
            };
        }
    }
    NurbsCurve::new(curve.degree, curve.knots.clone(), control_points)
}

/// Vendor endpoint-imprecision ceiling (mm) for
/// [`heal_imported_edge_endpoints`]: a curve end this far from the vertex the
/// STEP file says it meets is still the same corner saved from two
/// approximations; beyond it the disagreement is real broken geometry and must
/// be refused rather than snapped shut.
///
/// 100 microns. Vendor endpoint misses observed on the ABC corpus top out
/// around 22 microns (abc_00000218 vertex #11093: two incident B-splines stop
/// 9.7 and 22.2 microns short of it on opposite sides), so this leaves several
/// times that headroom while staying orders below a genuinely disconnected
/// edge.
pub(super) const VENDOR_ENDPOINT_HEAL_CEILING: f64 = 1e-1;

/// Pull an imported edge's 3D curve endpoints ONTO the topological vertices the
/// STEP file says they meet at.
///
/// Vendor exporters commit a VERTEX_POINT and its incident edges' 3D curves as
/// INDEPENDENT approximations of the same corner, so the curve ends stop short
/// of (or overshoot) the vertex by an export-precision amount. This kernel keeps
/// exact 3D edges and exact vertices — the same policy `reconcile_edges_onto_surfaces`
/// states ("vendor vertices are accurate; the drift is in the curve") — so the
/// curve is the representation that moves. Leaving the miss in place both fails
/// `BrepSolid::validate`'s edge-endpoint-vs-vertex check and tears the face's
/// parameter loop open: two neighbouring coedges that meet at ONE vertex project
/// to two different uv points, and the loop closer sees a gap it cannot honestly
/// bridge (abc_00000218 face #929: `uv gap (0.895, 0.0)->(0.933, 0.0)`, a 32
/// micron 3D jump straight out of the two curves' 9.7/22.2 micron vertex misses).
///
/// Moving only the endpoint control point can rotate the tangent dramatically
/// when its first span is short. Translate the endpoint AND its adjacent
/// control point by the same delta instead: endpoint interpolation becomes
/// exact while the endpoint tangent vector is preserved byte-for-byte. Both
/// control points influence only the curve's FIRST (resp. last) knot span, so a
/// multi-span curve keeps its interior geometry untouched.
///
/// A DEGREE-1 curve is the exception: its control points are its own polyline
/// vertices, so only the endpoint one moves — re-aiming the end segment,
/// exactly how a `LINE` edge is built in the first place (`resolve_edge_curve`
/// makes it the chord between the two STEP vertices). Vendors do write straight
/// edges as degree-1 B-splines rather than `LINE` (abc_00000023 `#39007`), and
/// those miss their vertices like any other spline.
///
/// This is deliberately not a general snap:
/// * a rational degree-2 curve is left alone — it is an exact circle/ellipse
///   that a control-point translation would deform (a polynomial quadratic is
///   healed like any spline);
/// * a miss beyond [`VENDOR_ENDPOINT_HEAL_CEILING`], or past the curve's own
///   half-chord (which would fold the end past the middle), is real broken
///   geometry and is refused, so the honest import error still surfaces;
/// * a miss already inside [`crate::VERTEX_MATCH_FLOOR`] — the absolute band
///   under which the validator calls the curve end and the vertex the SAME
///   point — is left untouched, so ordinary imports keep their vendor curves
///   byte-for-byte. (On a part large enough for the validator's size-coupled
///   term to exceed that floor, a miss between the two is healed rather than
///   merely tolerated: the exact meeting is strictly the better model, and the
///   move is bounded by the vendor ceiling either way.)
pub(super) fn heal_imported_edge_endpoints(
    curve: &NurbsCurve,
    start: Vec3,
    end: Vec3,
) -> Result<NurbsCurve, String> {
    // Opt-out for A/B bisection of a STEP-import regression against this heal
    // (the same lever `BREP_NO_PCURVE_REPAIR` gives the branch-jump repair).
    let polyline = curve.degree == 1;
    // An exact conic is a RATIONAL quadratic; a polynomial quadratic B-spline
    // is free-form like any other spline and misses its vertices like one
    // (four Parasolid sheets written with quadratic B-spline edges were
    // refused 6-11 microns short of a vertex).
    let rational = curve.control_points.iter().any(|control| (control.w - 1.0).abs() > 1e-12);
    let exact_conic = curve.degree == 2 && rational;
    if exact_conic
        || curve.degree == 0
        || curve.control_points.len() < curve.degree + 1
        || brep_geometry::env_read::var("BREP_STEP_NO_ENDPOINT_HEAL").is_ok()
    {
        return Ok(curve.clone());
    }
    let [t0, t1] = curve.domain()?;
    let curve_start = curve.evaluate(t0)?;
    let curve_end = curve.evaluate(t1)?;
    let chord = curve_end.sub(curve_start).length();
    if !(chord > 0.0) {
        return Ok(curve.clone());
    }
    let start_delta = start.sub(curve_start);
    let end_delta = end.sub(curve_end);
    let should_heal = |gap: f64| {
        gap > crate::VERTEX_MATCH_FLOOR
            && gap <= VENDOR_ENDPOINT_HEAL_CEILING
            && gap <= 0.5 * chord
    };
    let heal_start = should_heal(start_delta.length());
    let heal_end = should_heal(end_delta.length());
    if !(heal_start || heal_end) {
        return Ok(curve.clone());
    }
    let mut control_points = curve.control_points.clone();
    let translate = |control: &mut Vec4, delta: Vec3| {
        control.x += delta.x * control.w;
        control.y += delta.y * control.w;
        control.z += delta.z * control.w;
    };
    let last = control_points.len() - 1;
    // With three control points the start's and the end's neighbours are one
    // pole; it takes half of each delta, which adds exactly the linear blend
    // (1 - t) start_delta + t end_delta to a single quadratic span, instead of
    // both deltas whole (a bulge).
    let shared = !polyline && last == 2;
    let neighbour_share = if shared { 0.5 } else { 1.0 };
    if heal_start {
        translate(&mut control_points[0], start_delta);
        if !polyline {
            translate(&mut control_points[1], start_delta.scale(neighbour_share));
        }
    }
    if heal_end {
        translate(&mut control_points[last], end_delta);
        if !polyline {
            translate(&mut control_points[last - 1], end_delta.scale(neighbour_share));
        }
    }
    // A heal moves the end poles; it must not turn a leg of the control
    // polygon around (a large miss on a short curve folds it back on itself).
    // Such a curve is left as written, for validation to judge.
    let leg = |points: &[Vec4], i: usize| -> Option<Vec3> {
        Some(points[i + 1].point().ok()?.sub(points[i].point().ok()?))
    };
    for i in [0, 1, last.saturating_sub(2), last.saturating_sub(1)] {
        if i + 1 > last {
            continue;
        }
        let (Some(before), Some(after)) = (leg(&curve.control_points, i), leg(&control_points, i)) else {
            return Ok(curve.clone());
        };
        if !(after.dot(before) > 0.0) {
            return Ok(curve.clone());
        }
    }
    NurbsCurve::new(curve.degree, curve.knots.clone(), control_points)
}

/// Translate a pcurve by (du, dv) in parameter space (whole-period shift on a
/// periodic surface). Control points are homogeneous, so scale by the weight.
pub(super) fn shift_pcurve(pcurve: &NurbsCurve, du: f64, dv: f64) -> Result<NurbsCurve, String> {
    let control_points = pcurve
        .control_points
        .iter()
        .map(|c| Vec4 {
            x: c.x + du * c.w,
            y: c.y + dv * c.w,
            z: c.z,
            w: c.w,
        })
        .collect();
    NurbsCurve::new(pcurve.degree, pcurve.knots.clone(), control_points)
}

/// Whether every control point of a pcurve lies inside the surface domain (with
/// a small relative slack so a boundary-touching seam ruling still qualifies).
pub(super) fn pcurve_in_domain(pcurve: &NurbsCurve, u0: f64, u1: f64, v0: f64, v1: f64) -> bool {
    let eu = 1e-3 * (u1 - u0).abs().max(1.0);
    let ev = 1e-3 * (v1 - v0).abs().max(1.0);
    pcurve.control_points.iter().all(|c| {
        if c.w.abs() <= 1e-12 {
            return false;
        }
        let u = c.x / c.w;
        let v = c.y / c.w;
        u >= u0 - eu && u <= u1 + eu && v >= v0 - ev && v <= v1 + ev
    })
}

/// Signed sense (in surface u) of `curve` as its parameter runs `t0`→`t1`,
/// measured by the change in projected u across two interior samples with the
/// periodic wrap removed. Positive means the curve advances with increasing u
/// (the direction of `surface.iso_curve_v`); negative means it runs against it.
pub(super) fn original_u_direction(
    surface: &NurbsSurface,
    curve: &NurbsCurve,
    t0: f64,
    t1: f64,
    u0: f64,
    u1: f64,
) -> Result<f64, String> {
    let span = u1 - u0;
    let sample_u = |fraction: f64| -> Result<f64, String> {
        let point = curve.evaluate(t0 + (t1 - t0) * fraction)?;
        Ok(crate::project_point_to_surface(surface, point)?.u)
    };
    let u_a = sample_u(0.25)?;
    let u_b = sample_u(0.35)?;
    let mut delta = u_b - u_a;
    if span > 1e-12 {
        if delta > span * 0.5 {
            delta -= span;
        } else if delta < -span * 0.5 {
            delta += span;
        }
    }
    Ok(delta)
}

/// Genus reproducing `validate`'s reduced-complex Euler accounting:
/// genus = shells − (V − E + F − H)/2 over the non-degenerate 1-skeleton.
pub(super) fn euler_genus(solid: &BrepSolid) -> i64 {
    use std::collections::HashSet;
    let non_degenerate_vertices: HashSet<u64> = solid
        .edges
        .iter()
        .filter(|edge| !edge.degenerate)
        .flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id])
        .collect();
    let vertex_count = solid
        .vertices
        .iter()
        .filter(|vertex| non_degenerate_vertices.contains(&vertex.id))
        .count() as i64;
    let edge_count = solid.edges.iter().filter(|edge| !edge.degenerate).count() as i64;
    let face_count: i64 = solid
        .shells
        .iter()
        .map(|shell| shell.faces.len() as i64)
        .sum();
    let hole_count = solid.bounding_hole_count();
    let shell_count = solid.shells.len() as i64;
    // Credit coincident parallel edge pairs exactly like validate() does,
    // so the derived genus matches the Euler check.
    let characteristic = vertex_count - edge_count + face_count - hole_count
        + solid.coincident_parallel_edge_pairs() as i64;
    if brep_geometry::env_read::var("BREP_DEBUG_STEP_LOOP").is_ok() {
        let mut uses = std::collections::HashMap::<u64, usize>::new();
        for coedge in solid
            .shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .flat_map(|face| &face.loops)
            .flat_map(|loop_record| &loop_record.coedges)
        {
            *uses.entry(coedge.edge_id).or_default() += 1;
        }
        let odd: Vec<u64> = solid
            .edges
            .iter()
            .filter(|edge| !edge.degenerate && uses.get(&edge.id).copied().unwrap_or(0) != 2)
            .map(|edge| edge.id)
            .collect();
        eprintln!(
            "EULER V={vertex_count} E={edge_count} F={face_count} H={hole_count} chi={characteristic} shells={shell_count} non-two-use={odd:?}"
        );
        for (index, first) in solid.vertices.iter().enumerate() {
            for second in solid.vertices.iter().skip(index + 1) {
                let gap = first.point.sub(second.point).length();
                if gap < 1e-3 {
                    eprintln!(
                        "  NEAR-DUP vertices {} and {} gap {:.9} at ({:.4},{:.4},{:.4})",
                        first.id, second.id, gap, first.point.x, first.point.y, first.point.z
                    );
                }
            }
        }
        let mut directions = std::collections::HashMap::<u64, Vec<bool>>::new();
        for coedge in solid
            .shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .flat_map(|face| &face.loops)
            .flat_map(|loop_record| &loop_record.coedges)
        {
            directions
                .entry(coedge.edge_id)
                .or_default()
                .push(coedge.forward);
        }
        for (edge_id, uses) in &directions {
            if uses.len() == 2 && uses[0] == uses[1] {
                eprintln!("  SAME-DIRECTION uses on edge {edge_id}: {uses:?}");
            }
        }
        // Edges visited twice within the SAME loop (slits/seams) vs across loops.
        for shell in &solid.shells {
            for face in &shell.faces {
                for loop_record in &face.loops {
                    let mut counts = std::collections::HashMap::<u64, usize>::new();
                    for coedge in &loop_record.coedges {
                        *counts.entry(coedge.edge_id).or_default() += 1;
                    }
                    for (edge_id, count) in counts {
                        if count >= 2 {
                            eprintln!(
                                "  DOUBLED edge {edge_id} x{count} within loop {} of face {}",
                                loop_record.id, face.id
                            );
                        }
                    }
                }
            }
        }
    }
    shell_count - characteristic / 2
}
