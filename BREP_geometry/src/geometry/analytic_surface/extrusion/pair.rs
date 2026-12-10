use super::*;

/// Parallel extrusions meet along rulings through the crossings of their
/// profiles projected perpendicular to the common axis. Only profile pairs
/// covered by the exact curve crossing lanes are admitted; overlaps,
/// unsupported conics and uncertain contacts keep general SSI.
pub fn parallel_extrusion_sections(a: &ExtrusionStructure, b: &ExtrusionStructure, tolerance: f64) -> Option<Vec<NurbsCurve>> {
    parallel_sections_impl(a,b,tolerance,false)
}

/// Complete polynomial-profile crossings, declining unresolved contacts or
/// overlaps. The ordinary analytic path does not call this entry point.
pub fn certified_parallel_extrusion_sections(a:&ExtrusionStructure,b:&ExtrusionStructure,tolerance:f64)->Option<Vec<NurbsCurve>> {
    parallel_sections_impl(a,b,tolerance,true)
}

fn parallel_sections_impl(a:&ExtrusionStructure,b:&ExtrusionStructure,tolerance:f64,certified:bool)->Option<Vec<NurbsCurve>> {
    if !tolerance.is_finite() || tolerance <= 0.0 { return None; }
    let norm = |v:Vec3| if certified {
        crate::certified_planar::distance_upper(v,Vec3::default())
    } else {v.length()};
    let axis = a.direction.normalized().ok()?;
    let other = b.direction.normalized().ok()?;
    if norm(axis.cross(other)) > 32.0*f64::EPSILON { return None; }
    // Bound the discarded perpendicular motion over both entire sweeps,
    // including normalization roundoff in the chosen common axis.
    let drift = |e: &ExtrusionStructure| -> Option<f64> {
        let length = e.sweep_domain[1]-e.sweep_domain[0];
        let value = norm(e.direction.sub(axis.scale(e.direction.dot(axis))))*length;
        if !length.is_finite() || length <= 0.0 || !value.is_finite() { return None; }
        Some(value)
    };
    let drift_a = drift(a)?;
    let drift_b = drift(b)?;
    if drift_a+drift_b > tolerance { return None; }
    let origin = a.profile.control_points.first()?.point().ok()?;
    let projected = |curve: &NurbsCurve| -> Option<NurbsCurve> {
        let controls = curve.control_points.iter().map(|p| {
            let delta = p.point().ok()?.sub(origin);
            let q = delta.sub(axis.scale(delta.dot(axis)));
            Some(crate::Vec4{x:q.x*p.w,y:q.y*p.w,z:q.z*p.w,w:p.w})
        }).collect::<Option<Vec<_>>>()?;
        NurbsCurve::new(curve.degree,curve.knots.clone(),controls).ok()
    };
    let pa = projected(&a.profile)?; let pb = projected(&b.profile)?;
    let hits = if certified {
        let (decline, check) = (overlap_decline_enabled(), overlap_decline_check());
        if decline || check {
            let coincide = profiles_coincide(&pa,&pb,tolerance);
            if check {
                // Every pair the proof declines, and every pair the old station test read as
                // overlapping (shallow crossings among them), with what the complete search returned.
                let stations = profiles_overlap(&pa,&pb,tolerance);
                if coincide || stations {
                    let full = crate::certified_planar::intersections(&pa,&pb,tolerance);
                    eprintln!("CERTIFIED_PROFILE_OVERLAP_DECLINE coincide={coincide} stations={stations} full={:?} disagree={} applied={}",
                        full.as_ref().map(Vec::len), coincide && full.is_some(), decline && coincide);
                }
            }
            if decline && coincide { return None; }
        }
        crate::certified_planar::intersections(&pa,&pb,tolerance)?
    } else { match crate::curve_curve_intersection::intersect_curves_exact_only(&pa,&pb,tolerance) {
        Some(hits) => {
            if hits.iter().any(|h|h.tangential) { return None; }
            hits
        }
        None if spline_crossings_enabled() => {
            let mut hits = crate::curve_curve_intersection::intersect_curves(&pa,&pb,tolerance).ok()?;
            hits.sort_by(|x,y| x.s.total_cmp(&y.s));
            // The general search marks a crossing under a milliradian as
            // tangential: profiles a hair apart, one moved or turned slightly
            // off the other, cross at such angles. A shallow hit counts only
            // when the profiles read as crossing there: midway between it and
            // each neighbour, b lies clear of a by ten tolerances, on
            // alternating sides. One reading per stretch does not exclude a
            // close pair of crossings the search merged inside a stretch;
            // this route stays behind its switch until that is bounded.
            if hits.iter().any(|h|h.tangential) && !crossings_alternate(&pa,&pb,axis,&hits,tolerance) { return None; }
            hits
        }
        None => return None,
    }};
    if hits.is_empty() { return None; }
    let mut curves = Vec::new();
    for hit in hits {
        let p = a.profile.evaluate(hit.s).ok()?;
        let q = b.profile.evaluate(hit.t).ok()?;
        let relative = q.sub(p);
        let residual = norm(relative.sub(axis.scale(relative.dot(axis))));
        if !residual.is_finite() || residual+drift_a+drift_b>tolerance { return None; }
        let a_end = a.direction.dot(axis)*(a.sweep_domain[1]-a.sweep_domain[0]);
        let b_start = relative.dot(axis);
        let b_end = b_start+b.direction.dot(axis)*(b.sweep_domain[1]-b.sweep_domain[0]);
        let low = 0.0_f64.max(b_start.min(b_end));
        let high = a_end.min(b_start.max(b_end));
        if high < low-tolerance { continue; }
        if high-low <= tolerance { return None; }
        curves.push(crate::make_line(p.add(axis.scale(low)),p.add(axis.scale(high))).ok()?);
    }
    Some(curves)
}

/// OVERLAP DECLINE (`BREP_CERTIFIED_PROFILE_OVERLAP_DECLINE`, default off;
/// `BREP_CERTIFIED_PROFILE_OVERLAP_DECLINE_CHECK=1` prints, for every pair the
/// proof declines and every pair the old station test reads as overlapping,
/// what the complete search returned, and keeps the answer the decline switch
/// selects). Two projected profiles that are one curve are a shared piece,
/// which the certified search declines ("`None` includes positive-dimensional
/// overlaps"), but only after following the noise crossings to its depth
/// limit: two copies of one spiral on brep-bench's box screwed inside a rod took
/// 5 000 to 36 500 boxes, twice (base and local frame), 1.5 s of its 2.6 s.
/// The decline needs [`profiles_coincide`], a proof over the whole profile.
/// The first version read four stations within tolerance and parallel as an
/// overlap; a promotion census found two profiles crossing at a 1e-6 slope
/// (tolerance 1e-7) that run so over four stations, and face_merge's
/// coextrusion guard, which takes `None` as no certified crossing, then merged
/// two crossing faces
/// (`face_merge::certified_coextrusion_tests::shallow_crossings_are_not_one_extrusion_carrier`).
/// Check mode counts a pair the proof declines while the full search certified
/// crossings as `disagree=true`.
fn overlap_decline_enabled() -> bool {
    crate::switch!("BREP_CERTIFIED_PROFILE_OVERLAP_DECLINE", false)
}

fn overlap_decline_check() -> bool {
    crate::switch!("BREP_CERTIFIED_PROFILE_OVERLAP_DECLINE_CHECK", false)
}

/// Whether `a` and `b` are proved one curve to within `tolerance`/1000 over
/// their whole domains: the same degree, knots and weights, every weight
/// positive, and each pair of control points at most `tolerance`/1000 apart.
/// Then `a(s) - b(s)` is a convex combination of the control point differences
/// (the basis functions times the shared weights, over their positive sum), so
/// its length is at most the largest of them for every `s`. A crossing between
/// two such profiles moves less than `tolerance`/1000 off the other, and the
/// real copies (fitted twice from one spiral) differ by 1e-12 or less, while
/// distinct profiles in the bench corpus differ by 0.1 or more.
pub(super) fn profiles_coincide(a: &NurbsCurve, b: &NurbsCurve, tolerance: f64) -> bool {
    let bound = tolerance * 1e-3;
    if !(bound > 0.0) || a.degree != b.degree || a.knots != b.knots || a.control_points.len() != b.control_points.len() {
        return false;
    }
    a.control_points.iter().zip(&b.control_points).all(|(p, q)| {
        if !(p.w > 0.0) || p.w != q.w { return false; }
        match (p.point(), q.point()) {
            (Ok(x), Ok(y)) => x.sub(y).length() <= bound,
            _ => false,
        }
    })
}

/// Whether four consecutive of 33 evenly spaced stations of `a` lie within
/// `tolerance` of `b` with tangents parallel to 1e-6. Not a proof (a shallow
/// crossing passes it); check mode reports the pairs it reads as overlapping.
pub(super) fn profiles_overlap(a: &NurbsCurve, b: &NurbsCurve, tolerance: f64) -> bool {
    const STATIONS: usize = 32;
    const RUN: usize = 4;
    let Ok([s0, s1]) = a.domain() else { return false };
    let mut run = 0usize;
    for i in 0..=STATIONS {
        let s = s0 + (s1 - s0) * (i as f64 / STATIONS as f64);
        let together = (|| -> Option<bool> {
            let (point, ta) = a.deriv1(s).ok()?;
            let foot = crate::projection::project_point_to_curve(b, point).ok()?;
            if !(foot.distance <= tolerance) { return Some(false); }
            let (_, tb) = b.deriv1(foot.u).ok()?;
            let (la, lb) = (ta.length(), tb.length());
            if !(la > 0.0 && lb > 0.0) { return Some(false); }
            Some(ta.cross(tb).length() <= 1e-6 * la * lb)
        })().unwrap_or(false);
        run = if together { run + 1 } else { 0 };
        if run >= RUN { return true; }
    }
    false
}

/// `BREP_EXTRUSION_SPLINE_CROSSINGS` (default off): parallel extrusions whose
/// profiles no closed-form lane covers (B-splines) take their crossings from
/// the general planar curve search, shallow ones certified by
/// [`crossings_alternate`].
fn spline_crossings_enabled() -> bool {
    crate::switch!("BREP_EXTRUSION_SPLINE_CROSSINGS", false)
}

/// Whether the projected profiles `a` and `b` (in the plane normal to `axis`)
/// lie on alternating sides of each other between consecutive hits (sorted
/// by `s`), each read at least ten tolerances clear. For closed profiles the
/// stretch from the last hit around to the first counts too. A reading that
/// fails to converge or comes out within the band declines.
fn crossings_alternate(a: &NurbsCurve, b: &NurbsCurve, axis: Vec3, hits: &[crate::curve_curve_intersection::CurveCurveIntersection], tolerance: f64) -> bool {
    let (Ok([s0, s1]), Ok([t0, t1])) = (a.domain(), b.domain()) else { return false };
    let closed = |c: &NurbsCurve, lo: f64, hi: f64| match (c.evaluate(lo), c.evaluate(hi)) {
        (Ok(p), Ok(q)) => p.sub(q).length() <= tolerance,
        _ => false,
    };
    let (a_closed, b_closed) = (closed(a, s0, s1), closed(b, t0, t1));
    // The signed side of a(s) from b, read at b's foot point near `t`.
    let side = |s: f64, mut t: f64| -> Option<f64> {
        let p = a.evaluate(s).ok()?;
        for _ in 0..32 {
            let (q, d) = b.deriv1(t).ok()?;
            let dd = d.dot(d);
            if !(dd > 0.0) { return None; }
            let step = p.sub(q).dot(d) / dd;
            t += step;
            if b_closed { t = t0 + (t - t0).rem_euclid(t1 - t0); } else { t = t.clamp(t0, t1); }
            if step.abs() <= 1e-15 * (t1 - t0) { break; }
        }
        let (q, d) = b.deriv1(t).ok()?;
        let gap = p.sub(q);
        // Off b's span end the foot is not a perpendicular one: decline.
        if gap.dot(d).abs() > 1e-6 * gap.length() * d.length() + tolerance * d.length() { return None; }
        Some(d.normalized().ok()?.cross(gap).dot(axis))
    };
    let mut pairs: Vec<(usize, usize)> = (1..hits.len()).map(|i| (i - 1, i)).collect();
    if a_closed && b_closed && hits.len() >= 2 { pairs.push((hits.len() - 1, 0)); }
    if a_closed != b_closed || pairs.is_empty() { return false; }
    let mut last: Option<f64> = None;
    for (i, j) in pairs {
        let (h, k) = (&hits[i], &hits[j]);
        let span_s = if k.s > h.s { k.s - h.s } else { k.s + (s1 - s0) - h.s };
        let mut span_t = k.t - h.t;
        if b_closed { span_t = (span_t - t0 + (t1 - t0) * 0.5).rem_euclid(t1 - t0) - (t1 - t0) * 0.5 + t0; }
        let wrap = |x: f64, lo: f64, hi: f64| if a_closed { lo + (x - lo).rem_euclid(hi - lo) } else { x };
        let Some(value) = side(wrap(h.s + 0.5 * span_s, s0, s1), wrap(h.t + 0.5 * span_t, t0, t1)) else { return false };
        if !(value.abs() > 10.0 * tolerance) { return false; }
        if let Some(previous) = last {
            if previous.signum() == value.signum() { return false; }
        }
        last = Some(value);
    }
    // Around a closed loop the sides alternate an even number of times.
    !(a_closed && hits.len() % 2 == 1)
}
