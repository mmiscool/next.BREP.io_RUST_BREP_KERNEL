//! Splitting a fitted periodic row at the seam can leave a tiny span
//! between the cut and an averaged interpolation knot. Position roundoff
//! then dominates second derivatives across that span. Try removing the
//! adjacent simple knot and certify the whole wall by reinsertion.
use crate::{NurbsSurface, Vec3, Vec4};

pub(super) fn simplify(surface: &NurbsSurface) -> Option<NurbsSurface> {
    [false, true]
        .into_iter()
        .find_map(|end| remove(surface, end))
}

fn remove(s: &NurbsSurface, end: bool) -> Option<NurbsSurface> {
    let n = s.control_points.len();
    if s.degree_u != 3 || n < 5 || s.knots_u.len() != n + 4 {
        return None;
    }
    let knot = |i: usize| if end { n + 3 - i } else { i };
    let row = |i: usize| if end { n - 1 - i } else { i };
    let start = s.knots_u[knot(3)];
    let span = |i| (s.knots_u[knot(i)] - start).abs();
    let h = span(4);
    // Require a clamped end and at least four orders of magnitude
    // between consecutive spans. A repeated interior knot is ineligible.
    if !(h > 0.0 && h < 1e-4 * (span(5) - h) && span(0) == 0.0) {
        return None;
    }
    let a = [h / span(5), h / span(6), h / span(7)];
    if !a.iter().all(|x| *x > 0.0 && *x < 1e-4) {
        return None;
    }
    let mut net = s.control_points.clone();
    let mut dx = 0.0_f64;
    let mut dw = 0.0_f64;
    for col in 0..net[0].len() {
        let p = |i| s.control_points[row(i)][col];
        // P_i = (1-a_i) Q_{i-1} + a_i Q_i. Work from the interior
        // towards the seam so we never divide by the tiny coefficient.
        let undo = |v: Vec4, next: Vec4, t: f64| v.add(next.scale(-t)).scale(1.0 / (1.0 - t));
        let q2 = undo(p(3), p(4), a[2]);
        let q1 = undo(p(2), q2, a[1]);
        let q = [p(0), q1, q2, p(4)];
        for i in 0..3 {
            let back = q[i].scale(1.0 - a[i]).add(q[i + 1].scale(a[i]));
            let d = back.add(p(i + 1).scale(-1.0));
            let err = Vec3::new(d.x, d.y, d.z).length();
            if !(err.is_finite() && d.w.is_finite()) {
                return None;
            }
            dx = dx.max(err);
            dw = dw.max(d.w.abs());
        }
        net[row(1)][col] = q1;
        net[row(2)][col] = q2;
    }
    net.remove(row(3));
    let mut knots = s.knots_u.clone();
    knots.remove(knot(4));

    // On the common basis write P = X/W and P' = X'/W'. Then
    // |P'-P| <= (|X'-X| + |P| |W'-W|) / W'. The basis functions are
    // nonnegative and sum to one. Only the three reinserted rows differ.
    // Min/max over both positive nets also bound their convex insertions.
    let anchor = s.control_points[0][0].point().ok()?;
    let (mut radius, mut extent, mut lo, mut hi) = (0.0_f64, 0.0_f64, f64::INFINITY, 0.0_f64);
    for c in s.control_points.iter().chain(&net).flatten() {
        let p = c.point().ok()?;
        let r = p.length();
        if !(c.w > 0.0 && c.w.is_finite() && r.is_finite()) {
            return None;
        }
        radius = radius.max(r);
        extent = extent.max(p.sub(anchor).length());
        lo = lo.min(c.w);
        hi = hi.max(c.w);
    }
    // Allow for the span ratios, reinsertion and comparison in f64.
    let bound = (dx + radius * dw + 64.0 * f64::EPSILON * radius * hi) / lo;
    let budget = (1e-10 * extent).min(0.01 * crate::pcurve::PCURVE_REFINEMENT_TOLERANCE);
    if !(extent.is_finite() && budget > 0.0 && bound <= budget) {
        return None;
    }
    let reduced = NurbsSurface::new(3, s.degree_v, knots, s.knots_v.clone(), net).ok()?;
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("blend seam knot removed end={end} span={h:e} bound={bound:e}");
    }
    Some(reduced)
}

