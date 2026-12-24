//! A short trimmed wall can occupy a tiny part of a long tool surface.
//! The offset already extended the two trim ends by the requested padding.
//! Reopening the unused tool domain extends those pads a second time and
//! makes the imprint registry measure the tool instead of the workpiece.
use super::*;

pub(super) struct Band {
    normal: Vec3,
    origin: Vec3,
    pub(super) gap: f64,
}

/// Restrict a translational surface in V. Keep the original knot domain
/// for the new full-domain rectangle. Linear interpolation in homogeneous
/// coordinates is the exact affine change of parameter, with no fitting.
pub(super) fn restrict(
    faces: &[&FaceRecord],
    source: &FaceRecord,
    padded: &FaceRecord,
    scale: f64,
    distance: f64,
) -> Option<(crate::NurbsSurface, Band)> {
    let s = &padded.surface;
    let [v0, v1] = s.domain_v().ok()?;
    if s.degree_v != 1 || s.knots_v.as_slice() != [v0, v0, v1, v1] || !(v1 > v0) {
        return None;
    }
    let [a, b] = s.control_points.first()?.as_slice() else {
        return None;
    };
    let travel = b.point().ok()?.sub(a.point().ok()?);
    let length = travel.length();
    if !(length.is_finite() && length > 0.) {
        return None;
    }
    let axis = travel.normalized().ok()?;
    let roundoff = 64. * f64::EPSILON * length;
    let mut low = v1;
    let mut high = v0;
    // Positive weights put every trim inside the control range.
    for c in padded.loops.iter().flat_map(|ring| &ring.coedges) {
        for p in &c.pcurve.control_points {
            let v = p.y / p.w;
            if !(p.w.is_finite() && p.w > 0. && v0 <= v && v <= v1) {
                return None;
            }
            low = low.min(v);
            high = high.max(v);
        }
    }
    let lo = (low - v0) / (v1 - v0);
    let hi = (high - v0) / (v1 - v0);
    if !(lo < hi) {
        return None;
    }
    // Both neighbours must translate by the same vector. Their spacing
    // therefore survives the offset, even if the old seed is now outside.
    let mut ends = Vec::new();
    // A ring may be split into arcs sharing the same end face.
    let mut seen = HashSet::default();
    for c in source.loops.iter().flat_map(|ring| &ring.coedges) {
        let Some((mate, _)) = junction_mate(faces, source, c.edge_id) else {
            continue;
        };
        if !seen.insert(mate.id) {
            continue;
        }
        let m = &mate.surface;
        if !m.is_affine().ok()? {
            return None;
        }
        let u = m.domain_u().ok()?[0];
        let v = m.domain_v().ok()?[0];
        let n = face_normal(mate, u, v).ok()?;
        if !(n.cross(axis).length() * scale <= 1e-7) {
            return None;
        }
        ends.push((m.evaluate(u, v).ok()?.sub(n.scale(distance)), n));
    }
    let &[(a, normal), (b, other)] = ends.as_slice() else {
        return None;
    };
    let gap = b.sub(a).dot(normal);
    if !(normal.dot(other) > 0. && gap.is_finite() && gap.abs() > 4. * roundoff.max(1e-7)) {
        return None;
    }
    // Leave a tool of ordinary size alone when neither the registry
    // nor the assembly weld can span the end planes.
    if length <= scale && gap.abs() > 2e-3f64.max(scale * 5e-5) {
        return None;
    }
    // For a minute trim, domain_end_moves pads the *domain* instead
    // of sliding the trim to the requested positions. Include the two
    // original rim planes too. Never discard a real section of the offset.
    let base = s.control_points.first()?.first()?.point().ok()?;
    let along = normal.dot(travel);
    let ta = (a.sub(base).dot(normal) + distance) / along;
    let tb = (b.sub(base).dot(normal) + distance) / along;
    let lo = lo.min(ta.min(tb));
    let hi = hi.max(ta.max(tb));
    let margin = roundoff.max(1e-7);
    if !(lo >= 0. && hi <= 1. && hi - lo < 1. && (hi - lo) * length <= scale) {
        return None;
    }
    for p in [a, b] {
        let t = p.sub(base).dot(normal) / along;
        if !((t - lo) * length > margin && (hi - t) * length > margin) {
            return None;
        }
    }
    let mut net = Vec::with_capacity(s.control_points.len());
    for row in &s.control_points {
        let [a, b] = row.as_slice() else { return None };
        if !(a.point().ok()?.sub(base).dot(normal).abs() <= margin
            && a.w > 0.
            && a.w.is_finite()
            && a.w == b.w
            && b.point().ok()?.sub(a.point().ok()?).sub(travel).length() <= roundoff)
        {
            return None;
        }
        let at = |t: f64| a.scale(1. - t).add(b.scale(t));
        net.push(vec![at(lo), at(hi)]);
    }

    let surface =
        crate::NurbsSurface::new(s.degree_u, 1, s.knots_u.clone(), s.knots_v.clone(), net).ok()?;
    let band = Band {
        normal,
        origin: if gap > 0. { a } else { b },
        gap: gap.abs(),
    };
    Some((surface, band))
}

impl Band {
    // A closed section on each translated plane and two seam uses leave
    // exactly one strip without an artificial end. Bound its clear width
    // by the projected control hulls, independently of its test point.
    pub(super) fn spacing(
        &self,
        f: &FaceFragmentRecord,
        imprint: &ImprintResultRecord,
    ) -> Option<f64> {
        let [ring] = f.loops.as_slice() else {
            return None;
        };
        if ring.coedges.len() != 4 {
            return None;
        }
        let mut intervals = Vec::new();
        for co in &ring.coedges {
            let id = match co.source {
                FragmentEdgeSource::Imprint { piece_id } => piece_id,
                FragmentEdgeSource::Derived { .. } => continue,
                _ => return None,
            };
            let piece = imprint.pieces.iter().find(|p| p.id == id)?;
            if piece.start_vertex_id != piece.end_vertex_id {
                return None;
            }
            let mut low = f64::INFINITY;
            let mut high = f64::NEG_INFINITY;
            for p in &piece.curve.control_points {
                let h = p.point().ok()?.sub(self.origin).dot(self.normal);
                if !(p.w > 0. && p.w.is_finite() && h.is_finite()) {
                    return None;
                }
                low = low.min(h);
                high = high.max(h);
            }
            intervals.push((low, high));
        }
        let [a, b] = intervals.as_slice() else {
            return None;
        };
        let (bottom, top) = if a.0 < b.0 { (a, b) } else { (b, a) };
        let width = top.0 - bottom.1;
        (bottom.0.abs().max(bottom.1.abs()) <= 1e-7
            && (top.0 - self.gap).abs().max((top.1 - self.gap).abs()) <= 1e-7
            && width > 0.)
            .then_some(width)
    }
}

/// Certify a closed four-quarter circle. Recognition alone only samples it.
/// With double interior knots each triple is a rational quadratic Bezier.
/// Compare with the exact tangent intersection and weights of each quarter.
pub(super) fn circle(curve: &crate::NurbsCurve, tol: f64) -> Option<crate::RecognizedCircle> {
    let k = &curve.knots;
    if curve.degree != 2 || curve.control_points.len() != 9 || k.len() != 12
        || !(k[0] == k[1] && k[1] == k[2] && k[2] < k[3] && k[3] == k[4]
            && k[4] < k[5] && k[5] == k[6] && k[6] < k[7] && k[7] == k[8]
            && k[8] < k[9] && k[9] == k[10] && k[10] == k[11])
    {
        return None;
    }
    let c = crate::recognize_circle(curve, k[2], k[9], tol)?;
    if !(c.radius > tol && 64. * f64::EPSILON * c.radius <= tol) {
        return None;
    }
    let x = curve.control_points[0].point().ok()?.sub(c.centre).normalized().ok()?;
    let y = c.axis.cross(x);
    let axes = [x, y, x.scale(-1.), y.scale(-1.), x];
    for (i, p) in curve.control_points.iter().enumerate() {
        let mut v = axes[i / 2];
        let weight = if i % 2 == 1 {
            v = v.add(axes[i / 2 + 1]);
            std::f64::consts::FRAC_1_SQRT_2
        } else {
            1.
        };
        let error = p.point().ok()?.sub(c.centre.add(v.scale(c.radius))).length();
        if !((p.w - weight).abs() <= 8. * f64::EPSILON && error <= tol) {
            return None;
        }
    }
    Some(c)
}

/// The shortest edge of an annulus is a full circumference. Its width
/// is the distance between the two rings, which edge length cannot see.
/// Apply rules A.1, A.2 and C to the existing section-spacing weld limit.
pub(super) fn radial_weld(
    source: &BrepSolid,
    selected: &[FaceFragmentRecord],
    imprint: &ImprintResultRecord,
    weld: f64,
) -> Option<f64> {
    let mut annuli = selected.iter().filter(|f| {
        f.loops.len() == 2 && f.loops.iter().all(|l| l.coedges.len() == 1)
            && f.surface.is_affine() == Ok(true)
    }).peekable();
    annuli.peek()?;
    let r = crate::Resolution::of(&[source])?.r;
    let tol = 0.01 * r;
    let mut limit = weld;
    for f in annuli {
        let ring = |i: usize| {
            let FragmentEdgeSource::Imprint { piece_id } = f.loops[i].coedges[0].source else {
                return None;
            };
            let p = imprint.pieces.iter().find(|p| p.id == piece_id)?;
            if p.start_vertex_id != p.end_vertex_id || p.curve.domain().ok()? != [p.t0, p.t1] {
                return None;
            }
            circle(&p.curve, tol)
        };
        let (Some(a), Some(b)) = (ring(0), ring(1)) else { continue };
        // Positive weights give a convex bound of tol for the controls.
        // The relative weight perturbation contributes at most another
        // tol on each ring. Allow the centre discrepancy and roundoff too.
        let gap = (a.radius - b.radius).abs() - 6. * tol;
        if gap > 0. && gap <= weld && a.centre.sub(b.centre).length() <= tol
            && a.axis.cross(b.axis).length() * a.radius.max(b.radius) <= tol
        {
            limit = limit.min(r).min(0.25 * gap);
        }
    }
    (limit < weld).then_some(limit)
}

