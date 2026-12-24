//! A tiny round may have moved the edge farther than the classifier's On
//! band, even if the ordinary wall attribution margin hides the move.

use crate::{
    BrepSolid, FaceRecord, NurbsCurve, PointClass, RevolutionFrame, SolidClassifier, Vec3,
};

pub(crate) fn enabled() -> bool {
    crate::switch!("BREP_FILLET_SMALL_WALL", true)
}

pub(super) fn proved(
    result: &BrepSolid,
    classifier: &SolidClassifier<'_>,
    stations: &[(Vec3, f64)],
    on_band: f64,
) -> bool {
    let Some(resolution) = crate::blend::source_resolution::get() else {
        return false;
    };
    let margin = resolution.max(2.0 * on_band);
    stations.iter().all(|&(point, clearance)| {
        clearance.is_finite()
            && clearance > margin
            && (super::station_clear_of_skin(result, point, on_band, margin)
                || super::station_clear_of_trimmed_skin(result, point, on_band, margin, true))
            && classifier
                .classify(point)
                .is_ok_and(|hit| hit.class != PointClass::On)
    })
}

pub(super) fn clear(face: &FaceRecord, point: Vec3, margin: f64) -> bool {
    use crate::AnalyticSurface;
    let bound = match face.surface.analytic() {
        Some(AnalyticSurface::RuledRevolution { frame, .. }) => {
            let Some((low, high)) = super::trimmed_axial_slab(face, frame) else {
                return false;
            };
            let z = point.sub(frame.origin).dot(frame.axis);
            (low - z).max(z - high)
        }
        Some(AnalyticSurface::Revolution {
            frame, generatrix, ..
        }) => {
            let Some(distance) = meridian_bound(frame, generatrix, point) else {
                return false;
            };
            distance
        }
        _ => return false,
    };
    bound.is_finite() && bound > margin
}

// For either sign, (rho ± z)/sqrt(2) is convex, rotation invariant and
// 1-Lipschitz. Its maximum on a positive-weight rational Bezier arc is
// bounded by its largest value on the control polygon. Split once at the
// midpoint so the tangent intersection at the old sharp corner drops out.
fn meridian_bound(frame: &RevolutionFrame, curve: &NurbsCurve, point: Vec3) -> Option<f64> {
    let &[a, b, c] = curve.control_points.as_slice() else {
        return None;
    };
    let &[u0, u1, u2, v0, v1, v2] = curve.knots.as_slice() else {
        return None;
    };
    if curve.degree != 2
        || !(u0 == u1 && u1 == u2 && u2 < v0 && v0 == v1 && v1 == v2)
        || ![a, b, c].iter().all(|p| p.w.is_finite() && p.w > 0.)
    {
        return None;
    }
    let ab = a.add(b).scale(0.5);
    let bc = b.add(c).scale(0.5);
    let middle = ab.add(bc).scale(0.5);
    let coords = |p: Vec3| {
        let q = p.sub(frame.origin);
        let z = q.dot(frame.axis);
        (q.sub(frame.axis.scale(z)).length(), z)
    };
    let (rho, z) = coords(point);
    let mut above = f64::INFINITY;
    let mut below = f64::INFINITY;
    for control in [a, ab, middle, bc, c] {
        let (r, h) = coords(control.point().ok()?);
        if !r.is_finite() || !h.is_finite() {
            return None;
        }
        above = above.min((rho - r) + (z - h));
        below = below.min((rho - r) - (z - h));
    }
    Some(above.max(below).max(0.) * std::f64::consts::FRAC_1_SQRT_2)
}

