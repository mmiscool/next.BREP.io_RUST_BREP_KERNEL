//! Optional acceptance gate for STEP edge reconciliation. A projection can
//! propose a fit, but a missed local foot cannot prove the authored edge worse.

use super::*;
use brep_geometry::certified_planar::line_surface::PreparedLineSurface;

const SEATED_MM: f64 = 1e-6;
const IMPROVEMENT: f64 = 10.0;

impl SolidBuilder<'_> {
    pub(super) fn replacement_fits_both_carriers(
        &self,
        faces: &[PendingFace],
        face: &PendingFace,
        edge: &EdgeRecord,
        replacement: &NurbsCurve,
        shared_row: bool,
    ) -> bool {
        let Some(&source) = self.edge_ref_of_edge.get(&edge.id) else {
            return false;
        };
        // A seam piece may cover only part of the authored edge. Measuring
        // its candidate against the uncut source could credit the wrong span.
        if self.edge_of_ref.get(&source) != Some(&edge.id) {
            return false;
        }
        let mut neighbours = faces.iter().filter(|other| {
            !std::ptr::eq(*other, face)
                && other
                    .bounds
                    .iter()
                    .any(|(loop_edges, _)| loop_edges.iter().any(|&(id, _)| id == edge.id))
        });
        let Some(neighbour) = neighbours.next() else {
            return false;
        };
        if neighbours.next().is_some() {
            return false;
        }
        let Ok(written) = self.written_reconciled_edge(source) else {
            return false;
        };
        proves_improvement(
            &written,
            replacement,
            &face.surface,
            &neighbour.surface,
            shared_row,
        )
    }
}

fn proves_improvement(
    written: &NurbsCurve,
    candidate: &NurbsCurve,
    first: &NurbsSurface,
    second: &NurbsSurface,
    shared_row: bool,
) -> bool {
    let first_bound = if shared_row && exact_end_row(first, candidate) {
        Some(0.0)
    } else {
        affine_fit_bound(first, candidate)
    };
    let (Some(first_bound), Some(second_bound)) =
        (first_bound, affine_fit_bound(second, candidate))
    else {
        return false;
    };
    // Both carriers must be seated. Consequently an edge that already sat
    // on either carrier cannot move outside the seating tolerance there.
    if first_bound.max(second_bound) > SEATED_MM {
        return false;
    }
    let radius = IMPROVEMENT * SEATED_MM;
    [first, second].into_iter().any(|surface| {
        PreparedLineSurface::new(surface)
            .is_some_and(|hulls| hulls.clears_curve_sample_box(written, radius))
    })
}

/// Upper bound over a whole candidate, including between projection stations.
/// For each pole, a genuine surface evaluation supplies a nearby point. The
/// four carrier controls differ from a parallelogram by their bilinear twist
/// and weight variation. Convex combinations of points in that parallelogram
/// stay inside it. Map back to the carrier with the same error allowance.
fn affine_fit_bound(surface: &NurbsSurface, curve: &NurbsCurve) -> Option<f64> {
    if !surface.is_affine().ok()? {
        return None;
    }
    let net = &surface.control_points;
    let poles = [net[0][0], net[1][0], net[0][1], net[1][1]];
    let [a, b, c, d] = [
        poles[0].point().ok()?,
        poles[1].point().ok()?,
        poles[2].point().ok()?,
        poles[3].point().ok()?,
    ];
    let extent = [b, c, d]
        .into_iter()
        .map(|p: Vec3| p.sub(a).length())
        .fold(0.0_f64, f64::max);
    let variation = poles
        .into_iter()
        .map(|p| (p.w / poles[0].w - 1.0).abs())
        .fold(0.0_f64, f64::max);
    if poles.iter().any(|p| !(p.w.is_finite() && p.w > 0.0)) || variation >= 0.5 {
        return None;
    }
    let twist = d.sub(b).sub(c.sub(a)).length();
    let error = twist + 2.0 * extent * variation / (1.0 - variation);
    let [u0, u1] = surface.domain_u().ok()?;
    let [v0, v1] = surface.domain_v().ok()?;
    let mut bound = 0.0_f64;
    let mut world = a.length() + 2.0 * extent;
    for pole in &curve.control_points {
        if !(pole.w.is_finite() && pole.w > 0.0) {
            return None;
        }
        let point = pole.point().ok()?;
        world = world.max(point.length());
        let foot = crate::project_point_to_surface(surface, point).ok()?;
        if !(u0..=u1).contains(&foot.u) || !(v0..=v1).contains(&foot.v) {
            return None;
        }
        let onto = surface.evaluate(foot.u, foot.v).ok()?;
        bound = bound.max(onto.sub(point).length());
    }
    let bound = bound + 2.0 * error + evaluation_pad(curve, world);
    bound.is_finite().then_some(bound)
}

fn evaluation_pad(curve: &NurbsCurve, reach: f64) -> f64 {
    let mut low = f64::INFINITY;
    let mut high = 0.0_f64;
    let mut world = reach;
    for pole in &curve.control_points {
        let Ok(point) = pole.point() else {
            return f64::INFINITY;
        };
        low = low.min(pole.w);
        high = high.max(pole.w);
        world = world.max(point.length());
    }
    // Account for the rational evaluation conditioning and the number of
    // additions/products per basis evaluation. Decline extreme scales.
    512.0 * f64::EPSILON * (1.0 + world) * (high / low) * (1.0 + curve.degree as f64).powi(2)
}

fn exact_end_row(surface: &NurbsSurface, candidate: &NurbsCurve) -> bool {
    // shared_row establishes that the wall is a clamped two-row surface.
    // Require exact correspondence as well, including the reversal's knots.
    let across_v = surface.degree_v == 1 && surface.control_points[0].len() == 2;
    let (Ok([a, b]), true) = (
        if across_v {
            surface.domain_v()
        } else {
            surface.domain_u()
        },
        surface
            .control_points
            .iter()
            .flatten()
            .all(|p| p.w.is_finite() && p.w > 0.0),
    ) else {
        return false;
    };
    [a, b].into_iter().any(|end| {
        let row = if across_v {
            surface.iso_curve_v(end)
        } else {
            surface.iso_curve_u(end)
        };
        row.is_ok_and(|row| {
            if candidate.degree != row.degree || candidate.knots.len() != row.knots.len() {
                return false;
            }
            let same_pole =
                |a: &crate::Vec4, b: &crate::Vec4| [a.x, a.y, a.z, a.w] == [b.x, b.y, b.z, b.w];
            if candidate.knots == row.knots
                && candidate
                    .control_points
                    .iter()
                    .zip(&row.control_points)
                    .all(|(a, b)| same_pole(a, b))
            {
                return true;
            }
            let sum = exact_sum(row.knots[0], row.knots[row.knots.len() - 1]);
            candidate
                .control_points
                .iter()
                .zip(row.control_points.iter().rev())
                .all(|(a, b)| same_pole(a, b))
                && candidate
                    .knots
                    .iter()
                    .zip(row.knots.iter().rev())
                    .all(|(&u, &v)| exact_sum(u, v) == sum)
        })
    })
}

/// Error-free sum of finite knots, including the rounded-away residual.
fn exact_sum(a: f64, b: f64) -> (f64, f64) {
    let sum = a + b;
    let back = sum - a;
    (sum, (a - (sum - back)) + (b - back))
}

