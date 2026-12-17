//! A trim at a tangent end can advance the vertex by less than model
//! tolerance while the lifted trim parameter still denotes its old knot.
//! Keep the original pcurve only when the discarded portion is negligible
//! both in parameter space and on the incident face.
use super::*;
use crate::AnalyticSurface;

pub(super) fn coincident(
    edges: &[EdgeRecord],
    edge_id: u64,
    old_vertex: u64,
    surface: &NurbsSurface,
    curve: &NurbsCurve,
    target: Vec3,
    cut: f64,
    keep_upper: bool,
) -> Option<()> {
    let [a, b] = curve.domain().ok()?;
    let end = if keep_upper { a } else { b };
    if !(a <= cut && cut <= b && b - a > 2.0 * crate::KNOT_IDENTITY_TOL
        && (cut - end).abs() <= crate::KNOT_IDENTITY_TOL)
    {
        return None;
    }
    let line = edges.iter().find(|edge| edge.id == edge_id)?;
    if line.curve.degree != 1 || line.curve.control_points.len() != 2 || line.degenerate {
        return None;
    }
    let old = if line.start_vertex_id == old_vertex {
        line.t0
    } else if line.end_vertex_id == old_vertex {
        line.t1
    } else {
        return None;
    };
    let tol = crate::KernelTolerances::default().model;
    if line.curve.evaluate(old).ok()?.sub(target).length() > tol {
        return None;
    }
    let uv = curve.evaluate(end).ok()?;
    match surface.analytic()? {
        AnalyticSurface::Plane { .. } if curve.degree == 1 && curve.control_points.len() == 2 => {}
        AnalyticSurface::RuledRevolution { rho0, rho1, .. } if rho0 == rho1 => {
            // A cylinder's v coordinate runs along its straight ruling.
            // Positive weights and ordered controls keep the entire trim
            // on that ruling and prevent a return along the cut interval.
            let sign = (curve.evaluate(b).ok()?.y - curve.evaluate(a).ok()?.y).signum();
            let mut prior = sign * curve.evaluate(a).ok()?.y;
            for control in &curve.control_points {
                let q = control.point().ok()?;
                if (q.x - uv.x).abs() > 1e-12 || sign * q.y < prior - 1e-12 {
                    return None;
                }
                prior = sign * q.y;
            }
        }
        _ => return None,
    }
    for q in [uv, curve.evaluate(cut).ok()?] {
        if surface.evaluate(q.x, q.y).ok()?.sub(target).length() > tol {
            return None;
        }
    }
    if crate::debug_flag!("BREP_DEBUG_TRIM_ENDPOINT") {
        eprintln!("trim endpoint: edge {edge_id} target {target:?}");
    }
    Some(())
}
