//! A linear radius ramp on a circle has linear abscissa in angle,
//! but the edge parameter of a rational arc is not linear in angle.
//! A second, coarser polygon of the arc-length table introduces small
//! slope jumps, which can grow when the contact rows are interpolated.
use super::*;

pub(super) fn build(
    solid: &BrepSolid,
    point: Vec3,
    edge_names: Option<&[String]>,
    link: &ChainLink,
    law: &crate::law::RadiusLaw,
    name: Option<&str>,
    entry: &str,
) -> Option<BrepSolid> {
    let (a, b) = law.linear_ends()?;
    if !(a > 0.0 && b > 0.0 && (a - b).abs() > 1e-12 * (1.0 + a.max(b))) {
        return None;
    }
    let id = resolve_edge_by_point(solid, point).ok()?;
    let edge = solid.edges.iter().find(|e| e.id == id)?;
    if edge.start_vertex_id == edge.end_vertex_id || edge.curve.degree != 2 {
        return None;
    }
    let band = 1e-10 * link.length;
    let circle = crate::analytic_surface::recognize_circle(&edge.curve, edge.t0, edge.t1, band)?;
    if !(link.length < std::f64::consts::TAU * circle.radius
        && edge.curve.evaluate(edge.t0).ok()?.sub(edge.curve.evaluate(edge.t1).ok()?).length() > band) {
        return None;
    }
    // A lone edge runs from t0 to t1. Use every available chord,
    // keeping the original abscissa and both specified end radii.
    let stops: Vec<_> = link.arc.iter().map(|&(t, length)| {
        (t, law.radius_at_fraction(length / link.length))
    }).collect();
    let body = fillet_edges_variable_impl(solid, &[point], edge_names, &[stops], false, name, entry, false).ok()?;
    if !body.validate().is_empty() {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_ARC_LAW") {
        eprintln!("arc law: radius {} from {} to {} length {}", circle.radius, a, b, link.length);
    }
    Some(body)
}
