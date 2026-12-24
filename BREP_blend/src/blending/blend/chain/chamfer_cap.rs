//! A closed loft or sweep may be split into two wall patches. Even
//! when a section starts on one patch its chord can end on the other.
//! Continue the chart with the actual neighbour for the station solve.
//! The surgery still splits at the shared edges of the original solid.
use super::*;

#[path = "chamfer_cap_trims.rs"]
mod trims;

// Two clamped spans meeting at a control row need just one copy of
// that row and a knot of multiplicity degree. Translate the neighbour
// before and after the original domain, leaving the original UVs intact.
fn surround<T: Clone>(
    degree: usize,
    knots: &[f64],
    rows: &[T],
    other_knots: &[f64],
    other: &[T],
    same: impl Fn(&T, &T) -> bool,
) -> Option<(Vec<f64>, Vec<T>)> {
    let ends = |k: &[f64]| {
        let (a, b) = (*k.first()?, *k.last()?);
        (degree > 0 && k.len() >= 2 * (degree + 1) && a < b && k[degree] == a && k[k.len() - degree - 1] == b).then_some((a, b))
    };
    let (a, b) = ends(knots)?;
    let (c, d) = ends(other_knots)?;
    if !same(rows.first()?, other.last()?) || !same(rows.last()?, other.first()?) {
        return None;
    }
    let mut joined: Vec<_> = other_knots[..other_knots.len() - degree - 1].iter().map(|s| a + (s - d)).collect();
    joined.extend_from_slice(&knots[1..knots.len() - 1]);
    joined.extend(other_knots[degree + 1..].iter().map(|s| b + (s - c)));
    let mut controls = other[..other.len() - 1].to_vec();
    controls.extend_from_slice(rows);
    controls.extend_from_slice(&other[1..]);
    Some((joined, controls))
}

fn same_pole(p: &Vec4, q: &Vec4) -> bool {
    let error = (p.x - q.x).abs() + (p.y - q.y).abs() + (p.z - q.z).abs() + (p.w - q.w).abs();
    error <= 1e-12 * p.w.abs()
}

fn padded(face: &FaceRecord, other: &FaceRecord) -> Option<FaceRecord> {
    let (a, b) = (&face.surface, &other.surface);
    if a.degree_u != b.degree_u || a.degree_v != b.degree_v || a.knots_v != b.knots_v {
        return None;
    }
    let (knots, rows) = surround(
        a.degree_u, &a.knots_u, &a.control_points, &b.knots_u, &b.control_points,
        |p, q| p.len() == q.len() && p.iter().zip(q).all(|(x, y)| same_pole(x, y)),
    )?;
    let mut result = face.clone();
    result.surface = NurbsSurface::new(a.degree_u, a.degree_v, knots, a.knots_v.clone(), rows).ok()?;
    Some(result)
}

// The march also needs the actual spine beyond each endpoint. A tangent
// extrapolation there can miss both wall patches by more than the setback.
fn padded_edge(edge: &EdgeRecord, other: &EdgeRecord) -> Option<EdgeRecord> {
    let (a, b) = (&edge.curve, &other.curve);
    if a.degree != b.degree || edge.end_vertex_id != other.start_vertex_id || edge.start_vertex_id != other.end_vertex_id
        || a.domain().ok()? != [edge.t0, edge.t1] || b.domain().ok()? != [other.t0, other.t1] {
        return None;
    }
    let (knots, controls) = surround(a.degree, &a.knots, &a.control_points, &b.knots, &b.control_points, same_pole)?;
    let mut result = edge.clone();
    result.curve = NurbsCurve::new(a.degree, knots, controls).ok()?;
    Some(result)
}

pub(super) fn try_cap(
    solid: &BrepSolid,
    segments: &[ChainSegment<'_>],
    radius: f64,
    name: Option<&str>,
    bar: f64,
) -> Option<BrepSolid> {
    if !matches!(crate::blend::setback::active(), Some(crate::blend::setback::SetbackLaw::Distances { .. }))
        || crate::blend::setback::sides().is_none()
    {
        return None;
    }
    let [a, b] = segments else { return None };
    let cap = (0..2).find(|&i| a.mate(i).face.id == b.mate(i).face.id
        && matches!(a.mate(i).face.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })))?;
    let (f, g) = (a.mate(1 - cap).face, b.mate(1 - cap).face);
    if f.id == g.id {
        return None;
    }
    let trial = [padded(f, g)?, padded(g, f)?];
    let edges = [padded_edge(a.edge, b.edge)?, padded_edge(b.edge, a.edge)?];
    let mut charts = Vec::new();
    for ((segment, wall), edge) in segments.iter().zip(&trial).zip(&edges) {
        let mate = |i| {
            let original = segment.mate(i);
            BlendMate {
                face: if i == cap { original.face } else { wall },
                coedge: original.coedge,
                loop_index: original.loop_index,
                rho: original.rho,
            }
        };
        charts.push(ChainSegment { edge, forward: segment.forward, first: mate(0), second: mate(1) });
    }
    let mut budget = ChainBudget::uniform(CHAIN_PER_SEGMENT, charts.len());
    let _scope = dense_contact_scope();
    loop {
        let result = build_closed_smooth_chain(solid, &charts, radius, true, name, &budget, FoldPolicy::Refuse, bar);
        match result.ok()? {
            Rung::Built(body) => {
                if !body.validate().is_empty() {
                    return None;
                }
                if crate::debug_flag!("BREP_DEBUG_CHAMFER_CAP") {
                    eprintln!("chamfer cap: continued across faces {} and {}", f.id, g.id);
                }
                if crate::switch!("BREP_CHAMFER_CAP_TRIMS", true) {
                    if let Some(repaired) = trims::on_original_walls(solid, &body, [f.id, g.id]) {
                        return Some(repaired);
                    }
                }
                return Some(body);
            }
            _ if super::super::march::plain_ladder_topped(&budget) => return None,
            _ => budget = budget.doubled(),
        }
    }
}
