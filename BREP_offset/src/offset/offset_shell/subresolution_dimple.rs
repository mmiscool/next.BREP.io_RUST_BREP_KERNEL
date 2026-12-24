//! Rounded growth of a convex polyhedron with one blind, circular recess.
//! At radial coordinate x the lost height above the mouth is
//! d - sqrt(d² - (radius - x)²). It is largest on axis. The floor and
//! other faces can only reduce that deficit. Rule C permits dropping the
//! entire dimple only when this maximum is below the source resolution.
use super::{blind_dimple, cylinder_of, face_edges, AnalyticSurface, BrepSolid};

fn unresolved_sag(radius: f64, d: f64, r: f64) -> Option<f64> {
    if !(d > radius && radius > 0. && d.is_finite() && r.is_finite()) {
        return None;
    }
    let sag = radius * (radius / (d + ((d - radius) * (d + radius)).sqrt()));
    (sag > 0. && sag < r).then_some(sag)
}

pub(in super::super) fn grow(source: &BrepSolid, d: f64, r: f64) -> Option<(BrepSolid, f64)> {
    // Recognition normalizes a cross product of radial vectors. On a
    // fine bore even orthogonal radii can have a product below its zero
    // threshold. Read the cylinder in units of its mouth radius, then
    // check the trims and perform the growth in the original frame.
    let [shell] = source.shells.as_slice() else {
        return None;
    };
    let cap = shell.faces.iter().find(|f| f.loops.len() == 2)?;
    let rim = face_edges(source, cap).into_iter().find(|e| {
        e.start_vertex_id == e.end_vertex_id
            && e.curve.degree == 2
            && e.curve.control_points.len() == 9
    })?;
    let poles = &rim.curve.control_points;
    let radius = 0.5 * poles[0].point().ok()?.sub(poles[4].point().ok()?).length();
    unresolved_sag(radius, d, r)?;
    let factor = crate::rescale::factor_for_diagonal(radius).unwrap_or(1.);
    let scaled;
    let body = if factor == 1. {
        source
    } else {
        scaled = crate::rescale::scale_solid(source, factor).ok()?;
        &scaled
    };
    let wall = blind_dimple::blind_wall(body)?;
    let AnalyticSurface::RuledRevolution { height, .. } = wall.surface.analytic()? else {
        return None;
    };
    if wall.same_sense == (*height > 0.) {
        return None;
    }
    let (origin, axis, radius) = cylinder_of(&wall.surface)?;
    let origin = origin.scale(1. / factor);
    let radius = radius / factor;
    let wall = shell.faces.iter().find(|f| f.id == wall.id)?;
    // A full cylinder has two distinct closed rails joined by the same
    // seam twice. The fill also checks the axial mouth and floor planes.
    let edges = face_edges(source, wall);
    let mut rails = edges
        .iter()
        .filter(|e| e.start_vertex_id == e.end_vertex_id);
    let (a, b) = (*rails.next()?, *rails.next()?);
    let seam = edges
        .iter()
        .find(|e| e.start_vertex_id != e.end_vertex_id)?;
    let mut uses = wall.loops[0]
        .coedges
        .iter()
        .filter(|c| c.edge_id == seam.id);
    if wall.loops[0].coedges.len() != 4
        || edges.len() != 4
        || a.id == b.id
        || a.degenerate
        || b.degenerate
        || seam.degenerate
        || uses.next()?.forward == uses.next()?.forward
    {
        return None;
    }
    // Certify every quadratic span and the active interval. An edge with
    // the same vertex twice need not traverse a complete turn.
    let tol = radius * 1e-8;
    let rail = |edge: &crate::topology::EdgeRecord| {
        let c = super::super::bound_ruling::circle(&edge.curve, tol)?;
        let delta = c.centre.sub(origin);
        let t = delta.dot(axis);
        let off_axis = delta.sub(axis.scale(t)).length();
        if edge.t0 != edge.curve.knots[2]
            || edge.t1 != edge.curve.knots[9]
            || (c.radius - radius).abs() > tol
            || c.axis.cross(axis).length() > 1e-8
            || off_axis > tol
            || edge
                .curve
                .evaluate(edge.t0)
                .ok()?
                .sub(edge.curve.evaluate(edge.t1).ok()?)
                .length()
                > tol
        {
            return None;
        }
        Some((t, c.radius + off_axis + c.worst + tol))
    };
    let (ta, ra) = rail(a)?;
    let (tb, rb) = rail(b)?;
    let sag = unresolved_sag(radius.max(ra).max(rb), d, r)?;
    let depth = (ta - tb).abs();
    if !(depth > d) {
        return None;
    }
    let (filled, _, _) = blind_dimple::fill(source, wall, axis)?;
    if !blind_dimple::volume_agrees(source, &filled, radius, depth)? {
        return None;
    }
    let (grown, _) =
        crate::blend::convex_parallel::convex_polyhedron_parallel(&filled, d).ok()??;
    grown.validate().is_empty().then_some((grown, sag))
}

