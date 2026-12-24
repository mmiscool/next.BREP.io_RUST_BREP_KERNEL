//! Moving the annular cap of a ring torus. The plane intersects the same
//! tube circle twice in a meridian. A rim can move through the torus's v
//! seam, so give the retained arc its own [0, 1] chart on the same torus.

use super::super::{plane_of_surface, turned_heal, AnalyticSurface, BrepSolid, Vec3};
use crate::curve::parameter_line;
use crate::offset_retrim::retrim_planar_face;
use std::f64::consts::{PI, TAU};

pub(super) fn move_cap(
    solid: &BrepSolid,
    cap_id: u64,
    translation: Vec3,
    scale: f64,
) -> Option<BrepSolid> {
    // Exactly two closed rims and a doubled meridian. A groove on another
    // solid, a partial turn or another cut needs its own neighbouring trims.
    let [shell] = solid.shells.as_slice() else {
        return None;
    };
    if !matches!(solid.kind, crate::BodyKind::Solid)
        || !solid.cells.is_empty()
        || shell.faces.len() != 2
        || solid.edges.len() != 3
        || solid.vertices.len() != 2
    {
        return None;
    }
    let cap = shell.faces.iter().position(|f| f.id == cap_id)?;
    let flat = &shell.faces[cap];
    let wall = &shell.faces[1 - cap];
    if flat.loops.len() != 2
        || flat.loops.iter().any(|l| l.coedges.len() != 1)
        || !wall.same_sense
        || wall.loops.len() != 1
        || wall.loops[0].coedges.len() != 4
        || !matches!(flat.surface.analytic()?, AnalyticSurface::Plane { .. })
    {
        return None;
    }
    let tol = (scale * 1e-9).max(1e-12);
    let (frame, major, minor) = match wall.surface.analytic()? {
        AnalyticSurface::Torus {
            frame,
            major_radius,
            minor_radius,
        } => (frame.clone(), *major_radius, *minor_radius),
        _ => turned_heal::torus_band_geometry(wall, solid, tol)?,
    };
    let mut plane = plane_of_surface(&flat.surface, tol, "move_faces").ok()?;
    if plane.normal.cross(frame.axis).length() > 1e-10 || major <= minor + tol {
        return None;
    }
    // The outward normal chooses which arc to keep, even when the cap
    // passes the equator. A component in the plane cannot move its carrier.
    let above = (plane.normal.dot(frame.axis) < 0.0) == flat.same_sense;
    let old = plane.origin.sub(frame.origin).dot(frame.axis);
    let h = old + translation.dot(frame.axis);
    if !(old.abs().max(h.abs()) < minor - tol) {
        return None;
    }
    let angle = (h / minor).asin();
    let (start, end) = if above {
        (angle, PI - angle)
    } else {
        (PI - angle, TAU + angle)
    };
    let centre = frame.origin.add(frame.x_axis.scale(major));
    let arc = crate::make_arc(centre, frame.x_axis, frame.axis, minor, start, end).ok()?;
    let surface = crate::make_revolution(frame.origin, frame.axis, &arc, TAU).ok()?;

    // Locate the two original seam vertices by radius. The upper band
    // runs outer to inner in increasing v, the lower band inner to outer.
    let span = (minor * minor - old * old).sqrt();
    let rim = |side: f64| {
        let at = centre
            .add(frame.axis.scale(old))
            .add(frame.x_axis.scale(side * span));
        let vertex = solid
            .vertices
            .iter()
            .find(|v| v.point.sub(at).length() <= tol)?;
        solid
            .edges
            .iter()
            .find(|e| e.start_vertex_id == vertex.id && e.end_vertex_id == vertex.id)
    };
    let sign = if above { 1.0 } else { -1.0 };
    let (first, last) = (rim(sign)?, rim(-sign)?);
    let sides = &wall.loops[0].coedges;
    let i = sides.iter().position(|c| c.edge_id == first.id)?;
    let seam = sides[(i + 1) % 4].edge_id;
    if sides[(i + 2) % 4].edge_id != last.id || sides[(i + 3) % 4].edge_id != seam {
        return None;
    }

    let mut body = solid.clone();
    for (v, edge) in [(0.0, first), (1.0, last)] {
        let point = surface.evaluate(0.0, v).ok()?;
        body.vertices
            .iter_mut()
            .find(|p| p.id == edge.start_vertex_id)?
            .point = point;
    }
    // Keep all coedge senses, IDs and names. Walk the new rectangle in
    // loop order, reversing each 3D curve into its stored edge direction.
    let band = &mut body.shells[0].faces[1 - cap];
    let corners = [(0., 0.), (1., 0.), (1., 1.), (0., 1.)];
    for k in 0..4 {
        let c = &mut band.loops[0].coedges[(i + k) % 4];
        let (u, v) = corners[k];
        let (s, t) = corners[(k + 1) % 4];
        c.pcurve = parameter_line(u, v, s, t).ok()?;
        if k == 3 {
            continue;
        } // second use of the seam
        let mut curve = if k == 1 {
            arc.clone()
        } else {
            surface.iso_curve_v(v).ok()?
        };
        if c.forward == (k == 2) {
            curve = curve.reversed().ok()?;
        }
        let edge = body.edges.iter_mut().find(|e| e.id == c.edge_id)?;
        [edge.t0, edge.t1] = curve.domain().ok()?;
        edge.curve = curve;
    }
    band.surface = surface;
    plane.origin = frame.origin.add(frame.axis.scale(h));
    let edges = body.edges.iter().map(|e| (e.id, e.clone())).collect();
    retrim_planar_face(
        &mut body.shells[0].faces[cap],
        &plane,
        &edges,
        scale,
        "move_faces",
    )
    .ok()?;
    body.validate().is_empty().then_some(body)
}

