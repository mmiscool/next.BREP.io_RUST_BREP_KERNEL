//! A regular ring torus is a constant-radius tube about a circle. Moving
//! its skin along the normals changes only the tube radius, until it
//! reaches zero or closes the hole. Use the normal closed-band checks
//! whenever direct assembly cannot prove the two skins are nested.
use super::*;

#[path = "torus_direct.rs"]
mod direct;

pub(super) fn try_build(source: &BrepSolid, distance: f64) -> Option<OffsetShellResultRecord> {
    let [shell] = source.shells.as_slice() else {
        return None;
    };
    let [face] = shell.faces.as_slice() else {
        return None;
    };
    if source.genus != 1 || !source.kind.is_solid() || !source.cells.is_empty() || !face.same_sense
    {
        return None;
    }
    let crate::AnalyticSurface::Torus {
        frame,
        major_radius,
        minor_radius,
    } = face.surface.analytic()?
    else {
        return None;
    };
    let (big, small) = (*major_radius, *minor_radius);
    let moved = small - distance;
    let span = big + small;
    let clearance = crate::KernelTolerances::for_scale(span, super::super::MINIMUM_DISTANCE).sliver;
    if !(distance.abs() > clearance
        && small.min(moved) > clearance
        && big - small.max(moved) > clearance)
        || !distance.is_finite()
        || !whole_chart(source, face)
    {
        return None;
    }

    // Recognition alone can admit a near-torus. Require the canonical net
    // to roundoff at the tube's own scale, irrespective of translation.
    let canonical = crate::make_torus_surface(frame.origin, frame.axis, big, small).ok()?;
    let surface = &face.surface;
    if surface.degree_u != canonical.degree_u
        || surface.degree_v != canonical.degree_v
        || surface.knots_u != canonical.knots_u
        || surface.knots_v != canonical.knots_v
        || surface.control_points.len() != canonical.control_points.len()
    {
        return None;
    }
    let eps = 128.0 * f64::EPSILON;
    for (row, reference) in surface.control_points.iter().zip(&canonical.control_points) {
        if row.len() != reference.len()
            || !row.iter().zip(reference).all(|(a, b)| {
                (a.w - b.w).abs() <= eps
                    && (a.x - b.x).abs() <= eps * span
                    && (a.y - b.y).abs() <= eps * span
                    && (a.z - b.z).abs() <= eps * span
            })
        {
            return None;
        }
    }
    if !source.validate().is_empty() {
        return None;
    }
    let mut solid = crate::make_torus_brep(frame.origin, frame.axis, big, moved).ok()?;
    solid.shells[0].faces[0].name = face.name.as_ref().map(|name| format!("{name}_Offset"));
    let solid = crate::accept_sound(solid, "offsetShell").ok()?;
    let body = OffsetShellResultRecord {
        solid,
        face_images: vec![OffsetShellFaceImageRecord {
            role: OffsetFaceRole::Offset,
            source_face_id: face.id,
        }],
    };
    if crate::switch!("BREP_SHELL_TORUS_DIRECT", true) {
        if let Some(record) = direct::join(source, &body.solid, distance) {
            if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!("direct torus shells built");
            }
            return Some(record);
        }
    }
    let result = closed_band(source, distance, body).ok()?;
    (result.solid.validate().is_empty() && result.face_images.len() == 2).then_some(result)
}

fn whole_chart(source: &BrepSolid, face: &FaceRecord) -> bool {
    let [boundary] = face.loops.as_slice() else {
        return false;
    };
    let [a, b, c, d] = boundary.coedges.as_slice() else {
        return false;
    };
    if source.vertices.len() != 1
        || source.edges.len() != 2
        || source.edges.iter().any(|edge| edge.degenerate)
        || a.edge_id != c.edge_id
        || b.edge_id != d.edge_id
        || a.edge_id == b.edge_id
        || a.forward == c.forward
        || b.forward == d.forward
    {
        return false;
    }
    let corners = [(0., 0.), (1., 0.), (1., 1.), (0., 1.), (0., 0.)];
    boundary
        .coedges
        .iter()
        .zip(corners.windows(2))
        .all(|(coedge, ends)| {
            let p = &coedge.pcurve;
            p.degree == 1
                && p.control_points.len() == 2
                && p.control_points
                    .iter()
                    .zip(ends)
                    .all(|(q, &(u, v))| q.w == 1. && q.x == u && q.y == v && q.z == 0.)
        })
}

