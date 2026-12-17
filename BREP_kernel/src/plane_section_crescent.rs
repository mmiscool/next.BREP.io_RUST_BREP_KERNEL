//! Area-only shortcut for a thin crescent bounded by two circular walls and
//! two caps. The existing face-curve reader checks the section's own loops.

use super::face_curves;
use crate::{AnalyticSurface, BrepSolid, FaceRecord, NurbsCurve, Vec3};
use brep_geometry::analytic_surface::recognize_circle;

struct Wall {
    axis: Vec3,
    base: Vec3,
    radius: f64,
    ends: [Vec3; 2],
    cap_edges: [u64; 2],
    rail_edges: [u64; 2],
    outward: bool,
}

fn cylindrical_wall(face: &FaceRecord, band: f64) -> Option<Wall> {
    let surface = &face.surface;
    if surface.degree_u != 2 || surface.degree_v != 1 {
        return None;
    }
    let [first, last] = surface.control_points.first()?.as_slice() else { return None };
    let translation = last.point().ok()?.sub(first.point().ok()?);
    let axis = translation.normalized().ok()?;
    let mut controls = Vec::with_capacity(surface.control_points.len());
    for row in &surface.control_points {
        let [a, b] = row.as_slice() else { return None };
        if (a.w - b.w).abs() > 64.0 * f64::EPSILON * a.w
            || b.point().ok()?.sub(a.point().ok()?).sub(translation).length() > band
        {
            return None;
        }
        controls.push(*a);
    }
    let profile = NurbsCurve::new(2, surface.knots_u.clone(), controls).ok()?;
    let [lo, hi] = profile.domain().ok()?;
    let circle = recognize_circle(&profile, lo, hi, band)?;
    if circle.axis.cross(axis).length() > 1e-10 || circle.radius <= band {
        return None;
    }
    super::level::circle_angle(&profile, &circle, axis, band)?;
    let base = circle.centre;
    let ends = [base, base.add(translation)];
    let radius = circle.radius;

    let [boundary] = face.loops.as_slice() else { return None };
    if face.surface.domain_u().ok()? != [0.0, 1.0] || face.surface.domain_v().ok()? != [0.0, 1.0]
        || boundary.coedges.len() != 4
    {
        return None;
    }
    let corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];
    let mut edges = [None; 4];
    for coedge in &boundary.coedges {
        let curve = &coedge.pcurve;
        if curve.degree != 1 || curve.control_points.len() != 2 {
            return None;
        }
        let [lo, hi] = curve.domain().ok()?;
        let a = curve.evaluate(lo).ok()?;
        let b = curve.evaluate(hi).ok()?;
        let ends = [(a.x, a.y), (b.x, b.y)];
        let side = (0..4).find(|&i| {
            let pair = [corners[i], corners[(i + 1) % 4]];
            ends == pair || ends == [pair[1], pair[0]]
        })?;
        if edges[side].replace(coedge.edge_id).is_some() {
            return None;
        }
    }
    let point = face.surface.evaluate(0.5, 0.5).ok()?;
    let normal = face.surface.normal(0.5, 0.5).ok()?;
    let from_axis = point.sub(base);
    let radial = from_axis.sub(axis.scale(from_axis.dot(axis)));
    let signed_cosine = normal.dot(radial.normalized().ok()?) * if face.same_sense { 1.0 } else { -1.0 };
    if !(signed_cosine.abs() >= 1.0 - 1e-9) {
        return None;
    }
    Some(Wall {
        axis,
        base,
        radius,
        ends,
        cap_edges: [edges[0]?, edges[2]?],
        rail_edges: [edges[1]?, edges[3]?],
        outward: signed_cosine > 0.0,
    })
}

fn thin_crescent(solid: &BrepSolid) -> Option<()> {
    let [shell] = solid.shells.as_slice() else { return None };
    if !solid.kind.is_solid() || solid.genus != 0 || shell.faces.len() != 4
        || solid.edges.len() != 6 || solid.vertices.len() != 4
        || solid.edges.iter().any(|edge| edge.degenerate)
    {
        return None;
    }
    let (caps, walls): (Vec<_>, Vec<_>) = shell.faces.iter().partition(|face| face.surface.is_affine().unwrap_or(false));
    let ([cap0, cap1], [wall0, wall1]) = (caps.as_slice(), walls.as_slice()) else { return None };

    // The gap must stay well clear of reconstruction round-off even after
    // a rigid placement far from the origin.
    let scale = solid.vertices.iter().map(|vertex| vertex.point.length()).fold(0.0, f64::max);
    let band = 512.0 * f64::EPSILON * scale;
    let a = cylindrical_wall(wall0, band)?;
    let b = cylindrical_wall(wall1, band)?;
    let delta = b.base.sub(a.base);
    let gap = delta.sub(a.axis.scale(delta.dot(a.axis))).length();
    if a.outward == b.outward || a.axis.cross(b.axis).length() > 1e-10
        || (a.radius - b.radius).abs() > band
        || !(gap > 64.0 * band && gap <= 1e-4 * a.radius)
        || !a.rail_edges.iter().all(|edge| b.rail_edges.contains(edge))
    {
        return None;
    }
    let edge = |id| solid.edges.iter().find(|edge| edge.id == id);
    if a.rail_edges.iter().any(|&id| edge(id).is_none_or(|edge| edge.curve.degree != 1)) {
        return None;
    }

    let cap = |face: &FaceRecord| -> Option<(f64, bool)> {
        let [boundary] = face.loops.as_slice() else { return None };
        let [first, second] = boundary.coedges.as_slice() else { return None };
        let ids = [first.edge_id, second.edge_id];
        if ids.iter().filter(|id| a.cap_edges.contains(id)).count() != 1
            || ids.iter().filter(|id| b.cap_edges.contains(id)).count() != 1
            || ids.iter().any(|&id| edge(id).is_none_or(|edge| edge.curve.degree != 2))
        {
            return None;
        }
        let AnalyticSurface::Plane { origin, u_dir, v_dir, .. } = face.surface.analytic()? else { return None };
        let normal = u_dir.cross(*v_dir).normalized().ok()?;
        if normal.cross(a.axis).length() > 1e-10 {
            return None;
        }
        let height = origin.sub(a.base).dot(a.axis);
        let positive = (normal.dot(a.axis) > 0.0) == face.same_sense;
        Some((height, positive))
    };
    let (first, second) = (cap(cap0)?, cap(cap1)?);
    let (low, high) = if first.0 < second.0 { (first, second) } else { (second, first) };
    if low.1 || !high.1 || high.0 - low.0 <= band {
        return None;
    }
    // The assembled cap planes may sit a fraction of a welding tolerance
    // from the wall's exact chart ends. Resolve that difference at a scale
    // smaller than the crescent's gap.
    let cap_band = (1e-9 * (high.0 - low.0)).min(1e-3 * gap);
    for wall in [&a, &b] {
        let [p, q] = wall.ends.map(|point| point.sub(a.base).dot(a.axis));
        if (p.min(q) - low.0).abs() > cap_band || (p.max(q) - high.0).abs() > cap_band {
            return None;
        }
    }

    solid.validate().is_empty().then_some(())
}

pub(super) fn area(solid: &BrepSolid, origin: Vec3, normal: Vec3) -> Option<f64> {
    thin_crescent(solid)?;
    let unit = normal.normalized().ok()?;
    let area = face_curves::face_curve_area(solid, origin, unit)?;
    (area.is_finite() && area > 0.0).then_some(area)
}

