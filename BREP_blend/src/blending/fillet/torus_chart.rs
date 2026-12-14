//! Move an artificial torus seam away from a closed rod rim. The physical
//! trim is carried by its original spatial curve, and the two self-owned
//! chart seams are replaced by the new torus chart's seams.

use std::f64::consts::{FRAC_PI_2, TAU};

use super::analyze::{edge_and_faces, face_plane_normal};
use super::edges::resolve_edge_by_point;
use super::{BrepSolid, FaceRecord, Vec3};
use crate::{AnalyticSurface, KernelRefusal};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_FILLET_TORUS_CHART_RETRY", false)
}

pub(super) fn retry(
    solid: &BrepSolid,
    pick: Vec3,
    build: impl FnOnce(&BrepSolid) -> Result<BrepSolid, KernelRefusal>,
) -> Option<BrepSolid> {
    let id = resolve_edge_by_point(solid, pick).ok()?;
    let (edge, faces) = edge_and_faces(solid, id).ok()?;
    let [a, b] = faces.as_slice() else { return None };
    let (source, rod) = if matches!(a.surface.analytic(), Some(AnalyticSurface::Torus { .. })) {
        (*a, *b)
    } else {
        (*b, *a)
    };
    let AnalyticSurface::Torus { frame, major_radius, minor_radius } = source.surface.analytic()? else { return None };
    let AnalyticSurface::RuledRevolution { frame: rod_frame, rho0, rho1, .. } = rod.surface.analytic()? else { return None };
    let [first, last] = edge.curve.domain().ok()?;
    if !solid.kind.is_solid() || solid.shells.len() != 1 || edge.degenerate
        || edge.start_vertex_id != edge.end_vertex_id || [first, last] != [edge.t0, edge.t1]
        || (rho0 - rho1).abs() > 1e-10 * rho0.abs()
        || rod_frame.axis.cross(frame.axis).length() <= 1e-8
    {
        return None;
    }
    let at = edge.curve.evaluate(first + 0.5 * (last - first)).ok()?;
    let (_, outward) = face_plane_normal(rod, at).ok()?;
    let from_rod = at.sub(rod_frame.origin);
    let across_rod = from_rod.sub(rod_frame.axis.scale(from_rod.dot(rod_frame.axis)));
    if outward.dot(across_rod.normalized().ok()?) < 1.0 - 1e-8 {
        return None;
    }

    let [domain, hole] = source.loops.as_slice() else { return None };
    let [material] = hole.coedges.as_slice() else { return None };
    let [a, b, c, d] = domain.coedges.as_slice() else { return None };
    if material.edge_id != id || a.edge_id != c.edge_id || b.edge_id != d.edge_id
        || a.edge_id == b.edge_id || a.forward == c.forward || b.forward == d.forward
    {
        return None;
    }
    let seam_ids = [a.edge_id, b.edge_id];
    let shared_seam = solid.shells[0].faces.iter().filter(|face| face.id != source.id).any(|face| {
        face.loops.iter().flat_map(|lp| &lp.coedges).any(|coedge| seam_ids.contains(&coedge.edge_id))
    });
    if shared_seam {
        return None;
    }

    let height = (0..16).try_fold(0.0, |sum, k| {
        let point = edge.curve.evaluate(first + (last - first) * k as f64 / 16.0).ok()?;
        Some(sum + point.sub(frame.origin).dot(frame.axis))
    })?;
    // Keep the azimuth frame and put the new meridian seam on the opposite
    // side of the torus equator from the rim. The exact arc stays centred
    // at the original tube radius and turns about the original axis.
    let phase = if height >= 0.0 { -FRAC_PI_2 } else { FRAC_PI_2 };
    let base = frame.origin.add(frame.x_axis.scale(*major_radius));
    let meridian = crate::make_arc(base, frame.x_axis, frame.axis, *minor_radius, phase, phase + TAU).ok()?;
    let mut target = source.clone();
    target.surface = crate::make_revolution(frame.origin, frame.axis, &meridian, TAU).ok()?;
    if !on_carrier(&target, frame.origin, frame.axis, *major_radius, *minor_radius) {
        return None;
    }
    let [u0, u1] = target.surface.domain_u().ok()?;
    let [v0, v1] = target.surface.domain_v().ok()?;
    if [u0, u1] != source.surface.domain_u().ok()? || [v0, v1] != source.surface.domain_v().ok()? {
        return None;
    }
    let track = |fraction: f64| {
        let point = edge.curve.evaluate(first + (last - first) * fraction).ok()?;
        let uv = target.surface.analytic()?.project(&target.surface, point)?;
        Some([uv.u, uv.v])
    };
    let pcurve = crate::blend::chain::project_piece_pcurve_within_knot_retry(
        &edge.curve, &target.surface, false, false, Some(&track), &[],
    ).ok()?;
    let inside = |x, low, high| x > low + 1e-7 * (high - low) && x < high - 1e-7 * (high - low);
    if !pcurve.control_points.iter().all(|point| point.w > 0.0 && point.point().is_ok_and(|p| {
        inside(p.x, u0, u1) && inside(p.y, v0, v1)
    })) {
        return None;
    }
    let (miss, rail_offset, _, _) = crate::blend::track_fit::read_shipped_pcurve(
        &target.surface, &|t| edge.curve.evaluate(t), &pcurve, first, last,
    ).ok()?;
    let consistency = crate::KernelTolerances::for_solid(solid, crate::tolerance::DEFAULT_MODEL).pcurve_consistency;
    if !(miss + rail_offset <= consistency) {
        return None;
    }

    let mut carried = hole.clone();
    carried.coedges[0].pcurve = if material.forward { pcurve } else { pcurve.reversed().ok()? };
    let signed = |lp: &crate::topology::LoopRecord| crate::blend::chain::signed_area(&lp.coedges).ok();
    if signed(hole)? * signed(domain)? >= -1e-10
        || signed(&carried)? * signed(target.loops.first()?)? >= -1e-10
    {
        return None;
    }
    let (_, source_outward) = face_plane_normal(source, at).ok()?;
    let (_, target_outward) = face_plane_normal(&target, at).ok()?;
    if source_outward.dot(target_outward) < 1.0 - 1e-8 {
        return None;
    }

    let old_a = solid.edges.iter().find(|edge| edge.id == a.edge_id)?;
    let old_b = solid.edges.iter().find(|edge| edge.id == b.edge_id)?;
    let vertex = old_a.start_vertex_id;
    if [old_a, old_b].into_iter().any(|edge| {
        edge.degenerate || edge.start_vertex_id != vertex || edge.end_vertex_id != vertex
    }) || solid.edges.iter().any(|edge| {
        !seam_ids.contains(&edge.id) && (edge.start_vertex_id == vertex || edge.end_vertex_id == vertex)
    }) {
        return None;
    }
    let mut scratch = solid.clone();
    scratch.mass_properties_cache = Default::default();
    target.loops[1] = carried;
    for coedge in [a, b] {
        let [first, last] = coedge.pcurve.domain().ok()?;
        let p = coedge.pcurve.evaluate(first).ok()?;
        let q = coedge.pcurve.evaluate(last).ok()?;
        let eq = |a: f64, b: f64| (a - b).abs() <= 1e-10;
        // Read which of the old rectangle sides this coedge traverses. The
        // opposite side still uses the same spatial iso curve in reverse.
        let (curve, increasing) = if eq(p.x, q.x) && (eq(p.x, u0) || eq(p.x, u1))
            && eq(p.y.min(q.y), v0) && eq(p.y.max(q.y), v1)
        {
            (target.surface.iso_curve_u(u0).ok()?, p.y < q.y)
        } else if eq(p.y, q.y) && (eq(p.y, v0) || eq(p.y, v1))
            && eq(p.x.min(q.x), u0) && eq(p.x.max(q.x), u1)
        {
            (target.surface.iso_curve_v(v0).ok()?, p.x < q.x)
        } else {
            return None;
        };
        let curve = if coedge.forward == increasing { curve } else { curve.reversed().ok()? };
        let [t0, t1] = curve.domain().ok()?;
        let edge = scratch.edges.iter_mut().find(|edge| edge.id == coedge.edge_id)?;
        edge.curve = curve;
        edge.t0 = t0;
        edge.t1 = t1;
    }
    scratch.vertices.iter_mut().find(|old| old.id == vertex)?.point = target.surface.evaluate(u0, v0).ok()?;
    let old = scratch.shells.first_mut()?.faces.iter_mut().find(|face| face.id == source.id)?;
    *old = target;
    if !scratch.validate().is_empty() || resolve_edge_by_point(&scratch, pick).ok()? != id {
        return None;
    }
    let built = build(&scratch).ok()?;
    if !built.validate().is_empty() {
        return None;
    }
    if crate::profile::profile_enabled() {
        profile_line!("fillet.torus_chart_retry accepted");
    }
    Some(built)
}

fn on_carrier(target: &FaceRecord, origin: Vec3, axis: Vec3, major: f64, minor: f64) -> bool {
    let Ok([u0, u1]) = target.surface.domain_u() else { return false };
    let Ok([v0, v1]) = target.surface.domain_v() else { return false };
    // The shifted rational circle is generated from exactly the source
    // radii and frame. Evaluating both coordinates introduces round-off.
    let bar = 64.0 * f64::EPSILON * origin.length().max(major + minor);
    (0..=12).all(|i| (0..=12).all(|j| {
        let Ok(point) = target.surface.evaluate(
            u0 + (u1 - u0) * i as f64 / 12.0, v0 + (v1 - v0) * j as f64 / 12.0,
        ) else { return false };
        let d = point.sub(origin);
        let z = d.dot(axis);
        let rho = d.sub(axis.scale(z)).length();
        ((rho - major).hypot(z) - minor).abs() <= bar
    }))
}

