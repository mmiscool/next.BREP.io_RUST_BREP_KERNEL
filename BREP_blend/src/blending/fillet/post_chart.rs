//! Carry the original foot loop to a sphere with its poles away from the
//! selected walls. The pole and meridian are chart boundaries. The trimmed
//! arcs of the post remain the same three-dimensional edges.
use super::*;
use crate::AnalyticSurface;
use crate::fillet::{analyze, edges};
use crate::blend::{chain, edge, network, track_fit};
use crate::topology::{CoedgeRecord, LoopRecord};

/// Project a retained arc in its own bounded parameter. The new pcurve
/// must stay off all four chart sides and satisfy the ordinary rail check.
fn reproject(solid: &BrepSolid, target: &FaceRecord, coedge: &mut CoedgeRecord, limit: f64) -> Option<()> {
    let e = solid.edges.iter().find(|e| e.id == coedge.edge_id)?;
    let piece = analyze::edge_piece(&e.curve, e.t0, e.t1)?;
    let surface = &target.surface;
    let track = |fraction: f64| {
        let point = e.curve.evaluate(e.t0 + (e.t1 - e.t0) * fraction).ok()?;
        let foot = surface.analytic()?.project(surface, point)?;
        Some([foot.u, foot.v])
    };
    let curve = chain::project_piece_pcurve_within_knot_retry(
        &piece, surface, false, false, Some(&track), &[],
    ).ok()?;
    if !curve.control_points.iter().all(|p| p.w > 0.0 && p.point().is_ok_and(|q| {
        q.x > 1e-7 && q.x < 1.0 - 1e-7 && q.y > 1e-7 && q.y < 1.0 - 1e-7
    })) {
        return None;
    }
    // The fitter uses fractions. Read the shipped pcurve against the
    // same bounded arc, including when the old seam split that arc.
    let [a, b] = curve.domain().ok()?;
    let rail = |t| e.curve.evaluate(e.t0 + (e.t1 - e.t0) * ((t - a) / (b - a)));
    let (miss, offset, _, _) = track_fit::read_shipped_pcurve(
        surface, &rail, &curve, a, b,
    ).ok()?;
    if !(miss + offset <= limit) {
        return None;
    }
    coedge.pcurve = if coedge.forward { curve } else { curve.reversed().ok()? };
    Some(())
}

/// The chart rectangle has its own seam and two degenerate pole edges.
/// Give those records fresh ids, retaining the original face and all the
/// three-dimensional edges shared with the post.
pub(in crate::fillet) fn replace_chart(
    solid: &BrepSolid,
    sphere: &FaceRecord,
    mut chart: BrepSolid,
    mut hole: LoopRecord,
    removed: &[u64],
) -> Option<BrepSolid> {
    let offset = edge::fresh_id_source(solid)();
    for v in &mut chart.vertices {
        v.id = offset.checked_add(v.id)?;
    }
    for e in &mut chart.edges {
        e.id = offset.checked_add(e.id)?;
        e.start_vertex_id = offset.checked_add(e.start_vertex_id)?;
        e.end_vertex_id = offset.checked_add(e.end_vertex_id)?;
    }
    let target = chart.shells.first_mut()?.faces.first_mut()?;
    let domain = target.loops.first_mut()?;
    domain.id = offset.checked_add(domain.id)?;
    for c in &mut domain.coedges {
        c.id = offset.checked_add(c.id)?;
        c.edge_id = offset.checked_add(c.edge_id)?;
    }
    let limit = crate::KernelTolerances::for_solid(solid, crate::tolerance::DEFAULT_MODEL).pcurve_consistency;
    for c in &mut hole.coedges {
        reproject(solid, target, c, limit)?;
    }
    // The sphere has positive sense. A material hole must still wind
    // opposite to the new domain rectangle, not enclose its complement.
    if !(chain::signed_area(&hole.coedges).ok()? < 0.0) {
        return None;
    }
    let mut changed = solid.clone();
    changed.mass_properties_cache = Default::default();
    let old = changed.shells.first_mut()?.faces.iter_mut().find(|f| f.id == sphere.id)?;
    old.surface = target.surface.clone();
    old.loops = std::mem::take(&mut target.loops);
    old.loops.push(hole);
    changed.edges.retain(|e| !removed.contains(&e.id));
    changed.edges.extend(chart.edges);
    changed.vertices.extend(chart.vertices);
    edge::prune_orphan_vertices(&mut changed);
    changed.validate().is_empty().then_some(changed)
}

/// Remove just the poles and the two opposite uses of the meridian.
/// The surviving coedges must form one closed hole in their original
/// order, including where a wall runs along the old meridian.
pub(in crate::fillet) fn footprint(solid: &BrepSolid, sphere: &FaceRecord) -> Option<(LoopRecord, [u64; 3])> {
    let mut poles = Vec::new();
    let mut seams = Vec::new();
    let mut walls = Vec::new();
    let mut hole = LoopRecord { id: sphere.loops.last()?.id, coedges: Vec::new() };
    let mut start = None;
    let mut end = None;
    for c in sphere.loops.iter().flat_map(|l| &l.coedges) {
        let (e, faces) = analyze::edge_and_faces(solid, c.edge_id).ok()?;
        if faces.len() == 1 {
            if e.degenerate {
                poles.push(e.id);
            } else {
                seams.push((e.id, c.forward));
            }
            continue;
        }
        let wall = faces.iter().find(|f| f.id != sphere.id)?;
        if faces.len() != 2 || e.degenerate || !matches!(wall.surface.analytic(), Some(AnalyticSurface::Plane { .. })) {
            return None;
        }
        if !walls.contains(&wall.id) {
            walls.push(wall.id);
        }
        let (a, b) = (e.start_vertex_id, e.end_vertex_id);
        let (from, to) = if c.forward { (a, b) } else { (b, a) };
        if end.is_some_and(|v| v != from) {
            return None;
        }
        start.get_or_insert(from);
        end = Some(to);
        hole.coedges.push(c.clone());
    }
    let [south, north] = poles.as_slice() else { return None };
    let [(seam, a), (other, b)] = seams.as_slice() else { return None };
    if walls.len() != 4 || start != end || seam != other || a == b || south == north {
        return None;
    }
    Some((hole, [*south, *north, *seam]))
}

pub(in crate::fillet) fn retry(
    solid: &BrepSolid,
    picks: &[Vec3],
    names: Option<&[String]>,
    radius: f64,
    name: Option<&str>,
    round: impl FnOnce(&BrepSolid, &[Vec3], Option<&[String]>) -> Option<BrepSolid>,
) -> Option<BrepSolid> {
    if !sphere_rim_on() || network::mitre_sharp_corners_on() || network::wrap_sharp_corners_on() {
        return None;
    }
    let [shell] = solid.shells.as_slice() else { return None };
    if shell.faces.len() != 6 || !solid.cells.is_empty() {
        return None;
    }
    let sphere = shell.faces.iter().find(|f| matches!(f.surface.analytic(), Some(AnalyticSurface::Sphere { .. })))?;
    let AnalyticSurface::Sphere { frame, radius: big } = sphere.surface.analytic()? else { return None };
    if !sphere.same_sense || !radius.is_finite() || radius <= 0.0 {
        return None;
    }
    let (hole, removed) = footprint(solid, sphere)?;
    let mut points = Vec::new();
    let mut kept = names.map(|_| Vec::new());
    let mut sides = Vec::new();
    let mut selected = Vec::new();
    let mut along_seam = false;
    let mut follows_cut = false;
    let mut near = None;
    for (i, &point) in picks.iter().enumerate() {
        let id = edges::resolve_edge_by_point(solid, point).ok()?;
        if id == removed[2] {
            along_seam = true;
            continue;
        }
        if !hole.coedges.iter().any(|c| c.edge_id == id) {
            return None;
        }
        let (arc, faces) = analyze::edge_and_faces(solid, id).ok()?;
        let wall = faces.iter().find(|f| f.id != sphere.id)?;
        let (at, normal) = analyze::face_plane_normal(wall, point).ok()?;
        if normal.dot(frame.axis).abs() > 1e-9 {
            return None;
        }
        // For a vertical wall at signed offset d the ball rolls in
        // the plane d + radius. Only retry if it can reach the axis.
        let d = at.sub(frame.origin).dot(normal);
        if (d + radius).abs() <= radius + 1e-12 * big {
            near = Some(normal);
        }
        if d.abs() <= 1e-12 * big {
            let cut = solid.edges.iter().find(|e| e.id == removed[2])?;
            if [arc.start_vertex_id, arc.end_vertex_id].iter().any(|v| *v == cut.start_vertex_id || *v == cut.end_vertex_id) {
                follows_cut = true;
            }
        }
        if selected.contains(&id) {
            return None;
        }
        selected.push(id);
        sides.push(normal);
        points.push(point);
        if let Some(kept) = &mut kept {
            kept.push(names?.get(i)?.clone());
        }
    }
    // A wall split at the old pole must be selected on both sides.
    // In particular a short isolated half cannot authorize a full foot.
    for c in &hole.coedges {
        if !selected.contains(&c.edge_id) {
            let (_, faces) = analyze::edge_and_faces(solid, c.edge_id).ok()?;
            let wall = faces.iter().find(|f| f.id != sphere.id)?;
            if wall.loops.iter().flat_map(|l| &l.coedges).any(|e| selected.contains(&e.edge_id)) {
                return None;
            }
        }
    }
    // Following the tangent chain can add the bare sphere seam past
    // a wall on that meridian. Never discard a separate edge selection.
    if along_seam && !follows_cut {
        return None;
    }
    let axis = near?;
    if !sides.iter().any(|n| n.dot(axis).abs() <= 1e-9) {
        return None;
    }
    let up = if points[0].sub(frame.origin).dot(frame.axis) > 0.0 { frame.axis } else { frame.axis.scale(-1.0) };
    let chart = crate::make_sphere_brep_framed(frame.origin, *big, axis, Some(up.scale(-1.0))).ok()?;
    let AnalyticSurface::Sphere { frame: new_frame, radius: new_radius } =
        chart.shells.first()?.faces.first()?.surface.analytic()? else { return None };
    let roundoff = 32.0 * f64::EPSILON * big.max(frame.origin.length());
    if new_frame.origin.sub(frame.origin).length() > roundoff || (new_radius - big).abs() > roundoff {
        return None;
    }
    let changed = replace_chart(solid, sphere, chart, hole, &removed)?;
    let labels = kept.as_deref();
    let result = post_feet(&changed, &points, labels, &[radius], name, true, || round(&changed, &points, labels))?;
    if crate::debug_flag!("BREP_DEBUG_POST_CHART") {
        eprintln!("post chart: wrapped {} foot arcs", points.len());
    }
    Some(result)
}
