//! Carry a spherical pocket's complete material loop to a new chart when a
//! closed two-edge fillet across the old chart fails to close.

use rustc_hash::FxHashMap;

use super::analyze::edge_and_faces;
use super::cone_sphere_chart::{refit_loop, same_sphere};
use super::edges::resolve_edge_by_point;
use super::{BrepSolid, Vec3};
use crate::{AnalyticSurface, KernelRefusal, KernelStage, RefusalClass};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_FILLET_CONIC_SPHERE_CHART_RETRY", true)
}

pub(super) fn retry_after_refusal(
    solid: &BrepSolid,
    points: &[Vec3],
    refusal: &KernelRefusal,
    build: impl FnOnce(&BrepSolid) -> Result<BrepSolid, KernelRefusal>,
) -> Option<BrepSolid> {
    if refusal.stage == KernelStage::Sew
        && matches!(&refusal.class, RefusalClass::Internal { what } if what == "shell_not_closed")
    {
        return retry(solid, points, build);
    }
    if !miter_retry_on(refusal) {
        return None;
    }

    let notes = crate::blend::blend_notes_mark();
    let approximations = crate::blend::blend_approximations_mark();
    let trace = crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES");
    let result = retry(solid, points, |scratch| {
        if trace {
            eprintln!("fillet.conic_miter_rechart attempted");
        }
        build(scratch)
    });
    if result.is_none() {
        crate::blend::blend_notes_truncate(notes);
        crate::blend::blend_approximations_truncate(approximations);
    } else if trace {
        eprintln!("fillet.conic_miter_rechart accepted");
    }
    result
}

fn miter_retry_on(refusal: &KernelRefusal) -> bool {
    // The strict pcurve bar can stop the old chart's miter before the shell
    // check. The two open edges and the complete conic pocket proof below
    // qualify a fresh build on the same spherical carrier.
    crate::switch!("BREP_FILLET_CONIC_MITER_RECHART", true)
        && crate::switch!("BREP_VALIDATE_KERNEL_PCURVE_BAR", false)
        && refusal.stage == KernelStage::Validate
        && matches!(refusal.class, RefusalClass::DegenerateArrangement { open_edges: 2, issues: 1.. })
}

fn retry(
    solid: &BrepSolid,
    points: &[Vec3],
    build: impl FnOnce(&BrepSolid) -> Result<BrepSolid, KernelRefusal>,
) -> Option<BrepSolid> {
    let [first, second] = points else { return None };
    let ids = [resolve_edge_by_point(solid, *first).ok()?, resolve_edge_by_point(solid, *second).ok()?];
    let [shell] = solid.shells.as_slice() else { return None };
    if !solid.kind.is_solid() || solid.genus != 1 || shell.faces.len() != 5 || ids[0] == ids[1] {
        return None;
    }
    let (_, faces) = edge_and_faces(solid, ids[0]).ok()?;
    let [a, b] = faces.as_slice() else { return None };
    let (sphere, outer) = if matches!(a.surface.analytic(), Some(AnalyticSurface::Sphere { .. })) {
        (*a, *b)
    } else {
        (*b, *a)
    };
    let AnalyticSurface::Sphere { frame, radius } = sphere.surface.analytic()? else { return None };
    let AnalyticSurface::Revolution { frame: revolution, generatrix, .. } = outer.surface.analytic()? else {
        return None;
    };
    let [start, middle, end] = generatrix.control_points.as_slice() else { return None };
    if sphere.same_sense || generatrix.degree != 2 || middle.w <= (start.w * end.w).sqrt() {
        return None;
    }

    let [boundary, material] = sphere.loops.as_slice() else { return None };
    let [a, b] = material.coedges.as_slice() else { return None };
    if a.edge_id == b.edge_id || ![a.edge_id, b.edge_id].into_iter().all(|id| ids.contains(&id))
        || !outer.loops.iter().any(|lp| {
            ids.iter().all(|id| lp.coedges.iter().filter(|coedge| coedge.edge_id == *id).count() == 1)
        })
    {
        return None;
    }
    let [a, b, c, d] = boundary.coedges.as_slice() else { return None };
    if a.edge_id != c.edge_id || a.forward == c.forward || a.edge_id == b.edge_id
        || a.edge_id == d.edge_id || b.edge_id == d.edge_id
    {
        return None;
    }
    let owned = [a.edge_id, b.edge_id, d.edge_id];
    if ![b.edge_id, d.edge_id].into_iter().all(|id| solid.edges.iter().any(|edge| edge.id == id && edge.degenerate))
        || shell.faces.iter().filter(|face| face.id != sphere.id).any(|face| {
            face.loops.iter().flat_map(|lp| &lp.coedges).any(|coedge| owned.contains(&coedge.edge_id))
        })
    {
        return None;
    }

    let delta = frame.origin.sub(revolution.origin);
    let radial = delta.sub(revolution.axis.scale(delta.dot(revolution.axis))).normalized().ok()?;
    let axis = radial.cross(revolution.axis).normalized().ok()?;
    let mut chart = crate::make_sphere_brep_framed(frame.origin, *radius, axis, Some(radial.scale(-1.0))).ok()?;
    let target = chart.shells.first_mut()?.faces.first_mut()?;
    same_sphere(&target.surface, frame.origin, *radius)?;
    target.same_sense = sphere.same_sense;
    let mut carried = material.clone();
    refit_loop(solid, &target.surface, &mut carried)?;

    let area = |lp: &crate::topology::LoopRecord| crate::blend::chain::signed_area(&lp.coedges).ok();
    let source_sign = area(boundary)?;
    let hole_sign = area(material)?;
    let carried_sign = area(&carried)?;
    if source_sign * hole_sign >= -1e-10 || source_sign * carried_sign >= -1e-10 {
        return None;
    }
    let [new_boundary] = target.loops.as_mut_slice() else { return None };
    // Keep the original signed material side of the artificial rectangle.
    if area(new_boundary)? * source_sign < 0.0 {
        new_boundary.coedges.reverse();
        for coedge in &mut new_boundary.coedges {
            coedge.forward = !coedge.forward;
            coedge.pcurve = coedge.pcurve.reversed().ok()?;
        }
    }

    let mut next = crate::blend::edge::fresh_id_source(solid);
    let mut vertices = FxHashMap::default();
    for vertex in &mut chart.vertices {
        let new = next();
        vertices.insert(vertex.id, new);
        vertex.id = new;
    }
    let mut edges = FxHashMap::default();
    for edge in &mut chart.edges {
        let new = next();
        edges.insert(edge.id, new);
        edge.id = new;
        edge.start_vertex_id = *vertices.get(&edge.start_vertex_id)?;
        edge.end_vertex_id = *vertices.get(&edge.end_vertex_id)?;
    }
    new_boundary.id = next();
    for coedge in &mut new_boundary.coedges {
        coedge.edge_id = *edges.get(&coedge.edge_id)?;
        coedge.id = next();
    }
    target.loops.push(carried);
    target.id = sphere.id;
    target.name.clone_from(&sphere.name);

    let mut scratch = solid.clone();
    scratch.mass_properties_cache = Default::default();
    let source = scratch.shells.first_mut()?.faces.iter_mut().find(|face| face.id == sphere.id)?;
    *source = target.clone();
    scratch.edges.retain(|edge| !owned.contains(&edge.id));
    scratch.edges.extend(chart.edges);
    scratch.vertices.extend(chart.vertices);
    crate::blend::edge::prune_orphan_vertices(&mut scratch);
    if !scratch.validate().is_empty()
        || resolve_edge_by_point(&scratch, *first).ok()? != ids[0]
        || resolve_edge_by_point(&scratch, *second).ok()? != ids[1]
    {
        return None;
    }
    let built = build(&scratch).ok()?;
    if !built.validate().is_empty() {
        return None;
    }
    if crate::profile::profile_enabled() {
        profile_line!("fillet.conic_sphere_chart_retry accepted");
    }
    Some(built)
}

