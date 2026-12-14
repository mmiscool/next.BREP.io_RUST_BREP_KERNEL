//! Move the spherical chart of a clipped concave cavity patch away from the
//! rim it shares with an exterior cone. The two original rim edges survive;
//! the old pole and seam belong solely to the spherical patch.

use super::analyze::{edge_and_faces, face_plane_normal};
use super::edges::resolve_edge_by_point;
use super::{BrepSolid, FaceRecord, Vec3};
use crate::{AnalyticSurface, KernelRefusal};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_FILLET_CONE_SPHERE_CHART_RETRY", false)
}

pub(super) fn retry(
    solid: &BrepSolid,
    points: &[Vec3],
    build: impl FnOnce(&BrepSolid) -> Result<BrepSolid, KernelRefusal>,
) -> Option<BrepSolid> {
    let [first, second] = points else { return None };
    let ids = [resolve_edge_by_point(solid, *first).ok()?, resolve_edge_by_point(solid, *second).ok()?];
    let [shell] = solid.shells.as_slice() else { return None };
    if !solid.kind.is_solid() || solid.genus != 0 || shell.faces.len() != 3 || ids[0] == ids[1] {
        return None;
    }
    let (edge, faces) = edge_and_faces(solid, ids[0]).ok()?;
    let [a, b] = faces.as_slice() else { return None };
    let (sphere, cone) = if matches!(a.surface.analytic(), Some(AnalyticSurface::Sphere { .. })) {
        (*a, *b)
    } else {
        (*b, *a)
    };
    let AnalyticSurface::Sphere { frame, radius } = sphere.surface.analytic()? else { return None };
    let AnalyticSurface::RuledRevolution { frame: cone_frame, rho0, rho1, height } = cone.surface.analytic()? else { return None };
    let bar = crate::KernelTolerances::for_solid(solid, crate::tolerance::DEFAULT_MODEL).model;
    if sphere.same_sense || cone.loops.len() != 2 || rho0.min(*rho1) > bar || rho0.max(*rho1) <= bar {
        return None;
    }

    let delta = frame.origin.sub(cone_frame.origin);
    let along = delta.dot(cone_frame.axis);
    let across = delta.sub(cone_frame.axis.scale(along));
    let height_fraction = along / height;
    let local_radius = rho0 + (rho1 - rho0) * height_fraction;
    if !(0.0 < height_fraction && height_fraction < 1.0 && across.length() > local_radius + bar) {
        return None;
    }
    // This polar axis and the outward seam lie in the plane of the cone
    // section through the sphere's centre. Their points are at least as far
    // from the cone's axis as the centre, so all are outside its material.
    let axis = cone_frame.axis.cross(across).normalized().ok()?;
    let sample = edge.curve.evaluate(0.5 * (edge.t0 + edge.t1)).ok()?;
    let (_, cone_outward) = face_plane_normal(cone, sample).ok()?;
    let from_axis = sample.sub(cone_frame.origin);
    let radial = from_axis.sub(cone_frame.axis.scale(from_axis.dot(cone_frame.axis)));
    if cone_outward.dot(radial.normalized().ok()?) <= 0.0 {
        return None;
    }

    let (mut rim, owned) = cavity_loop(solid, sphere, cone, ids)?;
    let surface = crate::make_sphere_surface_framed(frame.origin, *radius, axis, Some(across)).ok()?;
    same_sphere(&surface, frame.origin, *radius)?;
    refit_loop(solid, &surface, &mut rim)?;
    let mut scratch = solid.clone();
    scratch.mass_properties_cache = Default::default();
    let carrier = scratch.shells.first_mut()?.faces.iter_mut().find(|face| face.id == sphere.id)?;
    carrier.surface = surface;
    carrier.loops = vec![rim];
    scratch.edges.retain(|edge| !owned.contains(&edge.id));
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
        profile_line!("fillet.cone_sphere_chart_retry accepted");
    }
    Some(built)
}

fn cavity_loop(
    solid: &BrepSolid,
    sphere: &FaceRecord,
    cone: &FaceRecord,
    ids: [u64; 2],
) -> Option<(crate::topology::LoopRecord, [u64; 2])> {
    let [source] = sphere.loops.as_slice() else { return None };
    let mut rim = source.clone();
    rim.coedges.retain(|coedge| ids.contains(&coedge.edge_id));
    let [a, b] = rim.coedges.as_slice() else { return None };
    if a.edge_id == b.edge_id || !cone.loops.iter().any(|lp| {
        lp.coedges.len() == 2 && lp.coedges.iter().all(|coedge| ids.contains(&coedge.edge_id))
    }) {
        return None;
    }
    let mut owned: Vec<_> = source.coedges.iter().filter(|coedge| !ids.contains(&coedge.edge_id)).collect();
    owned.sort_unstable_by_key(|coedge| coedge.edge_id);
    let [first, second, third] = owned.as_slice() else { return None };
    let (seam, pole) = if first.edge_id == second.edge_id {
        ((first, second), third)
    } else if second.edge_id == third.edge_id {
        ((second, third), first)
    } else {
        return None;
    };
    if seam.0.edge_id == pole.edge_id || seam.0.forward == seam.1.forward
        || !solid.edges.iter().any(|edge| edge.id == pole.edge_id && edge.degenerate)
    {
        return None;
    }
    let self_owned = [seam.0.edge_id, pole.edge_id];
    if solid.shells[0].faces.iter().filter(|face| face.id != sphere.id).any(|face| {
        face.loops.iter().flat_map(|lp| &lp.coedges).any(|coedge| self_owned.contains(&coedge.edge_id))
    }) {
        return None;
    }
    Some((rim, self_owned))
}



pub(super) fn same_sphere(surface: &crate::NurbsSurface, origin: Vec3, radius: f64) -> Option<()> {
    let AnalyticSurface::Sphere { frame: new_frame, radius: new_radius } = surface.analytic()? else { return None };
    // The constructor receives the original centre and radius. Recognition
    // recomputes them from the rotated control net within round-off.
    let scale = [origin.x, origin.y, origin.z].into_iter().map(f64::abs).fold(radius, f64::max);
    let expected_roundoff = 16.0 * f64::EPSILON * scale;
    let shift = new_frame.origin.sub(origin);
    if [shift.x, shift.y, shift.z, new_radius - radius].into_iter().any(|d| !d.is_finite() || d.abs() > expected_roundoff) {
        return None;
    }
    Some(())
}

pub(super) fn refit_loop(
    solid: &BrepSolid,
    surface: &crate::NurbsSurface,
    rim: &mut crate::topology::LoopRecord,
) -> Option<()> {
    let consistency = crate::KernelTolerances::for_solid(solid, crate::tolerance::DEFAULT_MODEL).pcurve_consistency;
    for coedge in &mut rim.coedges {
        let edge = solid.edges.iter().find(|edge| edge.id == coedge.edge_id)?;
        let [first, last] = edge.curve.domain().ok()?;
        if [first, last] != [edge.t0, edge.t1] {
            return None;
        }
        let guide = |fraction| {
            let point = edge.curve.evaluate(first + (last - first) * fraction).ok()?;
            let uv = surface.analytic()?.project(&surface, point)?;
            Some([uv.u, uv.v])
        };
        let fit = crate::blend::chain::project_piece_pcurve_within_knot_retry(
            &edge.curve, surface, false, false, Some(&guide), &[],
        ).ok()?;
        // Every point of this positive-weight trim stays away from the
        // replacement chart boundary by the convex hull property.
        if !fit.control_points.iter().all(|p| p.w > 0.0 && p.point().is_ok_and(|p| {
            p.x > 1e-7 && p.x < 1.0 - 1e-7 && p.y > 1e-7 && p.y < 1.0 - 1e-7
        })) {
            return None;
        }
        let [fit_first, fit_last] = fit.domain().ok()?;
        let rail = |t| edge.curve.evaluate(first + (last - first) * (t - fit_first) / (fit_last - fit_first));
        let (miss, standoff, _, _) = crate::blend::track_fit::read_shipped_pcurve(
            surface, &rail, &fit, fit_first, fit_last,
        ).ok()?;
        if !(miss + standoff <= consistency) {
            return None;
        }
        coedge.pcurve = if coedge.forward { fit } else { fit.reversed().ok()? };
    }
    Some(())
}

