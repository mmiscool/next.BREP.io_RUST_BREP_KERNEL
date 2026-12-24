//! A fully selected convex polyhedron with a positive, thin core can be
//! rounded directly when the corner-station tolerance would collapse its
//! blend strips. The solid held by the rolling balls is the parallel body
//! of the polyhedron defined by the inward-shifted support planes. A core
//! that lost a face to the shift is `convex_core_reduced`'s to admit.

use brep_construction::solid_sweep_caps::polyhedron_of_planes;
use rustc_hash::FxHashMap as HashMap;

use crate::{AnalyticSurface, BrepSolid, FaceRecord, Vec3};

pub(super) fn recover(
    solid: &BrepSolid,
    selected: &[u64],
    edge_names: Option<&[String]>,
    radius: f64,
    name: Option<&str>,
    corner_name: impl Fn(&[usize]) -> Option<String>,
) -> Option<BrepSolid> {
    if !crate::switch!("BREP_FILLET_CONVEX_CORE", true) || !solid.kind.is_solid() || solid.genus != 0
        || selected.len() != solid.edges.len()
    {
        return None;
    }
    let [shell] = solid.shells.as_slice() else { return None };
    if shell.faces.len() > 32 || !solid.validate().is_empty() {
        return None;
    }
    let origin = solid.vertices.first()?.point;
    let scale = solid.vertices.iter().map(|v| v.point.sub(origin).length()).fold(radius, f64::max);
    let tolerance = (1e-9 * scale).max(1e-10);
    let planes = shell.faces.iter().map(|face| outward_plane(face, origin)).collect::<Option<Vec<_>>>()?;
    let (vertices, sides) = polyhedron_of_planes(&planes).ok()?;
    if sides.len() != planes.len() || vertices.len() != solid.vertices.len() {
        return None;
    }
    let points: HashMap<_, _> = solid.vertices.iter().map(|v| (v.id, v.point.sub(origin))).collect();
    let mut edge_faces: HashMap<u64, Vec<usize>> = HashMap::default();
    let mut edge_starts = HashMap::default();
    for edge in &solid.edges {
        let (start, end) = (*points.get(&edge.start_vertex_id)?, *points.get(&edge.end_vertex_id)?);
        let direction = end.sub(start).normalized().ok()?;
        let on_edge = |p: Vec3| p.sub(origin).sub(start).cross(direction).length() <= tolerance;
        if edge.degenerate || !edge.curve.straight_segment(tolerance).is_some_and(|(a, b)| on_edge(a) && on_edge(b)) {
            return None;
        }
        edge_starts.insert(edge.id, (start, end));
    }
    // Every source face must be the corresponding hull facet with the same
    // corners. A planar shell with a notch, hole or split facet declines.
    for (i, face) in shell.faces.iter().enumerate() {
        let walk = &face.loops[0].coedges;
        let side = &sides[i];
        if walk.len() != side.len() {
            return None;
        }
        for coedge in walk {
            let &(start, end) = edge_starts.get(&coedge.edge_id)?;
            let p = if coedge.forward { start } else { end };
            if !side.iter().any(|&index| vertices[index].sub(p).length() <= tolerance) {
                return None;
            }
            edge_faces.entry(coedge.edge_id).or_default().push(i);
        }
    }
    let mut picks_by_faces = HashMap::default();
    for (i, id) in selected.iter().enumerate() {
        let &[first, second] = edge_faces.get(id)?.as_slice() else { return None };
        if picks_by_faces.insert([first, second], i).is_some() {
            return None;
        }
    }

    let inset: Vec<_> = planes.iter().map(|&(normal, level)| (normal, level - radius)).collect();
    let (centres, facets) = polyhedron_of_planes(&inset).ok()?;
    let reduced = super::convex_core_reduced::enabled();
    if !reduced && (facets.len() != planes.len() || centres.len() != vertices.len()) {
        return None;
    }
    let centre = centres.iter().fold(Vec3::default(), |sum, &p| sum.add(p)).scale(1.0 / centres.len() as f64);
    // The core must hold a point a full model identity tolerance from
    // every plane. If the tolerance bands of opposite faces overlap,
    // sewing can identify them in one placement and separate them in another.
    let clearance = tolerance.max(crate::tolerance::DEFAULT_MODEL);
    if inset.iter().any(|(normal, level)| level - normal.dot(centre) <= clearance) {
        return None;
    }
    if reduced && !super::convex_core_reduced::resolved(&centres, &facets, clearance) {
        return None;
    }
    let core = crate::make_polyhedron_brep(&centres, &facets).ok()?;
    let (mut rounded, images) = crate::blend::convex_parallel::convex_polyhedron_parallel(&core, radius).ok()??;
    let [rounded_shell] = rounded.shells.as_mut_slice() else { return None };

    // Attribute each planar face by its original support plane. A cylinder
    // shares one rail with each of the two planes at its originating edge.
    let mut rails = HashMap::default();
    let mut next_face = shell.faces.iter().map(|face| face.id).max()?;
    let mut supports = Vec::with_capacity(planes.len());
    for (face, image) in rounded_shell.faces.iter_mut().zip(images.iter()) {
        if image.is_none() {
            next_face = next_face.checked_add(1)?;
            face.id = next_face;
            continue;
        }
        let (normal, level) = outward_plane(face, Vec3::default())?;
        let index = planes.iter().position(|&(n, d)| normal.dot(n) > 1.0 - 1e-12 && (d - level).abs() <= tolerance)?;
        if supports.contains(&index) {
            return None;
        }
        supports.push(index);
        face.id = shell.faces[index].id;
        face.name.clone_from(&shell.faces[index].name);
        for coedge in &face.loops[0].coedges {
            rails.insert(coedge.edge_id, index);
        }
    }
    let mut walls = HashMap::default();
    let mut unpicked = Vec::new();
    for (index, (face, image)) in rounded_shell.faces.iter_mut().zip(images.iter()).enumerate() {
        if image.is_some() {
            continue;
        }
        let mut supports: Vec<_> = face.loops.iter().flat_map(|lp| &lp.coedges)
            .filter_map(|coedge| rails.get(&coedge.edge_id).copied()).collect();
        if supports.is_empty() {
            continue;
        }
        supports.sort_unstable();
        let [first, second] = supports[..] else { return None };
        let Some(pick) = picks_by_faces.remove(&[first, second]) else {
            if !reduced {
                return None;
            }
            unpicked.push((index, [first, second]));
            continue;
        };
        face.name = super::edges::per_edge_name(edge_names, name, pick).map(str::to_owned);
        for coedge in face.loops.iter().flat_map(|lp| &lp.coedges) {
            walls.insert(coedge.edge_id, pick);
        }
    }
    if !reduced && !picks_by_faces.is_empty() {
        return None;
    }
    for (index, supports) in unpicked {
        rounded_shell.faces[index].name = corner_name(&super::convex_core_reduced::replaced_picks(&picks_by_faces, supports));
    }
    for (face, image) in rounded_shell.faces.iter_mut().zip(images.iter()) {
        if image.is_none() && face.loops.iter().flat_map(|lp| &lp.coedges).all(|coedge| !rails.contains_key(&coedge.edge_id)) {
            let adjacent: Vec<_> = face.loops.iter().flat_map(|lp| &lp.coedges)
                .filter_map(|coedge| walls.get(&coedge.edge_id).copied()).collect();
            face.name = corner_name(&adjacent);
        }
    }

    rounded.id = solid.id;
    rounded_shell.id = shell.id;
    let rounded = crate::recentre::translate_solid(&rounded, origin).ok()?;
    if !rounded.validate().is_empty() {
        return None;
    }
    let entry = "fillet_edges";
    super::analyze::check_loop_self_crossings(&rounded, entry).ok()?;
    super::analyze::check_blend_wall_loops(&rounded, entry).ok()?;
    super::analyze::check_closure(&rounded, solid, entry).ok()?;
    super::analyze::check_face_senses(&rounded, solid, entry).ok()?;
    super::analyze::check_loop_nesting(&rounded, solid, entry).ok()?;
    crate::soundness::census::profile_operation(&rounded, &[solid], None, entry);
    let rounded = crate::accept_sound(rounded, entry).ok()?;
    crate::blend::record_count("count.fillet.convex_core", 1);
    Some(rounded)
}

fn outward_plane(face: &FaceRecord, reference: Vec3) -> Option<(Vec3, f64)> {
    if face.loops.len() != 1 {
        return None;
    }
    let AnalyticSurface::Plane { origin, u_dir, v_dir, .. } = face.surface.analytic()? else {
        return None;
    };
    let normal = u_dir.cross(*v_dir).normalized().ok()?;
    let normal = if face.same_sense { normal } else { normal.scale(-1.0) };
    Some((normal, normal.dot(origin.sub(reference))))
}
