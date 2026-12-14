//! A straight convex round can swallow an entire void. Trimming just
//! the two supports and end faces can then strand a cavity shell or
//! leave the bore's loops outside the ends. Subtract the exact wedge
//! so the boolean classifies the void along with the removed material.
use super::*;

pub(super) fn round(solid: &BrepSolid, pick: Vec3, radius: f64, name: Option<&str>) -> Option<BrepSolid> {
    if solid.shells.len() == 1 && solid.genus == 0 {
        return None;
    }
    let id = edges::resolve_edge_by_point(solid, pick).ok()?;
    let cross = analyze_edge(solid, id, radius).ok()?;
    let EdgePath::Straight { direction, length } = cross.path else { return None };
    if !cross.convex || cross.into_first.dot(cross.into_second).abs() > 1e-9 {
        return None;
    }
    let (edge, mates) = analyze::edge_and_faces(solid, id).ok()?;
    let [first, second] = mates.as_slice() else { return None };
    let at = |vertex| {
        let incident: Vec<_> = solid.edges.iter()
            .filter(|e| e.start_vertex_id == vertex || e.end_vertex_id == vertex)
            .map(|e| e.id)
            .collect();
        let mut others = solid.shells.iter().flat_map(|s| &s.faces).filter(|f| {
            f.id != first.id && f.id != second.id
                && f.loops.iter().flat_map(|l| &l.coedges).any(|c| incident.contains(&c.edge_id))
        });
        let face = others.next()?;
        let crate::AnalyticSurface::Plane { u_dir, v_dir, .. } = face.surface.analytic()? else { return None };
        let normal = u_dir.cross(*v_dir).normalized().ok()?;
        (others.next().is_none() && normal.cross(direction).length() < 1e-9).then_some(face)
    };
    let ends = [at(edge.start_vertex_id)?, at(edge.end_vertex_id)?];

    // The tangent at the middle of the arc bounds a triangle strictly
    // in the cut. Its three half-planes contain the entire positive-
    // weight surface whenever they contain its control net.
    let bar = crate::KernelTolerances::default().model;
    let within = |face: &FaceRecord, enclosed: bool| {
        face.surface.control_points.iter().flatten().all(|p| {
            let Ok(point) = p.point() else { return false };
            let d = point.sub(cross.start);
            let (x, y, t) = (d.dot(cross.into_first), d.dot(cross.into_second), d.dot(direction));
            p.w > 0.0 && x > bar && y > bar && x + y < (2.0 - std::f64::consts::SQRT_2) * radius - bar
                && (!enclosed || (t > bar && t < length - bar))
        })
    };
    let cavity = solid.shells.iter().any(|shell| {
        shell.faces.iter().all(|f| within(f, true))
            && crate::mass_properties::shell_signed_volume(shell).is_ok_and(|v| v < 0.0)
    });
    // A through bore has one continuous wall carrying a complete
    // loop on each end. The carrier may extend past the ends. A ring
    // strictly inside the triangle cannot enclose the picked corner,
    // hence is an inner loop regardless of its index.
    let bore = || {
        solid.shells.iter().flat_map(|s| &s.faces).any(|wall| {
            within(wall, false) && ends.iter().all(|end| {
                end.loops.len() > 1 && end.loops.iter().any(|ring| {
                    !ring.coedges.is_empty() && ring.coedges.iter().all(|c| {
                        wall.loops.iter().flat_map(|l| &l.coedges).any(|co| co.edge_id == c.edge_id)
                    })
                })
            })
        })
    };
    if !cavity && !bore() {
        return None;
    }
    let _operation = crate::blend::BlendOperation::enter();
    check_support_extent(solid, id, radius, "fillet_edges").ok()?;
    let profile = tool::cross_section_profile(&cross, radius, false).ok()?;
    let cutter = tool::build_exact_tool(&cross, &profile, 0.0, ToolEnds::default(), name).ok()?;
    let result = tool::apply_tool_exact(solid, &cutter, true).ok()?;
    if result.shells.iter().flat_map(|s| &s.faces).any(|f| f.name.as_deref().is_some_and(|n| n.starts_with(CUTTER_SCAFFOLD_NAME))) {
        return None;
    }
    edges::refuse_invalid_result(&result, "fillet_edges").ok()?;
    // The boolean numbers its faces afresh. A new wall can inherit
    // the number of the bore it removed, which would skip the wall in
    // the interference scan. Give new carriers distinct numbers for
    // that scan alone, leaving the result's topology and names intact.
    let mut scan = result.clone();
    let original = || solid.shells.iter().flat_map(|s| &s.faces);
    let mut next = original().chain(result.shells.iter().flat_map(|s| &s.faces)).map(|f| f.id).max()?;
    for face in scan.shells.iter_mut().flat_map(|s| &mut s.faces) {
        if !original().any(|old| old.surface.content_key() == face.surface.content_key()) {
            next = next.checked_add(1)?;
            face.id = next;
        }
    }
    analyze::check_blend_interference(solid, &scan, &[id], "fillet_edges").ok()?;
    analyze::check_loop_nesting(&result, solid, "fillet_edges").ok()?;
    check_face_senses(&result, solid, "fillet_edges").ok()?;
    let body = crate::accept_sound(result, "fillet_edges").ok()?;
    if crate::debug_flag!("BREP_DEBUG_WEDGE_VOID") {
        eprintln!("wedge cut: edge {id}, radius {radius}, enclosed {cavity}");
    }
    Some(body)
}
