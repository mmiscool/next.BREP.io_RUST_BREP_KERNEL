//! The station fit uses the neighbouring patch past a spoke. Its UV at
//! the finished rail's crossing can still be on that temporary extension.
//! Reproject the rail on the original wall. Clamping U alone leaves the
//! other coordinate at the wrong point along the spoke.
use super::*;

/// At a spoke the station fit can end either beyond the patch or short
/// of the 3D crossing. Check both errors in space. Only U was extended.
fn misses_spoke(
    surface: &NurbsSurface,
    edge: &EdgeRecord,
    coedge: &CoedgeRecord,
    r: f64,
) -> Option<bool> {
    let [a, b] = surface.domain_u().ok()?;
    let [c, d] = surface.domain_v().ok()?;
    for t in [edge.t0, edge.t1] {
        let [u, v] = crate::blend::stations::edge_uv_on_face(coedge, edge, t).ok()?;
        let boundary = u.clamp(a, b);
        let beyond = if boundary == u {
            0.
        } else {
            let du = surface.derivatives(boundary, v.clamp(c, d), 1).ok()?[1][0];
            (u - boundary).abs() * du.length()
        };
        let rail = edge.curve.evaluate(t).ok()?;
        let gap = surface.evaluate_extended(u, v).ok()?.sub(rail).length();
        if beyond > r || gap > r {
            return Some(!surface.closed_directions().ok()?.0);
        }
    }
    Some(false)
}

pub(super) fn on_original_walls(
    source: &BrepSolid,
    body: &BrepSolid,
    walls: [u64; 2],
) -> Option<BrepSolid> {
    let r = crate::Resolution::of(&[source])?.r;
    let mut candidate = body.clone();
    let mut changed = false;
    for face in candidate.shells.iter_mut().flat_map(|s| &mut s.faces) {
        if !walls.contains(&face.id) {
            continue;
        }
        let surface = &face.surface;
        for coedge in face.loops.iter_mut().flat_map(|l| &mut l.coedges) {
            if source.edges.iter().any(|e| e.id == coedge.edge_id) {
                continue;
            }
            let edge = body.edges.iter().find(|e| e.id == coedge.edge_id)?;
            if !misses_spoke(surface, edge, coedge, r)? {
                continue;
            }
            chamfer_join::refit_wall_trim(edge, surface, coedge, r)?;
            // Positive weights put the entire trim inside its control hull.
            let [a, b] = surface.domain_u().ok()?;
            let [c, d] = surface.domain_v().ok()?;
            if !coedge.pcurve.control_points.iter().all(|p| {
                p.w > 0. && (a..=b).contains(&(p.x / p.w)) && (c..=d).contains(&(p.y / p.w))
            }) {
                return None;
            }
            changed = true;
        }
    }
    (changed && candidate.validate().is_empty()).then_some(candidate)
}
