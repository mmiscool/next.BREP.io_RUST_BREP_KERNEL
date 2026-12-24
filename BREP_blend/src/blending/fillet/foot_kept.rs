//! A round that runs under a boss (`BREP_FILLET_FOOT_KEPT`, default off).
//!
//! A ball too large for the flat face beside a boss rolls on under the boss.
//! The plain round then takes the material below the boss's foot as well, and
//! leaves the boss standing over a hollow. The round ends at the boss's wall:
//! what lies straight below the foot stays, so the wall runs down to the round.
//!
//! The plain round is built and that column put back. Only for one picked
//! convex edge of a planar face, with a loop of concave edges (the foot) inside
//! the round's reach on the same face; `None` for anything else, and wherever
//! the column is not wholly the body's own material.
use super::analyze::{analyze_edge, edge_and_faces, edge_piece, face_plane_normal, scan_dihedral};
use super::*;
use crate::topology::LoopRecord;

pub(super) fn switch_on() -> bool {
    crate::switch!("BREP_FILLET_FOOT_KEPT", false)
}

const SAMPLES: usize = 16;

fn points(edge: &EdgeRecord) -> Option<Vec<Vec3>> {
    (0..=SAMPLES).map(|k| edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * k as f64 / SAMPLES as f64).ok()).collect()
}

/// How far `p` is from `edge`: its foot on the curve where that is on the
/// edge, else the nearer end.
pub(super) fn distance_to(edge: &EdgeRecord, p: Vec3) -> Option<f64> {
    let away = |t: f64| Some(p.sub(edge.curve.evaluate(t).ok()?).length());
    let ends = away(edge.t0)?.min(away(edge.t1)?);
    let q = crate::project_point_to_curve(&edge.curve, p).ok()?;
    Some(if (edge.t0..=edge.t1).contains(&q.u) { ends.min(q.distance) } else { ends })
}

/// The nearest `foot` comes to the edge `rim`: the best of the samples, then
/// narrowed about it.
fn nearest(foot: &EdgeRecord, rim: &EdgeRecord) -> Option<f64> {
    let away = |t: f64| distance_to(rim, foot.curve.evaluate(t).ok()?);
    let step = (foot.t1 - foot.t0) / SAMPLES as f64;
    let mut best = (foot.t0, f64::INFINITY);
    for k in 0..=SAMPLES {
        let t = foot.t0 + k as f64 * step;
        let d = away(t)?;
        if d < best.1 {
            best = (t, d);
        }
    }
    let (mut low, mut high) = ((best.0 - step).max(foot.t0), (best.0 + step).min(foot.t1));
    for _ in 0..40 {
        let third = (high - low) / 3.0;
        if away(low + third)? < away(high - third)? { high -= third } else { low += third }
    }
    Some(best.1.min(away(0.5 * (low + high))?))
}

/// The column below `foot`, `depth` deep, each side named as the boss's wall above it.
fn column(solid: &BrepSolid, face: &FaceRecord, foot: &LoopRecord, down: Vec3, depth: f64) -> Option<BrepSolid> {
    let mut outline = Vec::with_capacity(foot.coedges.len());
    let mut walls = Vec::with_capacity(foot.coedges.len());
    for coedge in &foot.coedges {
        let (edge, faces) = edge_and_faces(solid, coedge.edge_id).ok()?;
        let piece = edge_piece(&edge.curve, edge.t0, edge.t1)?;
        walls.push((edge.curve.evaluate(0.5 * (edge.t0 + edge.t1)).ok()?, faces.iter().find(|f| f.id != face.id)?.name.clone()));
        outline.push(if coedge.forward { piece } else { piece.reversed().ok()? });
    }
    let mut column = extrude_profile_brep(&outline, down, depth).ok()?;
    let tol = crate::KernelTolerances::for_solid(solid, 1e-7).model;
    for side in column.shells.iter_mut().flat_map(|s| &mut s.faces) {
        let on = |p: Vec3| crate::project_point_to_surface(&side.surface, p).is_ok_and(|q| q.point.sub(p).length() <= tol);
        let across = face_plane_normal(side, walls[0].0).is_ok_and(|(_, n)| n.dot(down).abs() < 0.5);
        if let Some((_, name)) = walls.iter().find(|(p, _)| across && on(*p)) {
            side.name = name.clone();
        }
    }
    Some(column)
}

/// The round of `edge_id` with the material below every foot it runs under put
/// back; `plain` builds the round as it comes.
pub(super) fn build(solid: &BrepSolid, edge_id: u64, radius: f64, plain: impl FnOnce() -> Result<BrepSolid, KernelRefusal>) -> Option<BrepSolid> {
    let profile = scan_dihedral(solid, edge_id).ok()?;
    if !profile.any_convex || profile.any_concave {
        return None;
    }
    let (edge, faces) = edge_and_faces(solid, edge_id).ok()?;
    let cross = analyze_edge(solid, edge_id, radius).ok()?;
    let theta = cross.into_first.dot(cross.into_second).clamp(-1.0, 1.0).acos();
    let reach = radius / (theta * 0.5).tan();
    let rim = points(edge)?;
    let least = crate::Resolution::of(&[solid])?.r;
    let mut feet = Vec::new();
    for face in faces {
        if !matches!(face.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })) {
            continue;
        }
        let down = face_plane_normal(face, rim[0]).ok()?.1.scale(-1.0);
        for foot in face.loops.iter().filter(|l| l.coedges.iter().all(|c| c.edge_id != edge_id)) {
            let concave = foot.coedges.iter().all(|c| scan_dihedral(solid, c.edge_id).is_ok_and(|p| p.any_concave && !p.any_convex));
            if foot.coedges.is_empty() || !concave {
                continue;
            }
            let mut away = f64::INFINITY;
            for coedge in &foot.coedges {
                away = away.min(nearest(solid.edges.iter().find(|e| e.id == coedge.edge_id)?, edge)?);
            }
            // The ball leaves the face at `reach`: this far past the foot it has
            // sunk `under^2 / 2 radius`. Less than the body resolves is no hollow.
            let under = reach - away;
            if under > 0.0 && under * under > 2.0 * radius * least {
                feet.push(column(solid, face, foot, down, reach)?);
            }
        }
    }
    if feet.is_empty() {
        return None;
    }
    let volume = |body: &BrepSolid| crate::solid_mass_properties(body).ok().map(|m| m.volume);
    let join = |a: &BrepSolid, b: &BrepSolid, how| boolean_operation(a, b, how, &BooleanOptions::default()).ok();
    let round = plain().ok()?;
    let before = volume(&round)?;
    let mut kept = round;
    for foot in &feet {
        // Wholly the body's own material, or this is not a boss on solid ground.
        let own = crate::solid_mass_properties(foot).ok()?;
        if (volume(&join(solid, foot, BooleanOperation::Intersect)?)? - own.volume).abs() > least * own.surface_area {
            return None;
        }
        kept = join(&kept, foot, BooleanOperation::Union)?;
    }
    let after = volume(&kept)?;
    if after <= before || after >= volume(solid)? || !kept.validate().is_empty() {
        return None;
    }
    crate::blend::record_count("count.foot_kept", 1);
    Some(kept)
}
