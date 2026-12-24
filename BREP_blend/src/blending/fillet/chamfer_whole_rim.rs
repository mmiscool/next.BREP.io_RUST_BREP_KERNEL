//! A chamfer round the whole rim of a flat face, built as one group
//! (`BREP_CHAMFER_WHOLE_RIM`, default off).
//!
//! Cut one edge at a time, each chamfer has to end on what the one before it
//! left, and a cylinder's chamfer ending on a flat's has no crossing to end at.
//! Where every wall is square to the face, equal setbacks are the contacts of a
//! ball of that radius, so the group chamfer is the same chamfer: the face
//! drawn in by the distance, and each wall lowered by it. Asked after a refusal,
//! and where the body built edge by edge lost something else, for whole loops
//! of one planar face with no reentrant corner.
//!
//! Some of those refusals are deliberate (a chamfer that takes the whole of its
//! neighbour), so the body is kept only when what it lost is what the chamfer
//! takes, read without building anything ([`taken`]).
use super::*;
use crate::fillet::analyze::{edge_and_faces, face_plane_normal, scan_dihedral};

const SAMPLES: usize = 8;

/// The least part of [`taken`] by which what a kept body lost may differ from it.
const MISMATCH: f64 = 1e-6;

/// The integral of `f` over `[low, high]` by Simpson's rule, halved where it is
/// not yet settled: the strips narrow in a short stretch beside each corner.
fn adaptive(f: &dyn Fn(f64) -> Option<f64>, low: f64, high: f64) -> Option<f64> {
    const PANELS: usize = 16;
    let step = (high - low) / PANELS as f64;
    let mut open = Vec::new();
    let mut size = 0.0;
    for k in 0..PANELS {
        let (a, b) = (low + k as f64 * step, low + (k + 1) as f64 * step);
        let [fa, fm, fb] = [f(a)?, f(0.5 * (a + b))?, f(b)?];
        size += (fa + 4.0 * fm + fb).abs() * step / 6.0;
        open.push((a, b, [fa, fm, fb], 0));
    }
    let mut total = 0.0;
    while let Some((a, b, [fa, fm, fb], depth)) = open.pop() {
        let mid = 0.5 * (a + b);
        let (fl, fr) = (f(0.5 * (a + mid))?, f(0.5 * (mid + b))?);
        let whole = (b - a) / 6.0 * (fa + 4.0 * fm + fb);
        let halves = (b - a) / 12.0 * (fa + 4.0 * fl + 2.0 * fm + 4.0 * fr + fb);
        if depth >= 24 || (halves - whole).abs() <= 1e-9 * size {
            total += halves;
        } else {
            open.push((a, mid, [fa, fl, fm], depth + 1));
            open.push((mid, b, [fm, fr, fb], depth + 1));
        }
    }
    Some(total)
}

/// The volume an equal chamfer of `d` takes along the picked loops: at a point
/// of the face a distance `t < d` from the rim the chamfer is `d - t` deep. Each
/// place along an edge carries the points nearest to it, out along its inward
/// normal until another edge is nearer, where the strip narrows by the
/// edge's own bending.
fn taken(solid: &BrepSolid, face: &FaceRecord, picks: &[u64], d: f64) -> Option<f64> {
    let coedges: Vec<_> = face.loops.iter().flat_map(|l| &l.coedges).filter(|c| picks.contains(&c.edge_id)).collect();
    let edges: Vec<&EdgeRecord> = coedges.iter().map(|c| solid.edges.iter().find(|e| e.id == c.edge_id)).collect::<Option<_>>()?;
    let mut total = 0.0;
    for (index, coedge) in coedges.iter().enumerate() {
        let edge = edges[index];
        // The part of the integral carried by a unit of the edge's parameter at `s`.
        let strip = |s: f64| -> Option<f64> {
            let [at, first, second] = edge.curve.derivatives_small(s, 2).ok()?;
            let up = face_plane_normal(face, at).ok()?.1;
            let speed = first.length();
            let inward = up.cross(first.scale(if coedge.forward { 1.0 } else { -1.0 })).normalized().ok()?;
            let bend = second.dot(inward) / (speed * speed);
            let owned = |t: f64| t * bend <= 1.0 && edges.iter().enumerate().all(|(other, e)| other == index || crate::fillet::foot_kept::distance_to(e, at.add(inward.scale(t))).is_some_and(|away| away >= t * (1.0 - 1e-9)));
            let mut far = d;
            if !owned(d) {
                let mut near = 0.0;
                for _ in 0..40 {
                    let mid = 0.5 * (near + far);
                    if owned(mid) { near = mid } else { far = mid }
                }
            }
            // The integral of (d - t)(1 - bend t) from the rim to `far`.
            Some((d * far - (1.0 + bend * d) * far * far / 2.0 + bend * far.powi(3) / 3.0) * speed)
        };
        total += adaptive(&strip, edge.t0, edge.t1)?;
    }
    Some(total)
}

/// The picked edges and their face, when they are whole loops of one planar face, each square
/// to its wall and convex, with no corner turning into the face.
fn rim<'a>(solid: &'a BrepSolid, points: &[Vec3]) -> Option<(&'a FaceRecord, Vec<u64>)> {
    let picks: Vec<u64> = points.iter().map(|p| resolve_edge_by_point(solid, *p).ok()).collect::<Option<_>>()?;
    let (_, faces) = edge_and_faces(solid, *picks.first()?).ok()?;
    faces.into_iter().find_map(|face| {
        if !matches!(face.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })) {
            return None;
        }
        let loops: Vec<_> = face.loops.iter().filter(|l| l.coedges.iter().any(|c| picks.contains(&c.edge_id))).collect();
        let on_rim = |id: &u64| loops.iter().any(|l| l.coedges.iter().any(|c| c.edge_id == *id));
        if !picks.iter().all(on_rim) {
            return None;
        }
        for l in &loops {
            let mut ends = Vec::with_capacity(l.coedges.len());
            let mut up = None;
            for coedge in &l.coedges {
                if !picks.contains(&coedge.edge_id) {
                    return None;
                }
                let profile = scan_dihedral(solid, coedge.edge_id).ok()?;
                if !profile.any_convex || profile.any_concave {
                    return None;
                }
                let (edge, sides) = edge_and_faces(solid, coedge.edge_id).ok()?;
                let wall = sides.iter().find(|f| f.id != face.id)?;
                for k in 0..=SAMPLES {
                    let at = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * k as f64 / SAMPLES as f64).ok()?;
                    let (cap, side) = (face_plane_normal(face, at).ok()?.1, face_plane_normal(wall, at).ok()?.1);
                    if cap.dot(side).abs() > 1e-9 {
                        return None;
                    }
                    up = Some(cap);
                }
                let along = |t: f64| edge.curve.derivatives_small(t, 1).ok()?[1].normalized().ok();
                let (a, b) = (along(edge.t0)?, along(edge.t1)?);
                ends.push(if coedge.forward { (a, b) } else { (b.scale(-1.0), a.scale(-1.0)) });
            }
            let up = up?;
            for k in 0..ends.len() {
                let (into, out) = (ends[k].1, ends[(k + 1) % ends.len()].0);
                if into.cross(out).dot(up) < -1e-7 || into.dot(out) < -1.0 + 1e-7 {
                    return None;
                }
            }
        }
        Some((face, picks.clone()))
    })
}

/// Whether `built` lost what the chamfer of `picks`, whole loops of `face`, takes.
fn proved(solid: &BrepSolid, face: &FaceRecord, picks: &[u64], a: f64, built: &BrepSolid) -> Option<bool> {
    let volume = |body: &BrepSolid| crate::solid_mass_properties(body).ok().map(|m| m.volume);
    let (lost, want) = (volume(solid)? - volume(built)?, taken(solid, face, picks, a)?);
    // The chamfer's wall (`2 want / a`, or a little more) out of place by what the body resolves.
    let resolved = 2.0 * crate::Resolution::of(&[solid])?.r / a;
    Some((lost - want).abs() <= MISMATCH.max(resolved) * want)
}

pub(super) fn retry(solid: &BrepSolid, points: &[Vec3], names: Option<&[String]>, [a, b]: [f64; 2], name: Option<&str>) -> Option<BrepSolid> {
    if a != b || points.len() < 2 {
        return None;
    }
    let (face, picks) = rim(solid, points)?;
    let whole = group(solid, face, &picks, points, names, a, name)?;
    crate::blend::record_count("count.chamfer_whole_rim.retried", 1);
    Some(whole)
}

/// The group chamfer where `built`, one edge at a time, is not the chamfer: a
/// cylinder's arc cut in two at its seam ends one of its chamfers in the
/// other's place and leaves a flat cap standing, and a square block's top
/// chamfered to its middle loses the wrong pieces.
pub(super) fn instead(solid: &BrepSolid, points: &[Vec3], names: Option<&[String]>, [a, b]: [f64; 2], name: Option<&str>, built: &BrepSolid) -> Option<BrepSolid> {
    if a != b || points.len() < 2 {
        return None;
    }
    let (face, picks) = rim(solid, points)?;
    crate::blend::record_count("count.chamfer_whole_rim.asked", 1);
    if proved(solid, face, &picks, a, built)? {
        return None;
    }
    let whole = group(solid, face, &picks, points, names, a, name)?;
    crate::blend::record_count("count.chamfer_whole_rim.replaced", 1);
    Some(whole)
}

/// The rim chamfered as one group, when that is proved.
fn group(solid: &BrepSolid, face: &FaceRecord, picks: &[u64], points: &[Vec3], names: Option<&[String]>, a: f64, name: Option<&str>) -> Option<BrepSolid> {
    for id in picks {
        crate::fillet::chamfer_extent::check_chamfer_extent(solid, *id, [a, a], "chamfer_edges_asymmetric").ok()?;
    }
    let built = fillet_edges(solid, points, names, a, true, name).ok()?;
    if !built.validate().is_empty() || !proved(solid, face, picks, a, &built)? {
        return None;
    }
    Some(built)
}
