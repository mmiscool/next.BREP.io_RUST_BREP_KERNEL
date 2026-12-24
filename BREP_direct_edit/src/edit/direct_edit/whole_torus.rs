//! Deleting everything that is not the TORUS a body keeps.
//!
//! A ring with a boss on it, a pocket in it or a hole drilled into it: when
//! every face the delete keeps lies on one ring torus, facing out, and every
//! opening the delete leaves in them closes up on that torus (its boundary
//! winds neither round the axis nor round the tube), the torus carried on
//! across the openings is the healed body, whole. It is built directly.
//!
//! The openings may run over the kept faces' own cuts, however many pieces the
//! torus is in: nothing here reads a face's boundary one side at a time.
//!
//! Anything else is not this lane's: a second carrier among the kept faces, an
//! opening that goes round the ring (a cut ring, a pipe bend's ends), a spindle
//! torus, a second shell. The lane then declines and the delete's refusal
//! stands.
//!
//! The healed face takes the id and name of the kept face with the smallest
//! id. Edges, coedges, loops and vertices are new, numbered past the body's
//! own.
use crate::analytic_surface::{AnalyticSurface, RevolutionFrame};
use crate::topology::EdgeRecord;
use crate::{make_torus_brep, BrepSolid, FaceRecord, Vec3};
use std::collections::{HashMap, HashSet};

/// `BREP_DELETE_ON_WHOLE_TORUS`: the lane, off by default.
fn whole_torus_on() -> bool {
    crate::switch!("BREP_DELETE_ON_WHOLE_TORUS", false)
}

/// The torus `face` lies on, if its carrier is one.
fn torus_of(face: &FaceRecord) -> Option<(&RevolutionFrame, f64, f64)> {
    match face.surface.analytic()? {
        AnalyticSurface::Torus { frame, major_radius, minor_radius } => Some((frame, *major_radius, *minor_radius)),
        _ => None,
    }
}

/// The turns from `from` to `to`, two directions given as (cos, sin) pairs,
/// in (−π, π].
fn turned(from: [f64; 2], to: [f64; 2]) -> f64 {
    (from[0] * to[1] - from[1] * to[0]).atan2(from[0] * to[0] + from[1] * to[1])
}

/// The healed body when the delete of `face_ids` leaves one whole torus;
/// `None` (decline) otherwise.
pub(super) fn heal_to_whole_torus(solid: &BrepSolid, face_ids: &[u64]) -> Option<BrepSolid> {
    if !whole_torus_on() || solid.shells.len() != 1 || !matches!(solid.kind, crate::BodyKind::Solid) || !solid.cells.is_empty() {
        return None;
    }
    let tolerance = 1e-9 * crate::solid_scale(solid).max(1.0);
    let selected: HashSet<u64> = face_ids.iter().copied().collect();
    let kept: Vec<&FaceRecord> = solid.shells[0].faces.iter().filter(|face| !selected.contains(&face.id)).collect();
    if kept.is_empty() || kept.len() + selected.len() != solid.shells[0].faces.len() {
        return None;
    }
    // One ring torus carries every kept face, each facing out of its tube.
    let (frame, major, minor) = torus_of(kept[0])?;
    let (centre, axis, x) = (frame.origin, frame.axis, frame.x_axis);
    let y = axis.cross(x);
    if !(minor > tolerance && major - minor > tolerance) {
        return None;
    }
    // A point's direction round the axis, and round the tube from its middle.
    let place = |point: Vec3| -> ([f64; 2], [f64; 2]) {
        let d = point.sub(centre);
        let (a, b) = (d.dot(x), d.dot(y));
        ([a, b], [a.hypot(b) - major, d.dot(axis)])
    };
    for face in &kept {
        let (other, their_major, their_minor) = torus_of(face)?;
        if other.origin.sub(centre).length() > tolerance
            || other.axis.cross(axis).length() > 1e-12
            || (their_major - major).abs() > tolerance
            || (their_minor - minor).abs() > tolerance
        {
            return None;
        }
        let ([u0, u1], [v0, v1]) = (face.surface.domain_u().ok()?, face.surface.domain_v().ok()?);
        let (u, v) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let (point, normal) = (face.surface.evaluate(u, v).ok()?, face.surface.normal(u, v).ok()?);
        let (round, tube) = place(point);
        let out = x.scale(round[0]).add(y.scale(round[1])).normalized().ok()?.scale(tube[0]).add(axis.scale(tube[1]));
        if (normal.dot(out) > 0.0) != face.same_sense {
            return None;
        }
    }
    // The openings' edges: a kept face on one side, a deleted one on the other,
    // each run the way the kept face's loop runs it.
    let mut uses: HashMap<u64, Vec<(bool, bool)>> = HashMap::new();
    for face in &solid.shells[0].faces {
        for coedge in face.loops.iter().flat_map(|record| &record.coedges) {
            uses.entry(coedge.edge_id).or_default().push((selected.contains(&face.id), coedge.forward));
        }
    }
    let mut leaving: HashMap<u64, Vec<(&EdgeRecord, bool)>> = HashMap::new();
    let mut open = 0usize;
    for edge in &solid.edges {
        let Some([(first, a), (second, b)]) = uses.get(&edge.id).map(Vec::as_slice) else { continue };
        if first == second {
            continue;
        }
        let forward = if *first { *b } else { *a };
        leaving.entry(if forward { edge.start_vertex_id } else { edge.end_vertex_id }).or_default().push((edge, forward));
        open += 1;
    }
    if open == 0 {
        return None;
    }
    // Each circuit of them winds round neither the axis nor the tube. A vertex
    // two of them leave (openings touching at a point) is declined.
    if leaving.values().any(|edges| edges.len() != 1) {
        return None;
    }
    while let Some(&start) = leaving.keys().min() {
        let mut at = start;
        let (mut about_axis, mut about_tube) = (0.0, 0.0);
        loop {
            let (edge, forward) = leaving.remove(&at)?.pop()?;
            const STEPS: usize = 64;
            let mut last: Option<([f64; 2], [f64; 2])> = None;
            for k in 0..=STEPS {
                let s = k as f64 / STEPS as f64;
                let s = if forward { s } else { 1.0 - s };
                let here = place(edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * s).ok()?);
                if let Some(before) = last {
                    let (p, q) = (turned(before.0, here.0), turned(before.1, here.1));
                    // Too long a step to say which way round it went.
                    if p.abs() > 1.0 || q.abs() > 1.0 {
                        return None;
                    }
                    about_axis += p;
                    about_tube += q;
                }
                last = Some(here);
            }
            at = if forward { edge.end_vertex_id } else { edge.start_vertex_id };
            if at == start {
                break;
            }
        }
        if about_axis.abs() > 1.0 || about_tube.abs() > 1.0 {
            return None;
        }
    }
    let mut healed = make_torus_brep(centre, axis, major, minor).ok()?;
    let [face] = healed.shells[0].faces.as_mut_slice() else { return None };
    let source = kept.iter().min_by_key(|face| face.id)?;
    face.id = source.id;
    face.name = source.name.clone();
    super::flat_on_round::number_past(&mut healed, solid);
    healed.validate().is_empty().then_some(healed)
}
