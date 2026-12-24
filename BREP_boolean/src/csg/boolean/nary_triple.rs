//! Triple points of an n-ary imprint. Each operand pair is imprinted on its
//! own, so a point where three operands' surfaces meet is a vertex of none of
//! them: the box face's ring of one hole and of its overlapping neighbour
//! cross there, and the two holes' own section (their walls' meeting line)
//! pierces the face there, while every piece runs through it whole. The face
//! arrangement then found the rings' crossing from their polylines. At the
//! 2.6° the two circles meet at, the chord error is magnified twentyfold
//! along the curves, and the crossing landed 1.4e-3 short of the lens tip.
//! A sliver between the two arcs was left, its edge on one circle and its
//! trim on the other (booleans/patterns/holes-packed-tight: trims 1.8e-4 off,
//! volume 5.1e-7 off). Here every two pieces of different pairs that share a
//! support face are intersected exactly, and every piece through a crossing
//! is split there at one shared vertex.
//! On any doubt the imprint is left as it was.
use crate::imprint::{FacePcurve, ImprintPieceRecord, ImprintVertex};
use crate::{BrepSolid, NurbsCurve, Vec3};
use rustc_hash::FxHashMap as HashMap;

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_NARY_TRIPLE_POINTS", true)
}

/// The pieces' imprint, split at their triple points. Returns `None` (and
/// the caller keeps its records) when there is nothing to split or any split
/// cannot be made exactly.
pub(super) fn split_at_triple_points(
    operands: &[BrepSolid],
    vertices: &[ImprintVertex],
    pieces: &[ImprintPieceRecord],
    by_face: &HashMap<(u8, u64), Vec<u64>>,
    next_vertex_id: u64,
    next_piece_id: u64,
) -> Option<(Vec<ImprintVertex>, Vec<ImprintPieceRecord>, HashMap<(u8, u64), Vec<u64>>)> {
    if !enabled() || operands.len() < 3 {
        return None;
    }
    let r = crate::imprint::loopback::working_resolution()?;
    let points: HashMap<u64, Vec3> = vertices.iter().map(|v| (v.id, v.point)).collect();
    let operands_of = |piece: &ImprintPieceRecord| {
        let [a, b] = piece.support_faces;
        (a.operand.min(b.operand), a.operand.max(b.operand))
    };
    let boxes: Vec<_> = pieces.iter().map(|piece| control_box(&piece.curve, r)).collect();
    // Crossings, each a point and the pieces (index, parameter) through it.
    let mut crossings: Vec<(Vec3, Vec<(usize, f64)>)> = Vec::new();
    for i in 0..pieces.len() {
        for j in (i + 1)..pieces.len() {
            let (p, q) = (&pieces[i], &pieces[j]);
            if p.shared_edge.is_some() || q.shared_edge.is_some() || operands_of(p) == operands_of(q) {
                continue;
            }
            if !p.support_faces.iter().any(|key| q.support_faces.contains(key)) {
                continue;
            }
            if !overlap(&boxes[i], &boxes[j]) {
                continue;
            }
            let hits = crate::intersect_curves(&p.curve, &q.curve, r).ok()?;
            for hit in hits {
                if hit.tangential || !(hit.gap <= r) {
                    return None;
                }
                let inside = |piece: &ImprintPieceRecord, t: f64| {
                    let margin = 1e-9 * (piece.t1 - piece.t0).abs();
                    t > piece.t0 + margin && t < piece.t1 - margin
                };
                // A crossing at both pieces' ends is a junction already.
                let at_end = |piece: &ImprintPieceRecord| {
                    [piece.start_vertex_id, piece.end_vertex_id]
                        .iter()
                        .filter_map(|id| points.get(id))
                        .any(|end| end.sub(hit.point).length() <= r)
                };
                let (pi, qi) = (inside(p, hit.s) && !at_end(p), inside(q, hit.t) && !at_end(q));
                if !(pi || qi) {
                    continue;
                }
                let slot = match crossings.iter().position(|(x, _)| x.sub(hit.point).length() <= r) {
                    Some(slot) => slot,
                    None => {
                        crossings.push((hit.point, Vec::new()));
                        crossings.len() - 1
                    }
                };
                let through = &mut crossings[slot].1;
                for (index, t, interior) in [(i, hit.s, pi), (j, hit.t, qi)] {
                    if interior && !through.iter().any(|(k, _)| *k == index) {
                        through.push((index, t));
                    }
                }
            }
        }
    }
    if crossings.is_empty() {
        return None;
    }
    let mut vertices = vertices.to_vec();
    let mut next_vertex = next_vertex_id;
    let mut cuts: HashMap<usize, Vec<(f64, u64)>> = HashMap::default();
    for (point, through) in &crossings {
        let id = next_vertex;
        next_vertex += 1;
        vertices.push(ImprintVertex { id, point: *point });
        for &(index, t) in through {
            cuts.entry(index).or_default().push((t, id));
        }
    }
    let mut out = Vec::with_capacity(pieces.len() + 2 * cuts.len());
    let mut renamed: HashMap<u64, Vec<u64>> = HashMap::default();
    let mut next_piece = next_piece_id;
    let point_of = |id: u64, vertices: &[ImprintVertex]| vertices.iter().find(|v| v.id == id).map(|v| v.point);
    for (index, piece) in pieces.iter().enumerate() {
        let Some(list) = cuts.get(&index) else {
            out.push(piece.clone());
            continue;
        };
        let mut list = list.clone();
        list.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut stations = vec![(piece.t0, piece.start_vertex_id)];
        stations.extend(list);
        stations.push((piece.t1, piece.end_vertex_id));
        let mut ids = Vec::new();
        for pair in stations.windows(2) {
            let ((t0, v0), (t1, v1)) = (pair[0], pair[1]);
            let (a, b) = (point_of(v0, &vertices)?, point_of(v1, &vertices)?);
            let mut pcurves = Vec::with_capacity(piece.pcurves.len());
            for face_pcurve in &piece.pcurves {
                let surface = &operands
                    .get(face_pcurve.operand as usize)?
                    .shells
                    .iter()
                    .flat_map(|shell| &shell.faces)
                    .find(|face| face.id == face_pcurve.face_id)?
                    .surface;
                pcurves.push(FacePcurve {
                    operand: face_pcurve.operand,
                    face_id: face_pcurve.face_id,
                    pcurve: sub_pcurve(&face_pcurve.pcurve, surface, a, b, r)?,
                });
            }
            let id = next_piece;
            next_piece += 1;
            ids.push(id);
            let mut half = piece.clone();
            half.id = id;
            half.t0 = t0;
            half.t1 = t1;
            half.start_vertex_id = v0;
            half.end_vertex_id = v1;
            half.pcurves = pcurves;
            half.certified_ruling_side = None;
            out.push(half);
        }
        renamed.insert(piece.id, ids);
    }
    let mut faces = by_face.clone();
    for list in faces.values_mut() {
        *list = list
            .iter()
            .flat_map(|id| renamed.get(id).cloned().unwrap_or_else(|| vec![*id]))
            .collect();
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("nary triple points: {} split, {} pieces cut", crossings.len(), renamed.len());
    }
    Some((vertices, out, faces))
}

/// The part of `pcurve` between the parameters whose images are `a` and `b`
/// on `surface`, each within 4r of its point.
fn sub_pcurve(pcurve: &NurbsCurve, surface: &crate::NurbsSurface, a: Vec3, b: Vec3, r: f64) -> Option<NurbsCurve> {
    let [d0, d1] = pcurve.domain().ok()?;
    let parameter = |point: Vec3| -> Option<f64> {
        let foot = crate::project_point_to_surface(surface, point).ok()?;
        let at = crate::project_point_to_curve(pcurve, Vec3::new(foot.u, foot.v, 0.)).ok()?;
        let uv = pcurve.evaluate(at.u).ok()?;
        (surface.evaluate(uv.x, uv.y).ok()?.sub(point).length() <= 4. * r).then_some(at.u)
    };
    let image = |t: f64| pcurve.evaluate(t).ok().and_then(|uv| surface.evaluate(uv.x, uv.y).ok());
    // A closed pcurve's ends both lie on its seam; read them from the domain.
    let near = |t: f64, point: Vec3| image(t).is_some_and(|p| p.sub(point).length() <= 4. * r);
    let s0 = if near(d0, a) { d0 } else { parameter(a)? };
    let s1 = if near(d1, b) { d1 } else { parameter(b)? };
    if !(s0 < s1) {
        return None;
    }
    let mut part = pcurve.clone();
    let epsilon = 1e-12 * (d1 - d0);
    if s0 > d0 + epsilon {
        part = part.split(s0).ok()?.1;
    }
    let [_, e1] = part.domain().ok()?;
    if s1 < e1 - epsilon {
        part = part.split(s1).ok()?.0;
    }
    Some(part)
}

fn control_box(curve: &NurbsCurve, pad: f64) -> Option<[Vec3; 2]> {
    let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for control in &curve.control_points {
        if !(control.w > 0.) {
            return None;
        }
        let p = control.point().ok()?;
        lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
    }
    Some([lo.sub(Vec3::new(pad, pad, pad)), hi.add(Vec3::new(pad, pad, pad))])
}

// A box that cannot be read (a weight at or below zero) is read as overlapping.
fn overlap(a: &Option<[Vec3; 2]>, b: &Option<[Vec3; 2]>) -> bool {
    match (a, b) {
        (Some([alo, ahi]), Some([blo, bhi])) => {
            alo.x <= bhi.x && blo.x <= ahi.x && alo.y <= bhi.y && blo.y <= ahi.y && alo.z <= bhi.z && blo.z <= ahi.z
        }
        _ => true,
    }
}

