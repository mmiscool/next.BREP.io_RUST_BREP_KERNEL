//! A straight edge may already have a registered intersection just inside
//! its end, suppressed by the assembler's endpoint band. Restore the split
//! only where both incident faces independently lead to that same vertex.
use crate::imprint::{HashMap, ImprintResultRecord, ImprintVertex};
use crate::spatial::{Aabb, Bvh};
use crate::topology::EdgeRecord;
use crate::{BrepSolid, FaceRecord, NurbsCurve, Vec3};

fn segment(c: &NurbsCurve) -> bool {
    c.degree == 1 && c.control_points.len() == 2 && c.control_points.iter().all(|p| p.w == 1.)
}

fn lift(face: &FaceRecord, curve: &NurbsCurve, fraction: f64) -> Option<Vec3> {
    let [a, b] = curve.domain().ok()?;
    let p = curve.evaluate(a + (b - a) * fraction).ok()?;
    face.surface.evaluate(p.x, p.y).ok()
}

// Only an isolated interior intersection in the suppressed band (r, weld]
// can restore a segment. The source edge and both trim lifts must agree
// to arithmetic precision, well inside r.
struct Hit<'a> {
    vertex: &'a ImprintVertex,
    fraction: f64,
    end: Vec3,
    roundoff: f64,
}

fn intersection<'a>(
    edge: &EdgeRecord,
    record: &'a ImprintResultRecord,
    index: &Bvh,
    r: f64,
    band: f64,
) -> Option<Hit<'a>> {
    if edge.degenerate || edge.start_vertex_id == edge.end_vertex_id || !segment(&edge.curve) {
        return None;
    }
    let a = edge.curve.evaluate(edge.t0).ok()?;
    let b = edge.curve.evaluate(edge.t1).ok()?;
    let dir = b.sub(a);
    if !(dir.length() > 4. * band) {
        return None;
    }
    // Allow for the dot products, interpolation and both surface lifts.
    // Decline rather than accepting a coordinate scale that obscures r.
    let eps = 512. * f64::EPSILON * a.length().max(b.length()).max(dir.length());
    if !(eps > 0. && eps < r / 16.) {
        return None;
    }
    let mut nearby = Vec::new();
    index.containing_point(a, band, &mut nearby);
    index.containing_point(b, band, &mut nearby);
    let mut hits = nearby.into_iter().filter_map(|i| {
        let v = &record.vertices[i];
        let t = v.point.sub(a).dot(dir) / dir.dot(dir);
        let end = if t < 0.5 { a } else { b };
        let gap = v.point.sub(end).length();
        (t > 0.
            && t < 1.
            // A smaller segment would lose its vertex in claim_vertex.
            && gap > r.max(crate::tolerance::DEFAULT_MODEL) + eps
            && gap <= band
            && a.add(dir.scale(t)).sub(v.point).length() <= eps)
            .then_some((v, t, end))
    });
    let (v, t, end) = hits.next()?;
    if hits.next().is_some() {
        return None;
    }
    // The partitioner ignores fractions within 1e-10 of an end.
    if t.min(1. - t) <= 1e-10 {
        return None;
    }
    Some(Hit {
        vertex: v,
        fraction: t,
        end,
        roundoff: eps,
    })
}

fn prove(
    operand: u8,
    edge: &EdgeRecord,
    solids: [&BrepSolid; 2],
    record: &ImprintResultRecord,
    hit: Hit<'_>,
) -> Option<(f64, [Vec3; 2])> {
    let Hit {
        vertex: v,
        fraction: t,
        end,
        roundoff: eps,
    } = hit;
    let parameter = edge.t0 + t * (edge.t1 - edge.t0);
    if !(edge.t0 < parameter
        && parameter < edge.t1
        && edge.curve.evaluate(parameter).ok()?.sub(v.point).length() <= eps)
    {
        return None;
    }
    let gap = v.point.sub(end).length();
    // Rule A.2 on both inputs and the computed section vertices.
    let isolated = |p: Vec3| {
        p.sub(end).length() <= eps
            || p.sub(v.point).length() <= eps
            || p.sub(v.point).length().min(p.sub(end).length()) > 2. * gap
    };
    if !record.vertices.iter().all(|w| isolated(w.point))
        || !solids
            .iter()
            .flat_map(|s| &s.vertices)
            .all(|w| isolated(w.point))
    {
        return None;
    }
    // Require two different incident faces with opposite traversals.
    // Each must place its own section end at the edge foot.
    let mut uses = solids[operand as usize]
        .shells
        .iter()
        .flat_map(|s| &s.faces)
        .flat_map(|f| {
            f.loops
                .iter()
                .flat_map(|l| &l.coedges)
                .filter(|c| c.edge_id == edge.id)
                .map(move |c| (f, c))
        });
    let one = uses.next()?;
    let two = uses.next()?;
    if uses.next().is_some() || one.0.id == two.0.id || one.1.forward == two.1.forward {
        return None;
    }
    for (face, co) in [one, two] {
        if !face.surface.is_affine().ok()? || !segment(&co.pcurve) {
            return None;
        }
        // Use the same trim partition as apply_edge_splits. It may skip
        // a parameter too close to the end of the pcurve's own domain.
        let span = edge.t1 - edge.t0;
        let at = if co.forward {
            (parameter - edge.t0) / span
        } else {
            (edge.t1 - parameter) / span
        };
        let left = crate::edge_split::subcurve_by_fraction(&co.pcurve, 0., at).ok()?;
        let right = crate::edge_split::subcurve_by_fraction(&co.pcurve, at, 1.).ok()?;
        if !(lift(face, &left, 1.)?.sub(v.point).length() <= eps
            && lift(face, &right, 0.)?.sub(v.point).length() <= eps)
        {
            return None;
        }
        let meets = record.pieces.iter().any(|piece| {
            let Some(image) = piece
                .pcurves
                .iter()
                .find(|p| p.operand == operand && p.face_id == face.id)
            else {
                return false;
            };
            [
                (piece.start_vertex_id, piece.t0, 0.),
                (piece.end_vertex_id, piece.t1, 1.),
            ]
            .into_iter()
            .any(|(id, u, f)| {
                id == v.id
                    && piece
                        .curve
                        .evaluate(u)
                        .is_ok_and(|p| p.sub(v.point).length() <= eps)
                    && lift(face, &image.pcurve, f).is_some_and(|p| p.sub(v.point).length() <= eps)
            })
        });
        if !meets {
            return None;
        }
    }
    Some((parameter, [end, v.point]))
}

pub(in crate::imprint) fn recover(
    record: &mut ImprintResultRecord,
    solids: [&BrepSolid; 2],
    r: f64,
    tolerance: f64,
) {
    let band = crate::tolerance::assembler_weld(tolerance);
    if !(0. < r && r < band) || record.vertices.is_empty() || record.pieces.len() < 2 {
        return;
    }
    // An empty ledger means there were split nominations but no accepted
    // parameter. Only these edges need a search. Index nearby junctions
    // once instead of scanning all sections for each suppressed split.
    let pending: HashMap<_, _> = record
        .edge_splits
        .iter()
        .enumerate()
        .filter(|(_, s)| s.parameters.is_empty())
        .map(|(i, s)| ((s.operand, s.edge_id), i))
        .collect();
    if pending.is_empty() {
        return;
    }
    let boxes: Vec<_> = record
        .vertices
        .iter()
        .map(|v| Aabb {
            minimum: v.point,
            maximum: v.point,
        })
        .collect();
    let index = Bvh::build(&boxes);
    for (operand, solid) in [(0u8, solids[0]), (1u8, solids[1])] {
        for edge in &solid.edges {
            let Some(&slot) = pending.get(&(operand, edge.id)) else {
                continue;
            };
            let Some(hit) = intersection(edge, record, &index, r, band) else {
                continue;
            };
            let Some((t, pair)) = prove(operand, edge, solids, record, hit) else {
                continue;
            };
            if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!(
                    "registry straight split op={operand} edge={} t={t:e} gap={:e} r={r:e}",
                    edge.id,
                    pair[0].sub(pair[1]).length()
                );
            }
            record.edge_splits[slot].parameters.push(t);
            record.resolved_rims.push(pair);
        }
    }
}

// The same two physical ends bound a chart segment on each incident
// affine face. Give the arrangement room to represent that segment.
pub(crate) fn chart_band(face: &FaceRecord, pairs: &[[Vec3; 2]], original: f64) -> f64 {
    if face.surface.is_affine() != Ok(true) {
        return original;
    }
    let Some(r) = crate::imprint::loopback::working_resolution() else {
        return original;
    };
    face.loops
        .iter()
        .flat_map(|l| &l.coedges)
        .filter_map(|co| {
            let c = &co.pcurve;
            if !segment(c) {
                return None;
            }
            let [a, b] = c.domain().ok()?;
            let width = c.evaluate(a).ok()?.sub(c.evaluate(b).ok()?).length();
            if !(width > 0. && width < 16. * original) {
                return None;
            }
            let p = lift(face, c, 0.)?;
            let q = lift(face, c, 1.)?;
            let exact =
                |x: Vec3, y: Vec3| p.sub(x).length() <= r / 16. && q.sub(y).length() <= r / 16.;
            pairs
                .iter()
                .any(|&[x, y]| exact(x, y) || exact(y, x))
                .then_some(width / 16.)
        })
        .fold(original, f64::min)
}

