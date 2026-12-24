//! Preserve both arcs of a shared rim when the other face's seam splits it.
//! The split ledger belongs to the original operand. After a split a closed
//! SharedBoundary would point at its deleted parent edge.

use super::{BrepSolid, ImprintPieceRecord, ImprintResultRecord, NurbsCurve, Vec3};

/// Positive weights put the entire span inside the convex hull of its
/// poles. In a tube of radius r/2 about AB, with one end at each end of
/// AB to the same tolerance, the span also covers AB to r/2 by continuity.
/// Both spans therefore agree to r in *both* directions.
fn covers(curve: &NurbsCurve, lo: f64, hi: f64, a: Vec3, b: Vec3, half: f64) -> Option<()> {
    let span = brep_geometry::trimmed_curve::trimmed_curve(curve, lo, hi).ok()?;
    if span.domain().ok()? != [lo, hi] {
        return None;
    }
    let d = b.sub(a);
    for pole in &span.control_points {
        if !(pole.w > 0. && pole.w.is_finite()) {
            return None;
        }
        let p = pole.point().ok()?.sub(a);
        let along = (p.dot(d) / d.dot(d)).clamp(0., 1.);
        if !(p.sub(d.scale(along)).length() <= half) {
            return None;
        }
    }
    let x = span.evaluate(lo).ok()?;
    let y = span.evaluate(hi).ok()?;
    let close = |p: Vec3, q: Vec3| p.sub(q).length() <= half;
    ((close(x, a) && close(y, b)) || (close(x, b) && close(y, a))).then_some(())
}

fn trim(
    ring: &ImprintPieceRecord,
    imprint: &ImprintResultRecord,
    operands: [&BrepSolid; 2],
    r: f64,
    tolerance: f64,
) -> Option<(ImprintPieceRecord, usize, f64, [Vec3; 2])> {
    let (op, id, true) = ring.shared_edge? else {
        return None;
    };
    let wall = ring.pcurves.iter().find(|f| f.operand != op)?;
    if ring.start_vertex_id != ring.end_vertex_id {
        return None;
    }
    let (slot, split) = imprint
        .edge_splits
        .iter()
        .enumerate()
        .find(|(_, s)| s.operand == op && s.edge_id == id)?;
    let edge = operands.get(op as usize)?.edges.iter().find(|e| e.id == id)?;
    if edge.start_vertex_id != edge.end_vertex_id
        || edge.t0 != ring.t0
        || edge.t1 != ring.t1
        || !brep_geometry::certified_planar::ruling::same_curve(&edge.curve, &ring.curve)
    {
        return None;
    }
    let a = edge.curve.evaluate(edge.t0).ok()?;
    let vertex = |point: Vec3| {
        let mut candidates = imprint.vertices.iter().filter(|v| v.point.sub(point).length() <= r);
        let v = candidates.next()?;
        (candidates.next().is_none() && v.point.sub(point).length() <= r * 0.5).then_some(v)
    };
    let seam = vertex(a)?;
    let start = seam.id;
    if start != ring.start_vertex_id {
        return None;
    }
    // Recover a suppressed foot only for one short piece on this wall.
    // The other end nominates the split. It must also pass the coverage
    // and trim tests below before either record can change.
    let band = crate::tolerance::assembler_weld(tolerance);
    let mut mates = imprint.pieces.iter().filter_map(|p| {
        if p.start_vertex_id == p.end_vertex_id
            || !p.support_faces.iter().any(|f| f.operand == wall.operand && f.face_id == wall.face_id)
        {
            return None;
        }
        let end = if p.start_vertex_id == start {
            p.end_vertex_id
        } else if p.end_vertex_id == start {
            p.start_vertex_id
        } else {
            return None;
        };
        let point = imprint.vertices.iter().find(|v| v.id == end)?.point;
        let gap = point.sub(a).length();
        (gap > r && gap <= band).then_some((p, end, point))
    });
    let (other, end, point) = mates.next()?;
    if mates.next().is_some() {
        return None;
    }
    let t = match split.parameters.as_slice() {
        &[t] => t,
        [] => super::project_point_to_curve(&edge.curve, point).ok()?.u,
        _ => return None,
    };
    if !(edge.t0 < t && t < edge.t1) {
        return None;
    }
    let b = edge.curve.evaluate(t).ok()?;
    let gap = b.sub(a).length();
    if !(gap > r && gap <= band) || vertex(b)?.id != end {
        return None;
    }
    covers(&other.curve, other.t0, other.t1, a, b, r * 0.5)?;
    let left = covers(&ring.curve, ring.t0, t, a, b, r * 0.5).is_some();
    let right = covers(&ring.curve, t, ring.t1, a, b, r * 0.5).is_some();
    if left == right {
        return None;
    }
    // Cut the boundary and all of its parameter images together.
    let mut kept = ring.clone();
    for chart in &mut kept.pcurves {
        let curve = &mut chart.pcurve;
        let [u, v] = curve.domain().ok()?;
        let s = u + (v - u) * ((t - ring.t0) / (ring.t1 - ring.t0));
        // A reparameterized pcurve need not share the split fraction.
        // Confirm each lift independently before changing any use.
        let face = operands
            .get(chart.operand as usize)?
            .shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .find(|face| face.id == chart.face_id)?;
        let uv = curve.evaluate(s).ok()?;
        if !(face.surface.evaluate(uv.x, uv.y).ok()?.sub(b).length() <= r) {
            return None;
        }
        let (first, second) = curve.split(s).ok()?;
        *curve = if left { second } else { first };
    }
    if left {
        kept.t0 = t;
        kept.start_vertex_id = end;
    } else {
        kept.t1 = t;
        kept.end_vertex_id = end;
    }
    // The open piece now matches one child geometrically. It cannot
    // inherit the old edge ID, which denotes the entire closed parent.
    kept.shared_edge = None;
    Some((kept, slot, t, [seam.point, point]))
}

pub(super) fn reconcile(imprint: &mut ImprintResultRecord, operands: [&BrepSolid; 2], tolerance: f64) {
    let Some(r) = super::loopback::working_resolution() else {
        return;
    };
    super::registry_resolution::straight_split::recover(imprint, operands, r, tolerance);
    for i in 0..imprint.pieces.len() {
        if let Some((p, slot, t, ends)) = trim(&imprint.pieces[i], imprint, operands, r, tolerance) {
            if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!("registry split shared rim {}", p.id);
            }
            let split = &mut imprint.edge_splits[slot];
            if split.parameters.is_empty() {
                split.parameters.push(t);
            }
            imprint.resolved_rims.push(ends);
            imprint.pieces[i] = p;
        }
    }
}

