//! A periodic wall between two held openings can inherit its entire padded
//! seam even after the end circles have been cut back. The assembler would
//! then weld a circular section to the end of the padding. Restrict both
//! copies of the same straight ruling to the section endpoints together.
use super::*;

pub(super) fn trim(
    band: &mut FaceFragmentRecord,
    walls: &[FaceFragmentRecord],
    imprint: &ImprintResultRecord,
    pad: f64,
) -> Option<()> {
    let [loop_record] = band.loops.as_mut_slice() else {
        return None;
    };
    let [top, right, bottom, left] = loop_record.coedges.as_mut_slice() else {
        return None;
    };
    let (
        FragmentEdgeSource::Boundary { operand, edge_id },
        FragmentEdgeSource::Boundary {
            operand: other,
            edge_id: id,
        },
    ) = (&right.source, &left.source)
    else {
        return None;
    };
    let s = &band.surface;
    if *operand != band.operand
        || operand != other
        || edge_id != id
        || right.forward == left.forward
        || s.degree_v != 1
        || walls.len() != 2
        || walls[0].operand == walls[1].operand
    {
        return None;
    }
    let tol = (pad * 1e-4).min(1e-7);
    let [u0, u1] = s.domain_u().ok()?;
    let [v0, v1] = s.domain_v().ok()?;
    // Equal weights across the two columns make the v rulings affine.
    // Check that the entire second net is a translation of the first.
    let travel = s.evaluate(u0, v1).ok()?.sub(s.evaluate(u0, v0).ok()?);
    for row in &s.control_points {
        let [a, b] = row.as_slice() else { return None };
        if !(a.w > 0. && a.w == b.w && b.point().ok()?.sub(a.point().ok()?).sub(travel).length() <= tol) {
            return None;
        }
    }
    let section = |co: &crate::FragmentCoedge, from: f64, to: f64| {
        let FragmentEdgeSource::Imprint { piece_id } = co.source else {
            return None;
        };
        let piece = imprint.pieces.iter().find(|p| p.id == piece_id)?;
        let mut owners = walls.iter().filter(|wall| {
            wall.loops.iter().skip(1).any(|ring| {
                let [edge] = ring.coedges.as_slice() else { return false };
                matches!(edge.source, FragmentEdgeSource::Imprint { piece_id: id } if id == piece_id)
            })
        });
        let wall = owners.next()?;
        if owners.next().is_some() || !wall.surface.is_affine().ok()? || piece.start_vertex_id != piece.end_vertex_id {
            return None;
        }
        let [a, b] = co.pcurve.domain().ok()?;
        let p = co.pcurve.evaluate(a).ok()?;
        let q = co.pcurve.evaluate(b).ok()?;
        let point = piece.curve.evaluate(piece.t0).ok()?;
        if !((p.x - from).abs() <= 1e-12
            && (q.x - to).abs() <= 1e-12
            && v0 < p.y
            && p.y < v1
            && piece.curve.evaluate(piece.t1).ok()?.sub(point).length() <= tol
            && s.evaluate(from, p.y).ok()?.sub(point).length() <= tol
            && s.evaluate(to, p.y).ok()?.sub(point).length() <= tol
            && s.evaluate(to, q.y).ok()?.sub(point).length() <= tol)
        {
            return None;
        }
        let circle = crate::recognize_circle(&piece.curve, piece.t0, piece.t1, tol)?;
        Some((point, p.y, circle, wall.operand))
    };
    let (high, vh, a, wa) = section(top, u0, u1)?;
    let (low, vl, b, wb) = section(bottom, u1, u0)?;
    let span = high.sub(low);
    let axis = span.normalized().ok()?;
    if wa == wb
        || !(vl < vh
            && travel.cross(axis).length() <= tol
            && (a.radius - b.radius).abs() <= tol
            && a.centre.sub(b.centre).sub(span).length() <= tol
            && a.axis.cross(axis).length() * a.radius <= tol
            && b.axis.cross(axis).length() * b.radius <= tol)
    {
        return None;
    }
    let rail = |co: &crate::FragmentCoedge, u: f64, up: bool| {
        if co.pcurve.degree != 1 || co.pcurve.control_points.len() != 2 {
            return None;
        }
        let [a, b] = co.pcurve.domain().ok()?;
        let (start, end) = if up { (a, b) } else { (b, a) };
        for (t, point) in [(start, low.sub(axis.scale(pad))), (end, high.add(axis.scale(pad)))] {
            let uv = co.pcurve.evaluate(t).ok()?;
            if !((uv.x - u).abs() <= 1e-12 && s.evaluate(u, uv.y).ok()?.sub(point).length() <= tol) {
                return None;
            }
        }
        let (v, w) = if up { (vl, vh) } else { (vh, vl) };
        crate::make_line(Vec3::new(u, v, 0.), Vec3::new(u, w, 0.)).ok()
    };
    let l = rail(left, u0, true)?;
    let r = rail(right, u1, false)?;
    // A single edge, traversed in opposite directions on u0 and u1.
    // Do not alter a coedge until both trims and the 3D line are ready.
    let (start, end) = if left.forward { (low, high) } else { (high, low) };
    let source = FragmentEdgeSource::Derived {
        curve: crate::make_line(start, end).ok()?,
        t0: 0.,
        t1: 1.,
        start,
        end,
    };
    left.source = source.clone();
    right.source = source;
    left.pcurve = l;
    right.pcurve = r;
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("bore seam: trimmed operand {}", band.operand);
    }
    Some(())
}

