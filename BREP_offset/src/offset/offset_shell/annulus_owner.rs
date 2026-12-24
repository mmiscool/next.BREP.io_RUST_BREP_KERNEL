//! An interior sample of a very thin ring can lie inside the bore. When
//! this leaves the ring without an image, recover its owner from the two
//! complete hole edges carried unchanged through the difference.
use super::*;
use crate::topology::LoopRecord;

fn closed_edge<'a>(solid: &'a BrepSolid, ring: &LoopRecord) -> Option<&'a EdgeRecord> {
    let [coedge] = ring.coedges.as_slice() else {
        return None;
    };
    let edge = solid.edges.iter().find(|e| e.id == coedge.edge_id)?;
    (!edge.degenerate && edge.start_vertex_id == edge.end_vertex_id).then_some(edge)
}

fn same_span(a: &EdgeRecord, b: &EdgeRecord) -> bool {
    a.t0 == b.t0
        && a.t1 == b.t1
        && a.curve.degree == b.curve.degree
        && a.curve.knots == b.curve.knots
        && a.curve.control_points.len() == b.curve.control_points.len()
        && a.curve
            .control_points
            .iter()
            .zip(&b.curve.control_points)
            .all(|(p, q)| p.x == q.x && p.y == q.y && p.z == q.z && p.w == q.w)
}

// Look only at hole wires. A coincident plane alone cannot identify a wall.
fn hole_in(solid: &BrepSolid, face: &FaceRecord, boundary: &EdgeRecord) -> bool {
    face.loops
        .iter()
        .skip(1)
        .any(|ring| closed_edge(solid, ring).is_some_and(|edge| same_span(edge, boundary)))
}

pub(super) fn identify(
    solid: &BrepSolid,
    face: &FaceRecord,
    source: &BrepSolid,
    openings: &[u64],
    body: &OffsetShellResultRecord,
    d: f64,
) -> Option<OffsetShellFaceImageRecord> {
    let [outside, inside] = face.loops.as_slice() else {
        return None;
    };
    if !face.surface.is_affine().ok()? || !(d.is_finite() && d > 0.0) {
        return None;
    }
    let outer = closed_edge(solid, outside)?;
    let inner = closed_edge(solid, inside)?;
    let tol = (d * 1e-4).min(1e-7);
    let a = crate::recognize_circle(&outer.curve, outer.t0, outer.t1, tol)?;
    let b = crate::recognize_circle(&inner.curve, inner.t0, inner.t1, tol)?;
    if !(a.centre.sub(b.centre).length() <= tol
        && a.axis.cross(b.axis).length() * a.radius <= tol
        && (a.radius - b.radius - d).abs() <= tol
        && b.radius > tol)
    {
        return None;
    }
    let mut parents = source
        .shells
        .iter()
        .flat_map(|sh| &sh.faces)
        .filter(|f| openings.contains(&f.id) && hole_in(source, f, outer));
    let parent = parents.next()?;
    if parents.next().is_some() || !parent.surface.is_affine().ok()? {
        return None;
    }
    let mut walls = body
        .solid
        .shells
        .iter()
        .flat_map(|sh| &sh.faces)
        .zip(&body.face_images)
        .filter(|(f, image)| image.role == OffsetFaceRole::Wall && hole_in(&body.solid, f, inner));
    let (wall, image) = walls.next()?;
    if walls.next().is_some() || image.source_face_id != parent.id || !wall.surface.is_affine().ok()? {
        return None;
    }
    // Check both trims on opposite sides of the circle. The ring is kept
    // from the grown cap and is outside the source opening's material.
    let radius = (a.radius + b.radius) * 0.5;
    let radial = outer.curve.evaluate(outer.t0).ok()?.sub(a.centre).normalized().ok()?;
    for direction in [
        radial,
        radial.scale(-1.0),
        a.axis.cross(radial),
        a.axis.cross(radial).scale(-1.0),
    ] {
        let p = a.centre.add(direction.scale(radius));
        for (f, expected) in [
            (face, PolygonClass::Inside),
            (wall, PolygonClass::Inside),
            (parent, PolygonClass::Outside),
        ] {
            let foot = project_point_to_surface(&f.surface, p).ok()?;
            if !(foot.distance <= tol)
                || super::super::parameter_point_in_face(f, Vec2 { x: foot.u, y: foot.v }, 1e-9).ok()? != expected
            {
                return None;
            }
        }
    }
    // A matched ring must not mask a bad seam at the opposite opening.
    check_endpoints(solid, tol)?;
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("annulus owner: face {} from opening {}", face.id, parent.id);
    }
    Some(image.clone())
}

// A weld can move the shared endpoint of a closed circle to a padding
// vertex without changing either face trim. Read both ends on both sides,
// including edges on walls that already had an image.
fn check_endpoints(solid: &BrepSolid, tol: f64) -> Option<()> {
    let edges = solid.edges.iter().map(|e| (e.id, e)).collect::<HashMap<_, _>>();
    let vertices = solid
        .vertices
        .iter()
        .map(|v| (v.id, v.point))
        .collect::<HashMap<_, _>>();
    for face in solid.shells.iter().flat_map(|sh| &sh.faces) {
        for c in face.loops.iter().flat_map(|l| &l.coedges) {
            let e = edges.get(&c.edge_id)?;
            let [a, b] = c.pcurve.domain().ok()?;
            let (lo, hi) = if c.forward { (a, b) } else { (b, a) };
            for (t, u, id) in [(e.t0, lo, e.start_vertex_id), (e.t1, hi, e.end_vertex_id)] {
                let uv = c.pcurve.evaluate(u).ok()?;
                let lift = face.surface.evaluate(uv.x, uv.y).ok()?;
                let point = e.curve.evaluate(t).ok()?;
                if !(point.sub(lift).length() <= tol && point.sub(*vertices.get(&id)?).length() <= tol) {
                    return None;
                }
            }
        }
    }
    Some(())
}

