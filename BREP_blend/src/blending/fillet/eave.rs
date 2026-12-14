//! A lone concave edge can reach the tangent round on a different loop
//! of its planar support. Carry the flat and the round on one extrusion
//! so the two contacts remain on the same face through the transition.
use super::*;
use crate::fillet::analyze;

type Contacts = [(Vec3, Vec3); 2];

fn inside(face: &FaceRecord, point: Vec3) -> Option<()> {
    let uv = crate::project_point_to_surface(&face.surface, point).ok()?;
    if uv.distance > crate::tolerance::DEFAULT_MODEL {
        return None;
    }
    let q = crate::Vec2 { x: uv.u, y: uv.v };
    matches!(crate::parameter_point_in_face(face, q, 1e-8), Ok(crate::PolygonClass::Inside)).then_some(())
}

// At one interior station on the round, prove the two actual contacts
// before joining the supports. The old flat solution determines the axial
// station. The new centre is on the rim's offset circle at that station
// and one ball radius from the wall.
fn contacts(
    point: Vec3, n: Vec3, m: Vec3, inward: Vec3, axis: Vec3, origin: Vec3,
    major: f64, radius: f64, wall: &FaceRecord, rim: &FaceRecord,
) -> Option<Contacts> {
    let plane = point.add(n.add(m).scale(radius / (1.0 + n.dot(m))));
    let o = origin.add(axis.scale(plane.sub(origin).dot(axis)));
    let radial = |t: f64| m.scale(t.cos()).sub(inward.scale(t.sin()));
    let centre = |t| o.add(radial(t).scale(major + radius));
    let distance = |t| centre(t).sub(point).dot(n) - radius;
    // At the join the flat centre has already crossed the ruling.
    // Require the wall offset to bracket a root within a quarter turn.
    let (mut lo, mut hi) = (0.0, std::f64::consts::FRAC_PI_2);
    if !(distance(lo) < 0.0 && distance(hi) > 0.0) {
        return None;
    }
    for _ in 0..52 {
        let t = (lo + hi) * 0.5;
        if distance(t) < 0.0 { lo = t; } else { hi = t; }
    }
    let c = centre(hi);
    let w = c.sub(n.scale(radius));
    let r = c.sub(radial(hi).scale(radius));
    inside(wall, w)?;
    inside(rim, r)?;
    Some([(w, n), (r, radial(hi))])
}

fn on_rail(solid: &BrepSolid, (point, normal): (Vec3, Vec3)) -> bool {
    solid.edges.iter().filter(|e| !e.degenerate).any(|e| {
        let Ok(q) = crate::project_point_to_curve(&e.curve, point) else { return false };
        if !(q.u > e.t0 && q.u < e.t1 && q.distance <= crate::tolerance::DEFAULT_MODEL) {
            return false;
        }
        let sides = faces_of_edge(solid, e.id);
        sides.len() == 2 && sides.iter().all(|f| {
            oriented_normal(f, q.point).is_some_and(|v| v.dot(normal) > 1.0 - 1e-10)
        })
    })
}

fn at_join(
    body: &BrepSolid, edge: &EdgeRecord, wall: &FaceRecord, flat: &FaceRecord,
    ruling: &EdgeRecord, rim: &FaceRecord, radius: f64,
) -> Option<(BrepSolid, Contacts)> {
    let a = ruling.curve.evaluate(ruling.t0).ok()?;
    let b = ruling.curve.evaluate(ruling.t1).ok()?;
    let axis = b.sub(a).normalized().ok()?;
    let mid = a.add(b).scale(0.5);
    let m = oriented_normal(flat, mid)?;
    if axis.dot(m).abs() > 1e-9 {
        return None;
    }
    if oriented_normal(rim, mid)?.sub(m).length() > 1e-8 {
        return None;
    }
    let p = edge.curve.evaluate(edge.t0).ok()?;
    let q = edge.curve.evaluate(edge.t1).ok()?;
    let n = oriented_normal(wall, p)?;
    let inward = axis.cross(m).normalized().ok()?;
    let inward = inward.scale(p.sub(a).dot(inward).signum());
    if n.cross(m).length() < 1e-8 {
        return None;
    }
    // The offset planes meet along the original edge translated by
    // this vector. Its component across the ruling is the flat reach.
    let ball = n.add(m).scale(radius / (1.0 + n.dot(m)));
    let reach = -ball.dot(inward);
    let gap = p.sub(a).dot(inward).min(q.sub(a).dot(inward));
    if !(gap > 0.0 && gap < reach) {
        return None;
    }
    let sweep = rim.surface.linear_extrusion()?;
    let curve = profile_on_plane(&sweep.profile, axis, mid)?;
    let [lo, hi] = curve.domain().ok()?;
    let circle = crate::analytic_surface::recognize_circle(&curve, lo, hi, 1e-9)?;
    if mid.sub(circle.centre).sub(m.scale(circle.radius)).length() > 1e-8 {
        return None;
    }
    // The distance to the ruling varies affinely along a straight
    // edge. Sample halfway through the part beyond the flat reach.
    let (near, far) = if p.sub(a).dot(inward) < q.sub(a).dot(inward) { (p, q) } else { (q, p) };
    let rise = far.sub(near).dot(inward);
    let fraction = if rise > reach - gap { (reach - gap) / (2.0 * rise) } else { 0.5 };
    let sample = near.add(far.sub(near).scale(fraction));
    let expected = contacts(sample, n, m, inward, axis, circle.centre, circle.radius, radius, wall, rim)?;
    let carrier = merged_carrier(body, flat, rim, ruling)?;
    // Reuse the original edge records, with each bounded traversal
    // projected onto the common carrier. Only the ruling may vanish.
    let ids = [flat.id, rim.id];
    let mut candidate = body.clone();
    let uv = crate::project_point_to_surface(&carrier, mid).ok()?;
    let sense = carrier.normal(uv.u, uv.v).ok()?.dot(m) > 0.0;
    for face in candidate.shells.iter_mut().flat_map(|s| &mut s.faces).filter(|f| ids.contains(&f.id)) {
        face.surface = carrier.clone();
        face.same_sense = sense;
        for c in face.loops.iter_mut().flat_map(|lp| &mut lp.coedges) {
            let e = body.edges.iter().find(|e| e.id == c.edge_id)?;
            if e.degenerate || e.start_vertex_id == e.end_vertex_id {
                return None;
            }
            let from = if c.forward { e.start_vertex_id } else { e.end_vertex_id };
            c.pcurve = crate::build_pcurve_on_surface(&carrier, &edge_curve_from(e, from)?).ok()?;
        }
    }
    let (result, _) = crate::merge_faces_within(&candidate, 1e-9, &ids).ok()?;
    let faces = |s: &BrepSolid| s.shells.iter().map(|sh| sh.faces.len()).sum::<usize>();
    (faces(&result) + 1 == faces(body) && result.validate().is_empty()).then_some((result, expected))
}

pub(in crate::fillet) fn retry(
    body: &BrepSolid, point: Vec3, radius: f64,
    round: impl FnOnce(&BrepSolid) -> Result<BrepSolid, KernelRefusal>,
) -> Option<BrepSolid> {
    if !(radius > 0.0 && radius.is_finite()) {
        return None;
    }
    let id = resolve_edge_by_point(body, point).ok()?;
    let (edge, faces) = analyze::edge_and_faces(body, id).ok()?;
    let [a, b] = faces.as_slice() else { return None };
    let (flat, wall) = match (a.loops.len(), b.loops.len()) {
        (2, 1) => (*a, *b),
        (1, 2) => (*b, *a),
        _ => return None,
    };
    if !faces.iter().all(|f| matches!(f.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. }))) {
        return None;
    }
    let other = flat.loops.iter().find(|lp| lp.coedges.iter().all(|c| c.edge_id != id))?;
    let mut candidates = other.coedges.iter().filter_map(|c| {
        let (ruling, sides) = analyze::edge_and_faces(body, c.edge_id).ok()?;
        let rim = sides.into_iter().find(|f| f.id != flat.id)?;
        at_join(body, edge, wall, flat, ruling, rim, radius)
    });
    let (trial, expected) = candidates.next()?;
    if candidates.next().is_some() {
        return None;
    }
    // The narrow strip can be shorter than the dihedral probe.
    // Classify on the joined face, still at the original edge.
    let scan = analyze::scan_dihedral(&trial, id).ok()?;
    if !scan.any_concave || scan.any_convex {
        return None;
    }
    let result = round(&trial).ok()?;
    if !result.validate().is_empty() || !expected.into_iter().all(|x| on_rail(&result, x)) {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_EAVE_SUPPORT") {
        eprintln!("eave support: joined tangent round");
    }
    Some(result)
}
