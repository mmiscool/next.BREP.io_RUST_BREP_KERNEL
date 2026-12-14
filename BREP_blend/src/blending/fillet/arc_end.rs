//! A circular rim of a right prism cut by the next cylindrical wall.
//! The end curve lies on that cylinder even where a face's finite
//! chart ends. In each horizontal section it is an intersection of two
//! circles, on the branch through the original sharp corner.
use super::*;
use crate::blend::edge::{boundary_edge_at_vertex, end_face_id};
use std::f64::consts::FRAC_PI_2;

fn directed(edge: &EdgeRecord, from: u64) -> Option<NurbsCurve> {
    let range = edge.curve.domain().ok()?;
    if range != [edge.t0, edge.t1] {
        return None;
    }
    if edge.start_vertex_id == from {
        Some(edge.curve.clone())
    } else if edge.end_vertex_id == from {
        edge.curve.reversed().ok()
    } else {
        None
    }
}

fn arc(c: &NurbsCurve, n: Vec3) -> Option<(Vec3, Vec3, f64, f64)> {
    if c.degree != 2 || c.control_points.len() != 3 {
        return None;
    }
    let [lo, hi] = c.domain().ok()?;
    let circle = crate::analytic_surface::recognize_circle(c, lo, hi, 1e-9)?;
    let radius = circle.radius;
    let start = c.evaluate(lo).ok()?.sub(circle.centre).normalized().ok()?;
    let end = c.evaluate(hi).ok()?.sub(circle.centre);
    let angle = n.cross(start).dot(end).atan2(start.dot(end));
    if circle.axis.dot(n) < 1. - 1e-10 || !(angle > 0. && angle <= FRAC_PI_2) {
        return None;
    }
    Some((circle.centre, start, radius, angle))
}

struct End {
    centre: Vec3,
    axis: Vec3,
    other: Vec3,
    big: f64,
    small: f64,
    r: f64,
    side: f64,
}

impl End {
    fn at(&self, t: f64) -> Option<Vec3> {
        let (s, c) = (t * FRAC_PI_2).sin_cos();
        let rho = self.big - self.r + self.r * c;
        let delta = self.other.sub(self.centre);
        let d = delta.length();
        let u = delta.normalized().ok()?;
        let a = (rho * rho + d * d - self.small * self.small) / (2. * d);
        // Resolve along and across the line of centres. The signed
        // transverse coordinate chooses the branch through the joint.
        let b = (rho * rho - a * a).sqrt();
        if !(b > 0.) {
            return None;
        }
        Some(self.centre.add(u.scale(a)).add(self.axis.cross(u).scale(self.side * b)).add(self.axis.scale(self.r * (s - 1.))))
    }

    fn cut(&self) -> Option<NurbsCurve> {
        // Only the common trim is fitted. Both faces keep their
        // exact rational carriers, including the stop past its old trim.
        for count in [64, 128, 256, 512] {
            let ts: Vec<_> = (0..=count).map(|i| i as f64 / count as f64).collect();
            let points = ts.iter().map(|&t| self.at(t)).collect::<Option<Vec<_>>>()?;
            let curve = crate::interpolate_curve(&points, 3, &ts).ok()?;
            if ts.windows(2).all(|w| {
                let t = 0.5 * (w[0] + w[1]);
                self.at(t).zip(curve.evaluate(t).ok()).is_some_and(|(p, q)| p.sub(q).length() < 1e-9)
            }) {
                return Some(curve);
            }
        }
        None
    }
}

fn right_prism(faces: &[FaceRecord], cap: &FaceRecord, centre: Vec3, n: Vec3, down: Vec3, tol: f64) -> bool {
    let rim = &cap.loops[0].coedges;
    let Some(bottom) = faces.iter().find(|f| super::full_round::plane_of(f).is_some_and(|(axis, p)|
        axis.dot(n) < -1. + 1e-10 && p.sub(centre.add(down)).dot(n).abs() < tol)) else { return false };
    if faces.len() != rim.len() + 2 || bottom.loops[0].coedges.len() != rim.len() {
        return false;
    }
    for face in faces {
        if face.id == cap.id || face.id == bottom.id {
            continue;
        }
        let Some(ext) = face.surface.linear_extrusion() else { return false };
        let delta = ext.direction.scale(ext.sweep_domain[1] - ext.sweep_domain[0]);
        if delta.cross(n).length() > tol || (delta.length() - down.length()).abs() > tol || face.loops[0].coedges.len() != 4 {
            return false;
        }
    }
    true
}

pub(super) fn build(solid: &BrepSolid, point: Vec3, r: f64, name: Option<&str>) -> Option<BrepSolid> {
    if solid.shells.len() != 1 || !(r > 0.) || !solid.edges.iter().any(|e| e.curve.degree == 2) {
        return None;
    }
    let id = resolve_edge_by_point(solid, point).ok()?;
    let (edge, mates) = super::analyze::edge_and_faces(solid, id).ok()?;
    let [f, g] = mates.as_slice() else { return None };
    if edge.curve.degree != 2 || edge.start_vertex_id == edge.end_vertex_id {
        return None;
    }
    let (cap, wall) = if super::g2_prism::planar_normal(f).is_some() { (*f, *g) } else { (*g, *f) };
    let (n, _) = super::full_round::plane_of(cap)?;
    let faces = &solid.shells[0].faces;
    if faces.iter().any(|f| f.loops.len() != 1) || wall.loops[0].coedges.len() != 4 {
        return None;
    }
    let record = |id| solid.edges.iter().find(|e| e.id == id);
    let rim = &cap.loops[0].coedges;
    let along = rim.iter().find(|c| c.edge_id == id)?.forward;
    let (a, b) = if along { (edge.start_vertex_id, edge.end_vertex_id) } else { (edge.end_vertex_id, edge.start_vertex_id) };
    let at_end = |v| {
        let top = boundary_edge_at_vertex(solid, cap, v, id).ok()?;
        let leg = boundary_edge_at_vertex(solid, wall, v, id).ok()?;
        let stop = end_face_id(solid, cap.id, wall.id, top, leg).ok()?;
        Some((record(top)?, record(leg)?, faces.iter().find(|f| f.id == stop)?))
    };
    let (line, left, flat) = at_end(a)?;
    let (next, right, cylinder) = at_end(b)?;
    let (centre, x, big, span) = arc(&directed(edge, a)?, n)?;
    let (other, u, small, sweep) = arc(&directed(next, b)?, n)?;
    let tol = 1e-9;
    let y = n.cross(x);
    let v = n.cross(u);
    let end = x.scale(span.cos()).add(y.scale(span.sin()));
    let kink = n.dot(end.cross(u));
    // Stay away from a tangent join. Intersecting the normals must
    // amplify the radial error by less than one order of magnitude.
    if !(kink.abs() > 0.1 && end.dot(u) > 0. && r < small && small < big
        && n.dot(other.sub(centre)).abs() < tol
        && [line, left, right].iter().all(|e| e.curve.degree == 1 && e.curve.control_points.len() == 2)
        && super::g2_prism::planar_normal(flat)?.cross(y).length() < tol) {
        return None;
    }
    let start = centre.add(x.scale(big));
    let joint = centre.add(end.scale(big));
    let from = |edge: &EdgeRecord, vertex| {
        let c = directed(edge, vertex)?;
        c.evaluate(c.domain().ok()?[1]).ok()
    };
    let inner = from(line, a)?;
    let down = from(left, a)?.sub(start);
    if !(inner.sub(centre).cross(x).length() < tol && inner.sub(centre).dot(x) < big - r - tol
        && down.cross(n).length() < tol && down.dot(n) < -r - tol && from(right, b)?.sub(joint).sub(down).length() < tol) {
        return None;
    }
    if !right_prism(faces, cap, centre, n, down, tol) {
        return None;
    }
    // As the section radius shrinks, the terminal polar angle must
    // move monotonically between the two contact angles. Its derivative
    // changes sign at rho² + small² = distance_between_centres².
    if (big - r).hypot(small) <= other.sub(centre).length() + tol {
        return None;
    }
    let stop = End { centre, axis: n, other, big, small, r, side: kink.signum() };
    let foot = stop.at(1.)?;
    if stop.at(0.)?.sub(joint.add(n.scale(-r))).length() > tol {
        return None;
    }
    let theta = foot.sub(centre).dot(y).atan2(foot.sub(centre).dot(x));
    let alpha = foot.sub(other).dot(v).atan2(foot.sub(other).dot(u));
    if !(theta > 0. && theta < FRAC_PI_2 && alpha < sweep && sweep - alpha < std::f64::consts::PI
        && alpha * kink > 0. && (theta - span) * kink > 0.) {
        return None;
    }
    // Exclude any other cap edge reaching the annular sector of the cut.
    let limit = span.max(theta);
    let beyond = y.scale(limit.cos()).sub(x.scale(limit.sin()));
    for co in rim {
        if [id, line.id, next.id].contains(&co.edge_id) {
            continue;
        }
        let c = &record(co.edge_id)?.curve;
        if c.control_points.iter().any(|w| w.w <= 0.) {
            return None;
        }
        let ctrl = c.control_points.iter().map(|w| w.point().ok().map(|p| p.sub(centre))).collect::<Option<Vec<_>>>()?;
        if !ctrl.iter().all(|d| d.length() < big - r - tol)
            && !ctrl.iter().all(|d| d.dot(beyond) > tol)
            && !ctrl.iter().all(|d| d.dot(y) < -tol) {
            return None;
        }
    }
    let cut = stop.cut()?;
    let lower = make_arc(centre.sub(n.scale(r)), x, y, big, 0., span).ok()?;
    let top = make_arc(centre, x, y, big - r, 0., theta).ok()?;
    let section = make_arc(centre.add(x.scale(big - r)).sub(n.scale(r)), x, n, r, 0., FRAC_PI_2).ok()?;
    let torus = crate::make_revolution(centre, n, &section, limit).ok()?;
    let neighbour = make_arc(other, u, v, small, alpha, sweep).ok()?;
    let carrier = make_arc(other, u, v, small, alpha.min(0.), sweep).ok()?;
    let extended = crate::make_extrusion(&carrier, down).ok()?;
    // Preserve the original faces, shortening the two upright edges
    // to the lower contact and moving the top endpoints onto its inset.
    use crate::topology::{CoedgeRecord, LoopRecord, VertexRecord};
    let mut take = crate::blend::edge::fresh_id_source(solid);
    let mut out = solid.clone();
    let (ta, tb) = (take(), take());
    let inset = start.sub(x.scale(r));
    let low_a = start.sub(n.scale(r));
    let low_b = joint.sub(n.scale(r));
    out.vertices.iter_mut().find(|p| p.id == a)?.point = low_a;
    out.vertices.iter_mut().find(|p| p.id == b)?.point = low_b;
    out.vertices.push(VertexRecord { id: ta, point: inset });
    out.vertices.push(VertexRecord { id: tb, point: foot });
    for (old, vertex, new, curve) in [
        (edge, a, a, lower),
        (left, a, a, make_line(low_a, start.add(down)).ok()?),
        (right, b, b, make_line(low_b, joint.add(down)).ok()?),
        (line, a, ta, make_line(inset, inner).ok()?),
        (next, b, tb, neighbour),
    ] {
        let dest = out.edges.iter_mut().find(|e| e.id == old.id)?;
        if dest.start_vertex_id == vertex {
            dest.start_vertex_id = new;
            dest.curve = curve;
        } else {
            dest.end_vertex_id = new;
            dest.curve = curve.reversed().ok()?;
        }
        [dest.t0, dest.t1] = dest.curve.domain().ok()?;
    }
    let (top_id, first, last) = (take(), take(), take());
    for (id, curve, start_vertex_id, end_vertex_id) in [(top_id, top, ta, tb), (first, section, a, ta), (last, cut, b, tb)] {
        let [t0, t1] = curve.domain().ok()?;
        out.edges.push(EdgeRecord { id, curve, t0, t1, start_vertex_id, end_vertex_id, degenerate: false, name: None });
    }
    // Every pcurve is fitted to the edge in loop traversal order.
    // Other faces retain their original domains and coedges.
    let coedge = |surface: &crate::NurbsSurface, edge_id, forward: bool, id| {
        let e = out.edges.iter().find(|e| e.id == edge_id)?;
        let traversal = directed(e, if forward { e.start_vertex_id } else { e.end_vertex_id })?;
        let pcurve = crate::build_pcurve_on_surface(surface, &traversal).ok()?;
        Some(CoedgeRecord { id, edge_id, forward, pcurve })
    };
    for face in &mut out.shells[0].faces {
        if ![flat.id, cylinder.id, cap.id, wall.id].contains(&face.id) {
            continue;
        }
        if face.id == cylinder.id {
            face.surface = extended.clone();
            face.same_sense = extended.normal(0.5, 0.5).ok()?.dot(extended.evaluate(0.5, 0.5).ok()?.sub(other)) > 0.;
        }
        let old = &face.loops[0].coedges;
        let mut ring = Vec::new();
        for (j, co) in old.iter().enumerate() {
            let e = co.edge_id;
            let after = old[(j + 1) % old.len()].edge_id;
            ring.push(if face.id == cap.id && e == id {
                coedge(&face.surface, top_id, true, co.id)?
            } else if face.id == cylinder.id || [id, left.id, right.id, line.id, next.id].contains(&e) {
                coedge(&face.surface, e, co.forward, co.id)?
            } else {
                co.clone()
            });
            for (parent, leg, rim, trim) in [(flat.id, left.id, line.id, first), (cylinder.id, right.id, next.id, last)] {
                if face.id == parent && ((e == leg && after == rim) || (e == rim && after == leg)) {
                    ring.push(coedge(&face.surface, trim, e == leg, take())?);
                }
            }
        }
        face.loops[0].coedges = ring;
    }
    let mut boundary = Vec::new();
    for (e, forward) in [(id, along), (last, true), (top_id, false), (first, false)] {
        boundary.push(coedge(&torus, e, forward, take())?);
    }
    let mid = torus.evaluate(0.5, 0.5).ok()?;
    let same_sense = torus.normal(0.5, 0.5).ok()?.dot(mid.sub(centre.sub(n.scale(r)))) > 0.;
    out.shells[0].faces.push(FaceRecord {
        id: take(), surface: torus, same_sense,
        loops: vec![LoopRecord { id: take(), coedges: boundary }], name: name.map(str::to_string),
    });
    out.mass_properties_cache = Default::default();
    super::analyze::check_loop_self_crossings(&out, "fillet_edges").ok()?;
    if !out.validate().is_empty() {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_ARC_END") {
        eprintln!("arc end: R {big} stop {small} r {r} turn {kink}");
    }
    Some(out)
}
