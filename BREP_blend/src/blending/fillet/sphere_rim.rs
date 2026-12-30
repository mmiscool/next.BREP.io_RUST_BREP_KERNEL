//! A round of a circle where a ball meets a face of revolution about an axis through the ball's
//! centre (`BREP_FILLET_SPHERE_RIM`, default on; `=0` restores the refusal): a plane square to the axis, a cylinder or a
//! cone about it. The rolling ball's centre then runs on a circle about the same axis, so the
//! blend is a torus patch about it and its section is the same in every plane through the axis:
//! the ball solved in one section against the other face's straight meridian and the ball's own
//! great circle. The cutter is that section (the face's meridian from the edge to its contact,
//! the ball's arc, the ball's great circle back to the edge) turned about the axis. Where the
//! edge is an open arc ending on a plane that holds the axis's direction (a side wall of a post
//! standing on the ball, or of a square hole in it), the round runs on past that end and is cut
//! by the plane: the cutter is turned past both ends and kept between the two planes.
//!
//! Anything that is not of this kind returns `None`, and the selection answers as before.
use super::*;

#[path = "post_chart.rs"]
pub(super) mod post_chart;

pub(super) fn sphere_rim_on() -> bool {
    switch!("BREP_FILLET_SPHERE_RIM", true)
}

/// The feet of planar post walls on the outside of one sphere. Opposite
/// walls add material on disjoint sides of the post. At adjacent walls
/// the ball stays on the sphere as it rolls around the sharp upright.
pub(super) fn post_feet(
    solid: &BrepSolid,
    picks: &[Vec3],
    names: Option<&[String]>,
    radii: &[f64],
    name: Option<&str>,
    outer: bool,
    wrap: impl FnOnce() -> Option<BrepSolid>,
) -> Option<BrepSolid> {
    use crate::blend::network;
    if !sphere_rim_on() || network::mitre_sharp_corners_on() || network::wrap_sharp_corners_on() {
        return None;
    }
    let trace = crate::debug_flag!("BREP_DEBUG_POST_FEET");
    let mut sphere: Option<(Vec3, f64)> = None;
    let mut walls = Vec::new();
    let mut ends = std::collections::BTreeMap::new();
    let mut split = false;
    let mut corners = 0;
    for &pick in picks {
        let id = super::edges::resolve_edge_by_point(solid, pick).ok()?;
        let (edge, faces) = super::analyze::edge_and_faces(solid, id).ok()?;
        if edge.start_vertex_id == edge.end_vertex_id || faces.len() != 2 {
            return None;
        }
        let wall = faces.iter().find(|face| matches!(face.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })))?;
        let ball = faces.iter().find(|face| face.id != wall.id)?;
        let crate::AnalyticSurface::Sphere { frame, radius } = ball.surface.analytic()? else { return None };
        let (centre, big) = *sphere.get_or_insert((frame.origin, *radius));
        let at = edge.curve.evaluate(0.5 * (edge.t0 + edge.t1)).ok()?;
        let tolerance = 1e-9 * big.max(1.0);
        if frame.origin.sub(centre).length() > tolerance || (*radius - big).abs() > tolerance
            || super::analyze::face_plane_normal(ball, at).ok()?.1.dot(at.sub(centre)) <= 0.0 {
            return None;
        }
        let profile = super::analyze::scan_dihedral(solid, id).ok()?;
        if !profile.any_concave || profile.any_convex {
            return None;
        }
        let normal = super::analyze::face_plane_normal(wall, at).ok()?.1;
        for vertex in [edge.start_vertex_id, edge.end_vertex_id] {
            if let Some((other, axis)) = ends.insert(vertex, (wall.id, normal)) {
                // A split along the same plane is not a post corner.
                if other == wall.id {
                    split = true;
                } else {
                    if normal.dot(axis).abs() > 1e-9 {
                        return None;
                    }
                    corners += 1;
                }
            }
        }
        walls.push(normal);
    }
    if !outer && !split {
        return None;
    }
    if let [a, b] = walls.as_slice() {
        if a.add(*b).length() < 1e-9 && picks[0].sub(picks[1]).dot(*a) > 0.0 {
            let mut body = solid.clone();
            for (k, &pick) in picks.iter().enumerate() {
                let id = super::picked_rim::find_again(solid, pick, &body, pick, "fillet_edges").ok()?;
                let r = if radii.len() == 1 { radii[0] } else { radii[k] };
                body = build(&body, id, r, super::edges::per_edge_name(names, name, k))?;
            }
            if trace {
                eprintln!("post feet: opposite walls");
            }
            return Some(body);
        }
    }
    if corners == 0 || radii.len() != 1 {
        return None;
    }
    let complete = |body: &BrepSolid, outcome: &network::WrapOutcome| {
        // A failed network can leave a later, plain result. Check every
        // expected closure on the returned body, not just the build count.
        let tolerance = 1e-9 * (1.0 + crate::solid_scale(body));
        outcome.failed == 0 && outcome.points.len() == corners && outcome.points.iter().all(|(point, [u, v])| {
            body.shells.iter().flat_map(|shell| &shell.faces).any(|face| {
                face.surface.evaluate(*u, *v).is_ok_and(|on| on.sub(*point).length() <= tolerance)
            })
        }) && body.validate().is_empty()
    };
    let (result, outcome) = network::with_wrap_sharp_corners(wrap);
    if trace {
        eprintln!("post feet: {corners} corners, {} wrapped, {} failed", outcome.wrapped, outcome.failed);
    }
    if let Some(body) = result.filter(|body| complete(body, &outcome)) {
        return Some(body);
    }
    let (body, outcome) = super::periodic_reseam::wrapped_round_reseamed(solid, picks, names, radii[0], name)?;
    complete(&body, &outcome).then_some(body)
}

/// A point in a section through the axis: `rho` from the axis, `a` along it, from the ball's centre.
#[derive(Clone, Copy, Debug)]
struct S {
    rho: f64,
    a: f64,
}

impl S {
    fn add(self, other: S) -> S {
        S { rho: self.rho + other.rho, a: self.a + other.a }
    }
    fn scale(self, k: f64) -> S {
        S { rho: self.rho * k, a: self.a * k }
    }
    fn dot(self, other: S) -> f64 {
        self.rho * other.rho + self.a * other.a
    }
    fn length(self) -> f64 {
        self.rho.hypot(self.a)
    }
}

fn inside(face: &FaceRecord, point: Vec3) -> bool {
    let Ok(projection) = crate::project_point_to_surface(&face.surface, point) else {
        return false;
    };
    let mut uv = [projection.u, projection.v];
    if let Ok((closed_u, closed_v)) = face.surface.closed_directions() {
        for (index, closed, domain) in [(0, closed_u, face.surface.domain_u()), (1, closed_v, face.surface.domain_v())] {
            if let (true, Ok([low, high])) = (closed, domain) {
                uv[index] = low + (uv[index] - low).rem_euclid(high - low);
            }
        }
    }
    crate::parameter_point_in_face(face, crate::Vec2 { x: uv[0], y: uv[1] }, 1e-9)
        .map(|class| class != crate::PolygonClass::Outside)
        .unwrap_or(false)
}

/// The face's own side of the edge at `corner`, along its meridian: `meridian` or its reverse,
/// read by which short step from the corner stays on the face.
fn into(face: &FaceRecord, corner: Vec3, meridian: Vec3, step: f64) -> Option<Vec3> {
    let ahead = inside(face, corner.add(meridian.scale(step)));
    let behind = inside(face, corner.add(meridian.scale(-step)));
    match (ahead, behind) {
        (true, false) => Some(meridian),
        (false, true) => Some(meridian.scale(-1.0)),
        _ => None,
    }
}

/// The plane face that ends the edge at `vertex`: the one face at the vertex besides the
/// mates, a plane holding the axis's direction. Its unit normal turned toward `toward`.
pub(super) fn end_plane(solid: &BrepSolid, vertex: u64, mates: &[u64], axis: Vec3, toward: Vec3) -> Option<(Vec3, Vec3)> {
    let at = solid.vertices.iter().find(|v| v.id == vertex)?.point;
    let mut others = Vec::new();
    for face in solid.shells.iter().flat_map(|shell| &shell.faces) {
        if mates.contains(&face.id) {
            continue;
        }
        let touches = face.loops.iter().flat_map(|l| &l.coedges).any(|coedge| {
            solid.edges.iter().any(|e| e.id == coedge.edge_id && (e.start_vertex_id == vertex || e.end_vertex_id == vertex))
        });
        if touches {
            others.push(face);
        }
    }
    let [face] = others.as_slice() else {
        return None;
    };
    let Some(crate::AnalyticSurface::Plane { u_dir, v_dir, .. }) = face.surface.analytic() else {
        return None;
    };
    let normal = u_dir.cross(*v_dir).normalized().ok()?;
    if normal.dot(axis).abs() > 1e-9 {
        return None;
    }
    let normal = if normal.dot(toward.sub(at)) >= 0.0 { normal } else { normal.scale(-1.0) };
    Some((at, normal))
}

/// The inward unit normal of the base [`half_space`] builds for `normal` and `along`: the base is
/// spanned by `along` and a side square to both, whatever `normal` leans along `along`.
pub(super) fn slab_inward(normal: Vec3, along: Vec3) -> Option<Vec3> {
    let side = normal.cross(along).normalized().ok()?;
    along.cross(side).normalized().ok()
}

/// The half-space on `normal`'s side of the plane through `point`, as a slab `span` deep.
pub(super) fn half_space(point: Vec3, normal: Vec3, along: Vec3, span: f64, name: Option<&str>) -> Option<BrepSolid> {
    let side = normal.cross(along).normalized().ok()?;
    let corner = |a: f64, b: f64| point.add(along.scale(a * span)).add(side.scale(b * span));
    let corners = [corner(-1.0, -1.0), corner(1.0, -1.0), corner(1.0, 1.0), corner(-1.0, 1.0)];
    let mut outline = Vec::with_capacity(4);
    for k in 0..4 {
        outline.push(crate::make_line(corners[k], corners[(k + 1) % 4]).ok()?);
    }
    let mut slab = extrude_profile_brep(&outline, normal, span).ok()?;
    for shell in &mut slab.shells {
        for face in &mut shell.faces {
            face.name = Some(super::tool::scaffold_tag(name));
        }
    }
    Some(slab)
}

/// The section the lane cuts: the rolling ball's arc, a chamfer's line between its two setbacks
/// (each named by its face), or a conic between the chamfer's contacts.
#[derive(Clone, Copy, Debug)]
pub(super) enum Shape {
    Round(f64),
    Chamfer { faces: [u64; 2], distances: [f64; 2] },
    Conic { setback: f64, rho: f64 },
    /// `BREP_FILLET_G2_TURNED`: the order-2 blend at the tangent offset given, bending with
    /// radius `center` at its middle ([`super::g2_turned`]).
    G2 { offset: f64, center: f64 },
}

/// The lane's round of radius `r`.
pub(super) fn build(solid: &BrepSolid, edge_id: u64, r: f64, name: Option<&str>) -> Option<BrepSolid> {
    build_shape(solid, edge_id, Shape::Round(r), name)
}

/// The lane's round of radius `r` on the run of edges every point of `picks` lies on (a rim the
/// ball's seam or pole splits in two is picked by a point on each half when tangent chains are
/// followed); `None` where they are not one run.
pub(super) fn build_picks(solid: &BrepSolid, picks: &[Vec3], r: f64, name: Option<&str>) -> Option<BrepSolid> {
    let ids: Vec<u64> = picks.iter().map(|p| super::edges::resolve_edge_by_point(solid, *p).ok()).collect::<Option<_>>()?;
    // A selection following the rim's tangent chain can run on along the ball's own seam (the
    // ball on both sides, no crease) where the rim's plane holds the seam meridian: that edge is
    // not rounded; the rest must be the rim.
    let ids: Vec<u64> = ids.into_iter().filter(|id| !is_ball_seam(solid, *id)).collect();
    build_run(solid, *ids.first()?, &ids, Shape::Round(r), name)
}

/// An edge with the one spherical face on both sides: the ball's seam or a pole.
pub(super) fn is_ball_seam(solid: &BrepSolid, edge_id: u64) -> bool {
    let Ok((_, faces)) = super::analyze::edge_and_faces(solid, edge_id) else { return false };
    !faces.is_empty()
        && faces.iter().all(|f| f.id == faces[0].id)
        && matches!(faces[0].surface.analytic(), Some(crate::AnalyticSurface::Sphere { .. }))
}

pub(super) fn build_shape(solid: &BrepSolid, edge_id: u64, shape: Shape, name: Option<&str>) -> Option<BrepSolid> {
    build_run(solid, edge_id, &[edge_id], shape, name)
}

pub(super) fn build_run(solid: &BrepSolid, edge_id: u64, picked: &[u64], shape: Shape, name: Option<&str>) -> Option<BrepSolid> {
    // The size that scales the probes and the pads.
    let r = match shape {
        Shape::Round(r) => r,
        Shape::Chamfer { distances, .. } => distances[0].max(distances[1]),
        Shape::Conic { setback, rho } => {
            if !(rho > 0.0 && rho < 1.0) {
                return None;
            }
            setback
        }
        Shape::G2 { offset, .. } => offset,
    };
    if solid.shells.len() != 1 || !(r > 0.0) || !r.is_finite() {
        return None;
    }
    let (_, faces) = super::analyze::edge_and_faces(solid, edge_id).ok()?;
    let [first, second] = faces.as_slice() else {
        return None;
    };
    let (ball_face, other) = match (first.surface.analytic(), second.surface.analytic()) {
        (Some(crate::AnalyticSurface::Sphere { .. }), Some(crate::AnalyticSurface::Sphere { .. })) => return None,
        (Some(crate::AnalyticSurface::Sphere { .. }), _) => (*first, *second),
        (_, Some(crate::AnalyticSurface::Sphere { .. })) => (*second, *first),
        _ => return None,
    };
    let Some(crate::AnalyticSurface::Sphere { frame, radius: big }) = ball_face.surface.analytic() else {
        return None;
    };
    let (centre, big) = (frame.origin, *big);
    // The other face's axis, which must pass through the ball's centre.
    let axis = match other.surface.analytic()? {
        crate::AnalyticSurface::Plane { u_dir, v_dir, .. } => u_dir.cross(*v_dir).normalized().ok()?,
        crate::AnalyticSurface::RuledRevolution { frame, .. } => {
            if frame.origin.sub(centre).cross(frame.axis).length() > 1e-9 * (1.0 + big) {
                return None;
            }
            frame.axis
        }
        _ => return None,
    };
    let scale = big.max(1.0);
    // The run of edges between the other face and the ball that holds this one: the ball may be
    // more than one face (a boolean can leave a sliver of it between its seam and a wall), each
    // carrying the one sphere.
    let same_ball = |face: &FaceRecord| {
        matches!(face.surface.analytic(), Some(crate::AnalyticSurface::Sphere { frame, radius })
            if frame.origin.sub(centre).length() <= 1e-9 * scale && (radius - big).abs() <= 1e-9 * scale)
    };
    let shared: Vec<&EdgeRecord> = solid
        .edges
        .iter()
        .filter(|e| {
            let (_, f) = super::analyze::edge_and_faces(solid, e.id).unwrap_or((e, Vec::new()));
            f.len() == 2 && f.iter().any(|x| x.id != other.id && same_ball(x)) && f.iter().any(|x| x.id == other.id)
        })
        .collect();
    let mut run: Vec<&EdgeRecord> = vec![shared.iter().find(|e| e.id == edge_id).copied()?];
    loop {
        let ends: Vec<u64> = run.iter().flat_map(|e| [e.start_vertex_id, e.end_vertex_id]).collect();
        let next = shared.iter().find(|e| !run.iter().any(|x| x.id == e.id) && (ends.contains(&e.start_vertex_id) || ends.contains(&e.end_vertex_id)));
        match next {
            Some(e) => run.push(e),
            None => break,
        }
    }
    if !picked.iter().all(|id| run.iter().any(|e| e.id == *id)) {
        return None;
    }
    let mut count: std::collections::BTreeMap<u64, usize> = std::collections::BTreeMap::new();
    for e in &run {
        *count.entry(e.start_vertex_id).or_default() += 1;
        *count.entry(e.end_vertex_id).or_default() += 1;
    }
    let free: Vec<u64> = count.iter().filter(|(_, n)| **n == 1).map(|(v, _)| *v).collect();
    // Every face of the ball along the run (one, or more where a boolean left a sliver of it).
    let balls: Vec<&FaceRecord> = {
        let mut balls: Vec<&FaceRecord> = vec![ball_face];
        for e in &run {
            if let Ok((_, f)) = super::analyze::edge_and_faces(solid, e.id) {
                for x in f {
                    if x.id != other.id && !balls.iter().any(|b| b.id == x.id) {
                        balls.push(x);
                    }
                }
            }
        }
        balls
    };
    let ball_ids: Vec<u64> = balls.iter().map(|b| b.id).collect();
    let closed = free.is_empty();
    if !closed && free.len() != 2 {
        return None;
    }
    // Section frame at a point of the edge: e0 the radial there, e1 = axis × e0.
    let own = run[0];
    let mid = own.curve.evaluate(0.5 * (own.t0 + own.t1)).ok()?;
    let mid = if matches!(shape, Shape::Chamfer { .. }) && crate::switch!("BREP_CHAMFER_SPHERE_STOP", true) {
        super::chamfer_extent::chamfer_section::midpoint(solid, other, centre, axis, big, mid).unwrap_or(mid)
    } else {
        mid
    };
    let a_e = mid.sub(centre).dot(axis);
    let radial = mid.sub(centre).sub(axis.scale(a_e));
    let rho_e = radial.length();
    if !(rho_e > 1e-9 * scale) || (rho_e.hypot(a_e) - big).abs() > 1e-7 * scale {
        return None;
    }
    let mut e0 = radial.scale(1.0 / rho_e);
    let mut e1 = axis.cross(e0);
    let phi = |p: Vec3| p.sub(centre).dot(e1).atan2(p.sub(centre).dot(e0));
    // Each end's angle and its vertex, low end first; then the section is moved to the middle.
    let mut span = [-std::f64::consts::PI, std::f64::consts::PI];
    let mut ends = [0u64; 2];
    if !closed {
        let point = |v: u64| solid.vertices.iter().find(|x| x.id == v).map(|x| x.point);
        let (p0, p1) = (point(free[0])?, point(free[1])?);
        let (f0, f1) = (phi(p0), phi(p1));
        // The arc that holds the edge's middle (phi = 0) runs between them through 0.
        if !(f0 * f1 < 0.0) {
            return None;
        }
        let (low, high) = if f0 < f1 { ((f0, free[0]), (f1, free[1])) } else { ((f1, free[1]), (f0, free[0])) };
        let middle = 0.5 * (low.0 + high.0);
        let turned = e0.scale(middle.cos()).add(e1.scale(middle.sin()));
        e1 = axis.cross(turned);
        e0 = turned;
        span = [low.0 - middle, high.0 - middle];
        ends = [low.1, high.1];
    }
    let corner3 = centre.add(axis.scale(a_e)).add(e0.scale(rho_e));
    let to3 = |p: S, along: Vec3| centre.add(along.scale(p.rho)).add(axis.scale(p.a));
    // The two faces' sides of the edge, in the section: each face's meridian, turned into it.
    let tangent = e1;
    let (_, ball_out) = super::analyze::face_plane_normal(balls[0], corner3).ok()?;
    let (_, other_out) = super::analyze::face_plane_normal(other, corner3).ok()?;
    let step = 1e-3 * r.min(rho_e);
    let into_ball = {
        let meridian = ball_out.cross(tangent).normalized().ok()?;
        balls.iter().find_map(|b| into(b, corner3, meridian, step))?
    };
    let into_other = into(other, corner3, other_out.cross(tangent).normalized().ok()?, step)?;
    let convex = into_other.dot(ball_out) < -1e-9 || into_ball.dot(other_out) < -1e-9;
    let concave = into_other.dot(ball_out) > 1e-9 || into_ball.dot(other_out) > 1e-9;
    if convex == concave {
        return None;
    }
    let in_section = |v: Vec3| S { rho: v.dot(e0), a: v.dot(axis) };
    let corner = S { rho: rho_e, a: a_e };
    let u = in_section(into_other);
    // The ball's side of the other face: into the material where the edge is convex.
    let n = in_section(if convex { other_out.scale(-1.0) } else { other_out });
    if (u.length() - 1.0).abs() > 1e-9 || (n.length() - 1.0).abs() > 1e-9 {
        return None;
    }
    let ball_into = in_section(into_ball);
    // The great circle's point a chord `d` from the corner, on the ball face's side.
    let along_ball = |d: f64| -> Option<S> {
        if !(d < 2.0 * big) {
            return None;
        }
        let turn = 2.0 * (d / (2.0 * big)).asin();
        [turn, -turn]
            .into_iter()
            .map(|angle| {
                let (sn, cs) = angle.sin_cos();
                S { rho: corner.rho * cs - corner.a * sn, a: corner.rho * sn + corner.a * cs }
            })
            .find(|p| p.add(corner.scale(-1.0)).dot(ball_into) > 0.0)
    };
    // The middle of the section: the ball's arc (its centre), or the conic's apex and weight.
    #[derive(Clone, Copy)]
    enum Middle {
        Arc(S, f64),
        Line,
        Conic(S, f64),
        Quintic([S; 6]),
    }
    let (foot, touch, middle) = match shape {
        Shape::Round(r) | Shape::G2 { offset: r, .. } => {
            let material_inside = ball_out.dot(corner3.sub(centre)) > 0.0;
            let reach = if material_inside == convex { big - r } else { big + r };
            if !(reach > 0.0) {
                return None;
            }
            // The centre: r off the other face's meridian, `reach` from the ball's centre;
            // |p0 + s·u| = reach.
            let p0 = corner.add(n.scale(r));
            let (b, c) = (p0.dot(u), p0.dot(p0) - reach * reach);
            let disc = b * b - c;
            if !(disc >= 0.0) {
                return None;
            }
            let s = [-b - disc.sqrt(), -b + disc.sqrt()].into_iter().filter(|s| *s > 1e-12 * scale).fold(f64::INFINITY, f64::min);
            if !s.is_finite() {
                return None;
            }
            let o = p0.add(u.scale(s));
            (corner.add(u.scale(s)), o.scale(big / reach), Middle::Arc(o, r))
        }
        Shape::Chamfer { faces, distances } => {
            let on = |face: u64| faces.iter().position(|f| *f == face).map(|k| distances[k]);
            let (d_other, d_ball) = (on(other.id)?, ball_ids.iter().find_map(|id| on(*id))?);
            (corner.add(u.scale(d_other)), along_ball(d_ball)?, Middle::Line)
        }
        Shape::Conic { setback, rho } => {
            let foot = corner.add(u.scale(setback));
            let touch = along_ball(setback)?;
            // The apex: the other face's meridian meets the ball's tangent at its contact,
            // p·touch = R².
            let across = u.dot(touch);
            if !(across.abs() > 1e-12) {
                return None;
            }
            let apex = corner.add(u.scale((big * big - corner.dot(touch)) / across));
            (foot, touch, Middle::Conic(apex, rho / (1.0 - rho)))
        }
    };
    let _ = n;
    // The order-2 section between the round's contacts.
    let middle = match (shape, middle) {
        (Shape::G2 { center, .. }, Middle::Arc(o, _)) => {
            let p = |s: S| [s.rho, s.a];
            let q = super::g2_turned::section(p(corner), p(foot), p(touch), p(o), big, center)?;
            Middle::Quintic(q.map(|v| S { rho: v[0], a: v[1] }))
        }
        (Shape::G2 { .. }, _) => return None,
        (_, middle) => middle,
    };
    // Both contacts on their faces, in the middle section.
    if !inside(other, to3(foot, e0)) || !balls.iter().any(|b| inside(b, to3(touch, e0))) {
        return None;
    }
    if !(touch.add(corner.scale(-1.0)).dot(ball_into) > 0.0) || !(foot.add(corner.scale(-1.0)).dot(u) > 0.0) {
        return None;
    }
    // The cutter turned past each end by `pad`, kept between the end planes.
    let profile_at = |angle: f64| -> Option<Vec<NurbsCurve>> {
        let along = e0.scale(angle.cos()).add(e1.scale(angle.sin()));
        let (c3, f3, t3) = (to3(corner, along), to3(foot, along), to3(touch, along));
        let arc = |centre: Vec3, from: Vec3, to: Vec3, radius: f64| -> Option<NurbsCurve> {
            let x = from.sub(centre).scale(1.0 / radius);
            let towards = to.sub(centre).scale(1.0 / radius);
            let y = towards.sub(x.scale(towards.dot(x))).normalized().ok()?;
            let sweep = towards.dot(y).atan2(towards.dot(x));
            crate::make_arc(centre, x, y, radius, 0.0, sweep).ok()
        };
        let wall = match middle {
            Middle::Arc(o, r) => arc(to3(o, along), f3, t3, r)?,
            Middle::Line => crate::make_line(f3, t3).ok()?,
            Middle::Conic(apex, w) => {
                let a3 = to3(apex, along);
                let pole = |p: Vec3, w: f64| crate::Vec4 { x: p.x * w, y: p.y * w, z: p.z * w, w };
                NurbsCurve::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], vec![pole(f3, 1.0), pole(a3, w), pole(t3, 1.0)]).ok()?
            }
            Middle::Quintic(q) => {
                let poles = q.iter().map(|s| {
                    let p = to3(*s, along);
                    crate::Vec4 { x: p.x, y: p.y, z: p.z, w: 1.0 }
                });
                NurbsCurve::new(5, [[0.0; 6], [1.0; 6]].concat(), poles.collect()).ok()?
            }
        };
        Some(vec![crate::make_line(c3, f3).ok()?, wall, arc(centre, t3, c3, big)?])
    };
    let mut section_points = vec![corner, foot, touch];
    match middle {
        Middle::Arc(o, r) => section_points.extend([o.add(u.scale(r)), o.add(u.scale(-r)), o.add(S { rho: r, a: 0.0 }), o.add(S { rho: -r, a: 0.0 })]),
        Middle::Conic(apex, _) => section_points.push(apex),
        Middle::Quintic(q) => section_points.extend(q),
        Middle::Line => {}
    }
    // The wall is the profile's second curve's face; the rest is scaffold.
    let tagged = |mut tool: BrepSolid| {
        let mut index = 0usize;
        for shell in &mut tool.shells {
            for face in &mut shell.faces {
                face.name = if index == 1 { name.map(str::to_string) } else { Some(super::tool::scaffold_tag(name)) };
                index += 1;
            }
        }
        tool
    };
    let mut tool;
    let mut pad = 0.0;
    if closed {
        tool = tagged(revolve_profile_brep_seamed(&profile_at(0.0)?, centre, axis, std::f64::consts::TAU).ok()?);
    } else {
        let mid3 = corner3;
        let mates: Vec<u64> = ball_ids.iter().copied().chain([other.id]).collect();
        let planes = [end_plane(solid, ends[0], &mates, axis, mid3)?, end_plane(solid, ends[1], &mates, axis, mid3)?];
        // Past each end every section point of the profile is beyond that end's plane.
        let beyond = |angle: f64, plane: (Vec3, Vec3)| {
            let along = e0.scale(angle.cos()).add(e1.scale(angle.sin()));
            section_points.iter().all(|p| to3(*p, along).sub(plane.0).dot(plane.1) < -1e-6 * scale)
        };
        pad = 0.02;
        while !(beyond(span[0] - pad, planes[0]) && beyond(span[1] + pad, planes[1])) {
            pad *= 2.0;
            if pad > 0.5 {
                return None;
            }
        }
        let sweep = span[1] - span[0] + 2.0 * pad;
        if sweep >= std::f64::consts::TAU {
            return None;
        }
        tool = tagged(revolve_profile_brep_seamed(&profile_at(span[0] - pad)?, centre, axis, sweep).ok()?);
        let extent = 8.0 * (big + rho_e + r);
        for (point, normal) in planes {
            let slab = half_space(point, normal, axis, extent, name)?;
            let options = BooleanOptions { merge_coplanar_faces: false, ..BooleanOptions::default() };
            tool = super::corner_note::noted(crate::boolean_operation_with_diagnostics(&tool, &slab, BooleanOperation::Intersect, &options))?.value;
        }
    }
    let before = crate::solid_mass_properties(solid).ok()?.volume;
    let built = super::corner_note::noted(super::tool::apply_tool_exact(solid, &tool, convex))?;
    let built = super::tool::settle_cutter_scaffold(built);
    if !built.validate().is_empty() {
        return None;
    }
    let after = crate::solid_mass_properties(&built).ok()?.volume;
    if convex != (after < before) {
        return None;
    }
    if brep_geometry::env_read::var_os("BREP_DEBUG_SPHERE_RIM").is_some() {
        eprintln!(
            "sphere rim: edge {edge_id} {shape:?} convex {convex} closed {closed} edges {} pad {pad:.3} volume {after:.9}",
            run.len()
        );
    }
    Some(built)
}
