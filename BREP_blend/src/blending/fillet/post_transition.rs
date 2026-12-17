//! Unequal concave rounds on all four feet of a rectangular post.
//! Keep the smaller ball as it rolls around the upright. On the larger
//! neighbour only, join it to the requested ball with a local radius law.
//! Splitting off the constant ends lets the ordinary wrap use the exact
//! same radius on both sides. The splits are tangent joins on one circle.
use super::*;
use crate::blend::{creased_rim, edge, network, rollover_surgery};
use crate::fillet::{analyze, sphere_rim};
use crate::fillet::sphere_rim::post_chart;
use crate::topology::{CoedgeRecord, VertexRecord};
use crate::AnalyticSurface;

struct Foot {
    edge: u64,
    normal: Vec3,
    radius: f64,
    ends: [u64; 2],
}

impl Foot {
    fn neighbour<'a>(&self, feet: &'a [Foot], end: usize) -> Option<&'a Foot> {
        let mut adjacent = feet.iter().filter(|f| f.edge != self.edge && f.ends.contains(&self.ends[end]));
        let other = adjacent.next()?;
        (adjacent.next().is_none() && self.normal.dot(other.normal).abs() <= 1e-9).then_some(other)
    }
}

// Distance down the wall, measured from the upright in the post's own
// frame. Use the bounded edge parameter only for finding the split.
fn split_point(arc: &EdgeRecord, end: usize, side: Vec3, reach: f64) -> Option<Vec3> {
    let at = |t: f64| {
        let u = if end == 0 { t } else { 1.0 - t };
        arc.curve.evaluate(arc.t0 + u * (arc.t1 - arc.t0)).ok()
    };
    let start = at(0.0)?;
    if start.sub(at(1.0)?).dot(side) <= 2.0 * reach {
        return None;
    }
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..48 {
        let t = 0.5 * (lo + hi);
        if start.sub(at(t)?).dot(side) < reach {
            lo = t;
        } else {
            hi = t;
        }
    }
    at(hi)
}

fn constant(r: f64) -> Vec<(f64, f64)> {
    vec![(0.0, r), (1.0, r)]
}

// At a fixed wall meridian the section centre is a distance r out
// from the wall and R+r from the sphere centre. Increasing r nests
// the concave fills between the two constant-radius sections.
fn transition(arc: &EdgeRecord, ends: [&Foot; 2], large: f64, scale: f64) -> Option<Vec<(f64, f64)>> {
    let a = arc.curve.evaluate(arc.t0).ok()?;
    let b = arc.curve.evaluate(arc.t1).ok()?;
    let length = a.sub(b).length();
    if !(length > 3.2 * scale) {
        return None;
    }
    // The integral of t⁴(1−t)⁴ has four vanishing derivatives at both
    // endpoints. Keep a constant interval at each join as well, so
    // linear interpolation of the stops also has zero slope there.
    const INTERVALS: usize = 512;
    let mut stops = Vec::with_capacity(INTERVALS + 1);
    let mut prior = 0.0;
    for k in 0..=INTERVALS {
        let f = k as f64 / INTERVALS as f64;
        let p = arc.curve.evaluate(arc.t0 + f * (arc.t1 - arc.t0)).ok()?;
        let along = a.sub(p).dot(ends[0].normal);
        if k > 0 && along <= prior {
            return None;
        }
        prior = along;
        // The contact on the sphere may move inward by up to
        // 0.6 r on this cap. Include a whole interpolation interval
        // when checking that the transition fits beside the corner.
        let margin = 1.6 * scale + length / INTERVALS as f64;
        for (end, origin, d) in [(ends[0], a, f), (ends[1], b, 1.0 - f)] {
            if d * length < margin && origin.sub(p).dot(end.normal) > 1.75 * scale {
                return None;
            }
        }
        let mut radius = large;
        for (end, d) in ends.iter().zip([f, 1.0 - f]) {
            let t = (d * length / scale - 0.2) / 1.4;
            if t < 1.0 {
                let t = t.max(0.0);
                let blend = t.powi(5) * (126.0 + t * (-420.0 + t * (540.0 + t * (-315.0 + 70.0 * t))));
                radius = end.radius + (large - end.radius) * blend.clamp(0.0, 1.0);
            }
        }
        stops.push((f, radius));
    }
    Some(stops)
}

pub(super) fn retry(
    solid: &BrepSolid,
    picks: &[Vec3],
    names: Option<&[String]>,
    sizes: &[f64],
    name: Option<&str>,
) -> Option<BrepSolid> {
    if !sphere_rim::sphere_rim_on() || network::mitre_sharp_corners_on() || network::wrap_sharp_corners_on() {
        return None;
    }
    let [shell] = solid.shells.as_slice() else { return None };
    if shell.faces.len() != 6 || !solid.cells.is_empty() {
        return None;
    }
    let sphere = shell.faces.iter().find(|f| matches!(f.surface.analytic(), Some(AnalyticSurface::Sphere { .. })))?;
    let AnalyticSurface::Sphere { frame, radius: big } = sphere.surface.analytic()? else { return None };
    let (hole, removed) = post_chart::footprint(solid, sphere)?;
    if !sphere.same_sense || hole.coedges.len() != 4 {
        return None;
    }
    let scale = sizes.iter().copied().fold(0.0, f64::max);
    // Require the complete contact loop. An unpicked half of a
    // split foot must stay sharp, even at a pole.
    let mut walls = Vec::new();
    let mut feet = Vec::new();
    for (&pick, &radius) in picks.iter().zip(sizes) {
        let id = resolve_edge_by_point(solid, pick).ok()?;
        if !hole.coedges.iter().any(|c| c.edge_id == id) {
            return None;
        }
        let (arc, faces) = analyze::edge_and_faces(solid, id).ok()?;
        let wall = faces.iter().find(|f| f.id != sphere.id)?;
        let normal = analyze::face_plane_normal(wall, pick).ok()?.1;
        let ends = [arc.start_vertex_id, arc.end_vertex_id];
        if walls.contains(&wall.id) || wall.loops.len() != 1 || ends[0] == ends[1] || !(arc.t1 > arc.t0) {
            return None;
        }
        walls.push(wall.id);
        feet.push(Foot { edge: id, normal, radius, ends });
    }
    let cap = shell.faces.iter().find(|f| f.id != sphere.id && !walls.contains(&f.id))?;
    if !matches!(cap.surface.analytic(), Some(AnalyticSurface::Plane { .. })) || cap.loops.len() != 1 {
        return None;
    }
    let (top, up) = analyze::face_plane_normal(cap, frame.origin).ok()?;
    if top.sub(frame.origin).dot(up) <= big + scale || feet.iter().any(|f| f.normal.dot(up).abs() > 1e-9) {
        return None;
    }
    let chart = crate::make_sphere_brep_framed(frame.origin, *big, feet.first()?.normal, Some(up.scale(-1.0))).ok()?;
    let mut scratch = post_chart::replace_chart(solid, sphere, chart, hole, &removed)?;
    let mut next = edge::fresh_id_source(&scratch);
    let mut query = Vec::new();
    let mut labels = names.map(|_| Vec::new());
    let mut laws = Vec::new();
    for (i, foot) in feet.iter().enumerate() {
        let ends = [foot.neighbour(&feet, 0)?, foot.neighbour(&feet, 1)?];
        let id = foot.edge;
        let (arc, _) = analyze::edge_and_faces(&scratch, id).ok()?;
        let profile = analyze::scan_dihedral(&scratch, id).ok()?;
        let a = arc.curve.evaluate(arc.t0).ok()?;
        let b = arc.curve.evaluate(arc.t1).ok()?;
        // Above 0.8 R the horizontal component of the sphere
        // normal has magnitude at most 0.6. Keep the two corner
        // regions disjoint and the radius flat between them.
        let width = a.sub(b).dot(ends[0].normal);
        if !profile.any_concave || profile.any_convex || width <= 6.0 * scale
            || ends[0].normal.add(ends[1].normal).length() > 1e-9
            || [a, b].iter().any(|p| p.sub(frame.origin).dot(up) < 0.8 * big)
        {
            return None;
        }
        let r = foot.radius;
        // Only alternate larger and smaller walls. The two transitions
        // on a large wall must fit without changing its middle section.
        let pieces = if ends.iter().all(|other| r < other.radius) {
            vec![id]
        } else if ends.iter().all(|other| r > other.radius) {
            let reach = 0.65 * scale;
            let pa = split_point(arc, 0, ends[0].normal, reach)?;
            let pb = split_point(arc, 1, ends[1].normal, reach)?;
            let cuts = [(next(), pa), (next(), pb)];
            for (id, point) in cuts {
                scratch.vertices.push(VertexRecord { id, point });
            }
            rollover_surgery::split_edge_at_vertices(&mut scratch, id, &cuts, &mut next).ok()?
        } else {
            return None;
        };
        for (k, &piece) in pieces.iter().enumerate() {
            let part = scratch.edges.iter().find(|e| e.id == piece)?;
            query.push(part.curve.evaluate((part.t0 + part.t1) * 0.5).ok()?);
            if let Some(ls) = &mut labels {
                ls.push(names?.get(i)?.clone());
            }
            laws.push(match (pieces.len(), k) {
                (1, 0) => constant(r),
                (3, 0) => constant(ends[0].radius),
                (3, 1) => transition(part, ends, r, scale)?,
                (3, 2) => constant(ends[1].radius),
                _ => return None,
            });
        }
    }
    if query.len() != 8 || !scratch.validate().is_empty() {
        return None;
    }
    let (result, outcome) = network::with_wrap_sharp_corners(|| {
        fillet_variable_network(&scratch, &query, labels.as_deref(), &laws, false, name, "fillet_edges_radii", scale)
    });
    let mut body = result.ok()?.ok()?;
    let tolerance = 1e-9 * (1.0 + crate::solid_scale(&body));
    if outcome.wrapped != 4 || outcome.failed != 0 || outcome.points.len() != 4 || body.shells.len() != 1 {
        return None;
    }
    // Only touch the four closures just built by the network.
    let mut next = edge::fresh_id_source(&body);
    let mut patches = Vec::new();
    let mut turns = Vec::new();
    for (p, [u, v]) in outcome.points {
        let mut found = body.shells[0].faces.iter().filter(|f| {
            f.surface.evaluate(u, v).is_ok_and(|q| q.sub(p).length() <= tolerance)
        });
        let id = found.next()?.id;
        if found.next().is_some() || patches.contains(&id) {
            return None;
        }
        patches.push(id);
        if let Some(turn) = record_pole(&mut body, id, up, tolerance, &mut next)? {
            turns.push(turn);
        }
    }
    for turn in turns {
        divide_wrap(&mut body, turn, &mut next)?;
    }
    body.mass_properties_cache = Default::default();
    let topology = crate::solid_euler(&body);
    if !topology.is_closed_manifold() || topology.genus != Some(0) || !body.validate().is_empty() {
        return None;
    }
    let body = crate::accept_sound(body, "fillet_edges_radii").ok()?;
    if crate::debug_flag!("BREP_DEBUG_POST_TRANSITION") {
        eprintln!("post transition: four wrapped corners at {picks:?}");
    }
    Some(body)
}

struct Turn {
    face: u64,
    u: f64,
    seam: u64,
    vertex: u64,
    cap: u64,
}

// The pole of a wrap runs along the sharp upright. If both walls face
// away from the sphere axis, this contact can descend below BOTH wall
// stops before rising to the second stop. Between the lower stop and
// the turning point it then traces the same segment twice. Give that
// segment two opposite uses on the wrap, leaving the edge between
// the two stops shared with the wall. Neither surface changes.
fn record_pole(
    body: &mut BrepSolid,
    face_id: u64,
    up: Vec3,
    tolerance: f64,
    next: &mut impl FnMut() -> u64,
) -> Option<Option<Turn>> {
    let face = body.shells.first_mut()?.faces.iter_mut().find(|f| f.id == face_id)?;
    let at = |u| face.surface.evaluate(u, 0.0).ok();
    let (a, b) = (at(0.0)?, at(1.0)?);
    let height = |u| Some(at(u)?.sub(a).dot(up));
    let end = height(1.0)?;
    if end.abs() <= tolerance {
        return None;
    }
    // For a contact direction n the squared height on the upright
    // through p is (R+r)² - |p+r n|², with a single interior minimum
    // on the outward quadrant or a monotone trace. Reject a maximum
    // or a departure from the upright.
    let mut rising = false;
    for i in 0..=64 {
        let u = i as f64 / 64.0;
        let p = at(u)?;
        if p.sub(a).sub(up.scale(height(u)?)).length() > tolerance {
            return None;
        }
        let slope = face.surface.derivatives(u, 0.0, 1).ok()?[1][0].dot(up);
        if slope < -tolerance && rising {
            return None;
        }
        rising |= slope > tolerance;
    }
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..64 {
        let l = (2.0 * lo + hi) / 3.0;
        let r = (lo + 2.0 * hi) / 3.0;
        if height(l)? < height(r)? { hi = r; } else { lo = l; }
    }
    let turn = 0.5 * (lo + hi);
    let low = end.min(0.0);
    if low - height(turn)? <= tolerance {
        return Some(None);
    }
    // Find the second image of the low stop on the other branch.
    let first_low = end > 0.0;
    let (mut left, mut right) = (turn, if first_low { 1.0 } else { 0.0 });
    for _ in 0..52 {
        let u = 0.5 * (left + right);
        if height(u)? < low { left = u; } else { right = u; }
    }
    let cross = 0.5 * (left + right);
    let [ring] = face.loops.as_mut_slice() else { return None };
    let i = ring.coedges.iter().position(|c| {
        let Ok([lo, hi]) = c.pcurve.domain() else { return false };
        let (Ok(p), Ok(q)) = (c.pcurve.evaluate(lo), c.pcurve.evaluate(hi)) else { return false };
        p.y.abs() < 1e-9 && q.y.abs() < 1e-9 && ((p.x - q.x).abs() - 1.0).abs() < 1e-9
    })?;
    let cap = ring.coedges.iter().find(|c| {
        let Ok([lo, hi]) = c.pcurve.domain() else { return false };
        let (Ok(p), Ok(q)) = (c.pcurve.evaluate(lo), c.pcurve.evaluate(hi)) else { return false };
        (p.y - 1.0).abs() < 1e-9 && (q.y - 1.0).abs() < 1e-9 && ((p.x - q.x).abs() - 1.0).abs() < 1e-9
    })?.edge_id;
    let mut wall = ring.coedges[i].clone();
    let line = body.edges.iter().find(|e| e.id == wall.edge_id)?;
    if line.curve.evaluate(line.t0).ok()?.sub(a).length() > tolerance
        || line.curve.evaluate(line.t1).ok()?.sub(b).length() > tolerance
    {
        return None;
    }
    let from = if first_low { line.start_vertex_id } else { line.end_vertex_id };
    let start = body.vertices.iter().find(|v| v.id == from)?.point;
    if start.sub(at(cross)?).length() > tolerance {
        return None;
    }
    let point = at(turn)?;
    let to = next();
    let seam = next();
    body.vertices.push(VertexRecord { id: to, point });
    let curve = crate::make_line(start, point).ok()?;
    let [t0, t1] = curve.domain().ok()?;
    body.edges.push(EdgeRecord {
        id: seam, curve, t0, t1, start_vertex_id: from, end_vertex_id: to, degenerate: false, name: None,
    });
    let uv = |u, t| crate::make_line(Vec3::new(u, 0.0, 0.0), Vec3::new(t, 0.0, 0.0)).ok();
    let (first, last) = if wall.forward { (0.0, 1.0) } else { (1.0, 0.0) };
    let before = first_low == wall.forward;
    let (down, back) = if before { (first, cross) } else { (cross, last) };
    let fall = CoedgeRecord { id: next(), edge_id: seam, forward: true, pcurve: uv(down, turn)? };
    let rise = CoedgeRecord { id: next(), edge_id: seam, forward: false, pcurve: uv(turn, back)? };
    let parts = if before {
        wall.pcurve = uv(cross, last)?;
        [fall, rise, wall]
    } else {
        wall.pcurve = uv(first, cross)?;
        [wall, fall, rise]
    };
    ring.coedges.splice(i..=i, parts);
    Some(Some(Turn { face: face_id, u: turn, seam, vertex: to, cap }))
}

// Give each monotone branch its own chart. Otherwise two preimages
// of the same point lie on a single boundary and a later intersection
// with a tangent plane can switch between them. Split by knot insertion
// so the incident sections, trims and tangent planes do not change.
fn divide_wrap(body: &mut BrepSolid, turn: Turn, next: &mut impl FnMut() -> u64) -> Option<()> {
    let Turn { face, u, seam, vertex, cap } = turn;
    let index = body.shells[0].faces.iter().position(|f| f.id == face)?;
    let surface = &body.shells[0].faces[index].surface;
    let point = surface.evaluate(u, 1.0).ok()?;
    let curve = surface.iso_curve_u(u).ok()?;
    let (lo, hi) = creased_rim::split_surface(surface, true, u).ok()?;
    let finish = next();
    body.vertices.push(VertexRecord { id: finish, point });
    rollover_surgery::split_edge_at_vertices(body, cap, &[(finish, point)], next).ok()?;
    let [t0, t1] = curve.domain().ok()?;
    let section = next();
    body.edges.push(EdgeRecord {
        id: section, curve, t0, t1, start_vertex_id: vertex, end_vertex_id: finish, degenerate: false, name: None,
    });

    // Walk from the turn to the new point on the sphere, then back
    // on the section. The complementary walk uses its other side.
    let mut first = body.shells[0].faces.remove(index);
    let ring = &mut first.loops.first_mut()?.coedges;
    let split = ring.iter().position(|c| c.edge_id == seam && c.forward)?;
    ring.rotate_left(split + 1);
    let stop = ring.iter().position(|c| {
        body.edges.iter().find(|e| e.id == c.edge_id).is_some_and(|e| {
            (if c.forward { e.end_vertex_id } else { e.start_vertex_id }) == finish
        })
    })?;
    let mut rest = ring.split_off(stop + 1);
    let uv = crate::make_line(Vec3::new(u, 0.0, 0.0), Vec3::new(u, 1.0, 0.0)).ok()?;
    ring.push(CoedgeRecord { id: next(), edge_id: section, forward: false, pcurve: uv.reversed().ok()? });
    rest.push(CoedgeRecord { id: next(), edge_id: section, forward: true, pcurve: uv });
    let leg = &ring.first()?.pcurve;
    let [a, b] = leg.domain().ok()?;
    let right = leg.evaluate(0.5 * (a + b)).ok()?.x > u;
    let mut second = first.clone();
    second.id = next();
    second.loops[0].id = next();
    second.loops[0].coedges = rest;
    second.name = first.name.as_ref().map(|name| format!("{name}_2"));
    (first.surface, second.surface) = if right { (hi, lo) } else { (lo, hi) };
    body.shells[0].faces.extend([first, second]);
    Some(())
}
