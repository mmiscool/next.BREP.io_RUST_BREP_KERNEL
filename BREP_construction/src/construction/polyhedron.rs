//! A closed polyhedron from its corners and its planar polygon faces.
//!
//! Each face is a plane patch sized to the face itself (its polygon and a
//! tenth of its extent around it), trimmed by the polygon's straight edges;
//! the faces are sewn along their shared edges. A patch sized to its face
//! keeps every quantity read through its parameters (area, moments) at the
//! precision of the face, wherever the face stands.

use crate::{face_from_surface_trimmed, make_line, point_in_polygon, solid_from_sheets, BrepSolid, KernelRefusal, KernelStage, NurbsSurface, OrRefuse, Vec2, Vec3, Vec4};
use std::collections::HashMap;

/// The prefix of every refusal of this module.
pub const POLYHEDRON_REFUSAL: &str = "polyhedron";

fn input(what: &'static str, message: String) -> KernelRefusal {
    KernelRefusal::input(KernelStage::Collect, what, format!("{POLYHEDRON_REFUSAL}: {message}"))
}

/// The closed polyhedron whose faces are the polygons `faces` over `points`:
/// each face a loop of point indices running counter-clockwise seen from
/// outside, flat (every corner within a billionth of the polyhedron's size
/// of its plane), its consecutive corners distinct.
///
/// Refuses fewer than four faces, a face of fewer than three corners, an
/// index past `points`, a face that is not flat or has no area, faces that
/// do not close (every edge must be used once each way) and closed parts
/// other than one outer shell holding voids (each void's faces turned into
/// it, its corners inside the outer shell and outside every other void).
///
/// The solid's shells are the closed parts, numbered by their first face,
/// each holding its faces in the order given.
pub fn make_polyhedron_brep(points: &[Vec3], faces: &[Vec<usize>]) -> Result<BrepSolid, KernelRefusal> {
    make_pierced_polyhedron_brep(points, faces, &[])
}

/// [`make_polyhedron_brep`] with holes in its faces: each of `holes` is the
/// index of a face and a loop of corners inside that face, in its plane,
/// running clockwise seen from outside. A polyhedron of several closed parts
/// takes none.
///
/// Refuses, besides, a hole that runs the other way, that does not lie wholly
/// inside its face, or that touches, crosses or holds another; and a loop of
/// a face with holes that touches or crosses itself.
pub fn make_pierced_polyhedron_brep(points: &[Vec3], faces: &[Vec<usize>], holes: &[(usize, Vec<usize>)]) -> Result<BrepSolid, KernelRefusal> {
    if faces.len() < 4 {
        return Err(input("polyhedron_faces", format!("{} faces bound no solid", faces.len())));
    }
    if let Some(f) = faces.iter().position(|face| face.len() < 3) {
        return Err(input("polyhedron_face", format!("face {f} has fewer than three corners")));
    }
    if holes.iter().any(|(f, hole)| *f >= faces.len() || hole.len() < 3) {
        return Err(input("polyhedron_hole", "a hole has fewer than three corners, or names a face past the faces".into()));
    }
    // Every loop with its face, the faces' outlines first.
    let loops: Vec<(usize, &Vec<usize>)> = faces.iter().enumerate().chain(holes.iter().map(|(f, hole)| (*f, hole))).collect();
    if loops.iter().flat_map(|(_, l)| l.iter()).any(|&i| i >= points.len()) {
        return Err(input("polyhedron_index", "a face names a corner past the points".into()));
    }
    let used: Vec<Vec3> = faces.iter().flatten().map(|&i| points[i]).collect();
    let flat = flatness(used.iter().copied());
    if !(flat.is_finite() && flat > 0.0) {
        return Err(input("polyhedron_extent", "the corners have no extent".into()));
    }
    let mut sides: HashMap<(usize, usize), usize> = HashMap::new();
    for &(f, face) in &loops {
        for k in 0..face.len() {
            let (a, b) = (face[k], face[(k + 1) % face.len()]);
            if a == b || sides.insert((a, b), f).is_some() {
                return Err(input("polyhedron_closure", format!("face {f} repeats a corner or an edge another face runs the same way")));
            }
        }
    }
    if sides.keys().any(|&(a, b)| !sides.contains_key(&(b, a))) {
        return Err(input("polyhedron_closure", "the faces do not close: an edge has no face on its other side".into()));
    }
    // The closed parts: faces reaching one another across edges.
    let mut holes_of: Vec<Vec<&Vec<usize>>> = vec![Vec::new(); faces.len()];
    holes.iter().for_each(|(f, hole)| holes_of[*f].push(hole));
    let mut part = vec![usize::MAX; faces.len()];
    let mut parts = 0;
    for start in 0..faces.len() {
        if part[start] != usize::MAX {
            continue;
        }
        part[start] = parts;
        let mut stack = vec![start];
        while let Some(f) = stack.pop() {
            for face in std::iter::once(&faces[f]).chain(holes_of[f].iter().copied()) {
                for k in 0..face.len() {
                    let other = sides[&(face[(k + 1) % face.len()], face[k])];
                    if part[other] == usize::MAX {
                        part[other] = parts;
                        stack.push(other);
                    }
                }
            }
        }
        parts += 1;
    }
    if parts > 1 {
        if !holes.is_empty() {
            return Err(input("polyhedron_parts", "faces with holes form more than one closed part".into()));
        }
        nested_shells(points, faces, &part, parts)?;
    }
    let line = |a: usize, b: usize| make_line(points[a], points[b]).or_refuse(KernelStage::Collect, "polyhedron.edge");
    let mut sheets = Vec::with_capacity(faces.len());
    for (f, face) in faces.iter().enumerate() {
        let corners: Vec<Vec3> = face.iter().map(|&i| points[i]).collect();
        let Some((centre, area)) = face_plane(&corners, flat) else { return Err(input("polyhedron_face", format!("face {f} has no area"))) };
        let n = area.scale(1.0 / area.length());
        if face.iter().chain(holes_of[f].iter().copied().flatten()).any(|&i| points[i].sub(centre).dot(n).abs() > flat) {
            return Err(input("polyhedron_flat", format!("face {f} is not flat")));
        }
        // In-plane axes from the face's longest reach from its centre.
        let far = face.iter().map(|&i| points[i].sub(centre)).fold(Vec3::new(0.0, 0.0, 0.0), |a, b| if b.length() > a.length() { b } else { a });
        let e1 = far.sub(n.scale(far.dot(n))).scale(1.0 / far.length());
        let e2 = n.cross(e1);
        if !holes_of[f].is_empty() {
            let drawn = |l: &Vec<usize>| l.iter().map(|&i| points[i].sub(centre)).map(|d| Vec2 { x: d.dot(e1), y: d.dot(e2) }).collect::<Vec<_>>();
            let holes: Vec<Vec<Vec2>> = holes_of[f].iter().copied().map(drawn).collect();
            holes_inside(&drawn(face), &holes, flat).map_err(|what| input("polyhedron_hole", format!("face {f}: {what}")))?;
        }
        let (mut u0, mut u1, mut v0, mut v1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
        for &i in face {
            let d = points[i].sub(centre);
            (u0, u1, v0, v1) = (u0.min(d.dot(e1)), u1.max(d.dot(e1)), v0.min(d.dot(e2)), v1.max(d.dot(e2)));
        }
        let margin = 0.1 * (u1 - u0).max(v1 - v0);
        let (u0, u1, v0, v1) = (u0 - margin, u1 + margin, v0 - margin, v1 + margin);
        let corner = |u: f64, v: f64| Vec4::from_point(centre.add(e1.scale(u)).add(e2.scale(v)), 1.0);
        let plane = NurbsSurface::new(1, 1, vec![0.0, 0.0, 1.0, 1.0], vec![0.0, 0.0, 1.0, 1.0], vec![vec![corner(u0, v0), corner(u0, v1)], vec![corner(u1, v0), corner(u1, v1)]])
            .or_refuse(KernelStage::Collect, "polyhedron.face")?;
        let edges = std::iter::once(face)
            .chain(holes_of[f].iter().copied())
            .map(|l| (0..l.len()).map(|k| line(l[k], l[(k + 1) % l.len()])).collect::<Result<Vec<_>, _>>())
            .collect::<Result<Vec<_>, _>>()?;
        sheets.push(face_from_surface_trimmed(&plane, &edges)?);
    }
    solid_from_sheets(&sheets, flat)
}

/// How far a corner may stand off its face's plane in a polyhedron of these corners: a billionth of its size, and the
/// round-off of the coordinates themselves. Zero where they have no extent.
pub(crate) fn flatness(corners: impl Iterator<Item = Vec3>) -> f64 {
    let (mut low, mut high, mut reach) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3], 0.0f64);
    for p in corners {
        for (k, x) in [p.x, p.y, p.z].into_iter().enumerate() {
            (low[k], high[k], reach) = (low[k].min(x), high[k].max(x), reach.max(x.abs()));
        }
    }
    let size = Vec3::new(high[0] - low[0], high[1] - low[1], high[2] - low[2]).length();
    if size > 0.0 { 1e-9 * size + 16.0 * f64::EPSILON * reach } else { 0.0 }
}

/// The centre of a face with these corners and twice its area along its outward normal; `None` where it has none beside `flat`.
pub(crate) fn face_plane(corners: &[Vec3], flat: f64) -> Option<(Vec3, Vec3)> {
    // Newell's normal: the polygon's area vector, along its outward normal.
    // Read about the face's own centre, so its size and not its place sets the round-off.
    let centre = corners.iter().fold(Vec3::new(0.0, 0.0, 0.0), |s, &p| s.add(p)).scale(1.0 / corners.len() as f64);
    let mut area = Vec3::new(0.0, 0.0, 0.0);
    for k in 0..corners.len() {
        let (p, q) = (corners[k].sub(centre), corners[(k + 1) % corners.len()].sub(centre));
        area = area.add(Vec3::new((p.y - q.y) * (p.z + q.z), (p.z - q.z) * (p.x + q.x), (p.x - q.x) * (p.y + q.y)));
    }
    (area.length() > flat * flat).then_some((centre, area))
}

/// Whether `holes` lie in a face as holes do: every loop simple, each hole
/// clockwise about its inside (`outline` runs the other way), strictly inside
/// the outline and outside every other hole. Loops within `near` of one
/// another touch, and so do those that cannot be told apart.
fn holes_inside(outline: &[Vec2], holes: &[Vec<Vec2>], near: f64) -> Result<(), &'static str> {
    let sides = |l: &[Vec2]| (0..l.len()).map(|k| [l[k], l[(k + 1) % l.len()]]).collect::<Vec<_>>();
    let loops: Vec<Vec<[Vec2; 2]>> = std::iter::once(outline).chain(holes.iter().map(Vec::as_slice)).map(sides).collect();
    for (i, own) in loops.iter().enumerate() {
        let n = own.len();
        for (k, side) in own.iter().enumerate() {
            // The next side shares a corner: they touch elsewhere only where one folds back along the other.
            let next = own[(k + 1) % n];
            if on_side(next[1], *side, near) || on_side(side[0], next, near) || own[..k].iter().enumerate().any(|(j, other)| j + 1 != k && (j + n - 1 != k) && sides_meet(*side, *other, near)) {
                return Err("a loop touches or crosses itself");
            }
            if loops[..i].iter().flatten().any(|other| sides_meet(*side, *other, near)) {
                return Err("a hole touches or crosses the outline or another hole");
            }
        }
    }
    // Loops that do not meet lie wholly inside or outside one another: one corner tells.
    for (i, hole) in holes.iter().enumerate() {
        // Twice its area, summed about its own corner so that its size and not its place sets the round-off; and that round-off.
        let (area, unsure) = (0..hole.len()).fold((0.0, 0.0), |(area, unsure), k| {
            let from = |p: Vec2| (p.x - hole[0].x, p.y - hole[0].y);
            let (a, b) = (from(hole[k]), from(hole[(k + 1) % hole.len()]));
            (area + (a.0 * b.1 - a.1 * b.0), unsure + 4.0 * f64::EPSILON * hole.len() as f64 * a.0.hypot(a.1) * b.0.hypot(b.1))
        });
        if !(area < -unsure) {
            return Err(if area > unsure { "a hole runs the wrong way round" } else { "which way a hole runs cannot be told" });
        }
        if point_in_polygon(hole[0], outline, near) != "in" {
            return Err("a hole does not lie inside the face");
        }
        if holes.iter().enumerate().any(|(j, other)| j != i && point_in_polygon(hole[0], other, near) != "out") {
            return Err("a hole lies inside another");
        }
    }
    Ok(())
}

/// Whether `p` is within `near` of the side; so is a corner that is no number.
fn on_side(p: Vec2, [a, b]: [Vec2; 2], near: f64) -> bool {
    !(p.distance_to_segment(a, b, 0.0) > near)
}

/// Whether two sides that share no corner cross, or come within `near` of one another.
fn sides_meet([a, b]: [Vec2; 2], [c, d]: [Vec2; 2], near: f64) -> bool {
    let beyond = |a: f64, b: f64, c: f64, d: f64| a.max(b) + near < c.min(d) || c.max(d) + near < a.min(b);
    if beyond(a.x, b.x, c.x, d.x) || beyond(a.y, b.y, c.y, d.y) {
        return false;
    }
    // Every end clear of the other side: then the turns are certain where the sides cross.
    let turn = |a: Vec2, b: Vec2, p: Vec2| (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x) > 0.0;
    let ends = on_side(a, [c, d], near) || on_side(b, [c, d], near) || on_side(c, [a, b], near) || on_side(d, [a, b], near);
    ends || (turn(a, b, c) != turn(a, b, d) && turn(c, d, a) != turn(c, d, b))
}

/// More than one closed part is one solid only as one outer shell (its
/// faces outward: positive volume) holding voids (faces turned into the void:
/// negative volume), each void's corners inside the outer shell and outside
/// every other void. Anything else, bodies apart or touching, is refused.
fn nested_shells(points: &[Vec3], faces: &[Vec<usize>], part: &[usize], parts: usize) -> Result<(), KernelRefusal> {
    let refused = || input("polyhedron_parts", "the faces form more than one closed part, not one shell with voids inside it".into());
    let shell = |p: usize| faces.iter().zip(part).filter(move |(_, &q)| q == p).map(|(f, _)| f);
    // Each part's triangles, fanned from its face's first corner.
    let triangles = |p: usize| shell(p).flat_map(|f| (1..f.len() - 1).map(move |k| [points[f[0]], points[f[k]], points[f[k + 1]]]));
    let volume = |p: usize| triangles(p).map(|[a, b, c]| a.dot(b.cross(c))).sum::<f64>() / 6.0;
    // Winding number of the part about `x` (its solid angle over 4 pi); NaN on the part's surface.
    let winding = |p: usize, x: Vec3| {
        let angle: f64 = triangles(p)
            .map(|[a, b, c]| {
                let (a, b, c) = (a.sub(x), b.sub(x), c.sub(x));
                let (la, lb, lc) = (a.length(), b.length(), c.length());
                let numerator = a.dot(b.cross(c));
                let denominator = la * lb * lc + a.dot(b) * lc + a.dot(c) * lb + b.dot(c) * la;
                if la == 0.0 || lb == 0.0 || lc == 0.0 { f64::NAN } else { 2.0 * numerator.atan2(denominator) }
            })
            .sum();
        angle / (4.0 * std::f64::consts::PI)
    };
    let volumes: Vec<f64> = (0..parts).map(volume).collect();
    let outer: Vec<usize> = (0..parts).filter(|&p| volumes[p] > 0.0).collect();
    let [outer] = outer[..] else { return Err(refused()) };
    let corners = |p: usize| shell(p).flatten().map(|&i| points[i]);
    for void in (0..parts).filter(|&p| p != outer) {
        if !(volumes[void] < 0.0) || !corners(void).all(|x| (winding(outer, x) - 1.0).abs() < 0.25) {
            return Err(refused());
        }
        let apart = (0..parts).filter(|&q| q != outer && q != void).all(|q| corners(void).all(|x| winding(q, x).abs() < 0.25));
        if !apart {
            return Err(refused());
        }
    }
    Ok(())
}

