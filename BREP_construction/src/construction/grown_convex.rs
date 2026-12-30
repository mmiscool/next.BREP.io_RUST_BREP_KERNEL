//! A convex polyhedron grown by a ball: every point within `radius` of the
//! convex hull of some points, exactly. It is the hull of balls of one radius
//! and the Minkowski sum of a convex polyhedron with a ball.
//!
//! The surface follows the hull's Gauss map. Each face of the hull, moved out
//! by the radius along its normal, is a flat face. Each edge is a sector of
//! the cylinder about it, from one face's normal to the other's. Each corner
//! is the patch of the ball about it that lies between its faces' normals,
//! bounded by the cylinders' end arcs. All edges are lines and circle arcs.
//!
//! Points that span no volume grow too:
//! - points in a plane make a rounded plate (two flat faces, a half cylinder
//!   along each side, a lune of the ball at each corner);
//! - points on a line make a capsule;
//! - one point makes a ball.
//!
//! Whether points are one point, on one line or in one plane is decided by
//! the kernel tolerance rule ([`crate::Resolution`]) over the grown body.
//! A face, an edge's sector or a corner's patch narrower than that across is
//! refused by name (`grown_convex_sliver`) rather than built as a sliver.

use crate::{
    convex_hull_polyhedron, face_from_surface, face_from_surface_trimmed, make_arc, make_line, make_plane, make_revolution, make_sphere_surface_framed, solid_from_sheets, BrepSolid,
    KernelRefusal, KernelStage, NurbsCurve, NurbsSurface, Resolution, Vec3,
};
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

/// The prefix of every refusal of this module.
pub const GROWN_CONVEX_REFUSAL: &str = "grown_convex";

fn refuse(what: &'static str, message: impl Into<String>) -> KernelRefusal {
    KernelRefusal::input(KernelStage::Collect, what, format!("{GROWN_CONVEX_REFUSAL}: {}", message.into()))
}

fn geometry<T>(r: Result<T, String>, what: &str) -> Result<T, KernelRefusal> {
    r.map_err(|e| KernelRefusal::input(KernelStage::Collect, "grown_convex_geometry", format!("{GROWN_CONVEX_REFUSAL}: {what}: {e}")))
}

/// The points' convex hull grown by `radius`, as a solid. Refuses a radius
/// that is not a positive finite number, a point that is not finite and no
/// points (`grown_convex_input`), and a part narrower than the tolerance
/// (`grown_convex_sliver`).
pub fn grown_convex_brep(points: &[Vec3], radius: f64) -> Result<BrepSolid, KernelRefusal> {
    if !(radius.is_finite() && radius > 0.0) {
        return Err(refuse("grown_convex_input", format!("the radius {radius} is not a positive number")));
    }
    if points.is_empty() || points.iter().any(|p| !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite())) {
        return Err(refuse("grown_convex_input", "no points, or a point that is not finite"));
    }
    // The tolerance over the grown body's box.
    let grown = points.iter().flat_map(|p| {
        (0..8).map(move |k| Vec3::new(p.x + if k & 1 == 1 { radius } else { -radius }, p.y + if k & 2 == 2 { radius } else { -radius }, p.z + if k & 4 == 4 { radius } else { -radius }))
    });
    let tol = Resolution::of_points(grown).map(|r| r.r).ok_or_else(|| refuse("grown_convex_input", "the points have no finite extent"))?;
    let sheets = match span(points, tol) {
        Span::Point(c) => vec![ball(c, radius)?],
        Span::Line(a, b) => capsule(a, b, radius)?,
        Span::Plane(corners, n) => plate(&corners, n, radius, tol)?,
        Span::Solid => solid(points, radius, tol)?,
    };
    solid_from_sheets(&sheets, tol)
}

enum Span {
    Point(Vec3),
    Line(Vec3, Vec3),
    /// The corners of the points' hull in their plane, counter-clockwise
    /// about the normal.
    Plane(Vec<Vec3>, Vec3),
    Solid,
}

/// How many dimensions the points span, within `tol`.
fn span(points: &[Vec3], tol: f64) -> Span {
    let first = points[0];
    let far = |from: Vec3| points.iter().copied().max_by(|a, b| a.sub(from).length().total_cmp(&b.sub(from).length())).unwrap_or(from);
    let a = far(first);
    let b = far(a);
    if b.sub(a).length() <= tol {
        let n = points.len() as f64;
        let sum = points.iter().fold(Vec3::new(0.0, 0.0, 0.0), |s, p| s.add(*p));
        return Span::Point(sum.scale(1.0 / n));
    }
    let d = b.sub(a).scale(1.0 / b.sub(a).length());
    let off_line = |p: &Vec3| {
        let q = p.sub(a);
        q.sub(d.scale(q.dot(d))).length()
    };
    let c = points.iter().copied().max_by(|p, q| off_line(p).total_cmp(&off_line(q))).unwrap_or(a);
    if off_line(&c) <= tol {
        // The segment's ends: the points reaching furthest either way along it.
        let t = |p: &Vec3| p.sub(a).dot(d);
        let lo = points.iter().copied().min_by(|p, q| t(p).total_cmp(&t(q))).unwrap_or(a);
        let hi = points.iter().copied().max_by(|p, q| t(p).total_cmp(&t(q))).unwrap_or(b);
        return Span::Line(a.add(d.scale(t(&lo))), a.add(d.scale(t(&hi))));
    }
    let n = d.cross(c.sub(a));
    let n = n.scale(1.0 / n.length());
    if points.iter().any(|p| p.sub(a).dot(n).abs() > tol) {
        return Span::Solid;
    }
    // The hull in the plane (monotone chain), with corners in a straight run
    // within the tolerance left out.
    let e1 = d;
    let e2 = n.cross(e1);
    let mut flat: Vec<(f64, f64)> = points.iter().map(|p| (p.sub(a).dot(e1), p.sub(a).dot(e2))).collect();
    flat.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.total_cmp(&q.1)));
    flat.dedup();
    let turn = |o: (f64, f64), p: (f64, f64), q: (f64, f64)| {
        // How far q lies left of the line o→p.
        let (dx, dy) = (p.0 - o.0, p.1 - o.1);
        let l = (dx * dx + dy * dy).sqrt();
        (dx * (q.1 - o.1) - dy * (q.0 - o.0)) / l.max(f64::MIN_POSITIVE)
    };
    let mut hull: Vec<(f64, f64)> = Vec::new();
    for pass in 0..2 {
        let start = hull.len();
        let order: Box<dyn Iterator<Item = &(f64, f64)>> = if pass == 0 { Box::new(flat.iter()) } else { Box::new(flat.iter().rev()) };
        for &p in order {
            while hull.len() >= start + 2 && turn(hull[hull.len() - 2], hull[hull.len() - 1], p) <= tol {
                hull.pop();
            }
            hull.push(p);
        }
        hull.pop();
    }
    Span::Plane(hull.into_iter().map(|(x, y)| a.add(e1.scale(x)).add(e2.scale(y))).collect(), n)
}

fn unit(v: Vec3) -> Vec3 {
    v.scale(1.0 / v.length())
}

/// The angle from `a` to `b` (unit vectors), in [0, pi].
fn angle(a: Vec3, b: Vec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b))
}

/// The arc of the circle about `center` of radius `r` from the direction
/// `from` to the direction `to` (unit vectors, not opposite), the short way.
fn arc(center: Vec3, r: f64, from: Vec3, to: Vec3) -> Result<NurbsCurve, KernelRefusal> {
    let y = to.sub(from.scale(from.dot(to)));
    geometry(make_arc(center, from, y, r, 0.0, angle(from, to)), "an arc")
}

/// The sector of the cylinder of radius `r` about the segment `a`→`b`,
/// turned from the direction `from` through `sweep` (about `a`→`b`).
fn sector(a: Vec3, b: Vec3, r: f64, from: Vec3, sweep: f64) -> Result<BrepSolid, KernelRefusal> {
    let d = unit(b.sub(a));
    let line = geometry(make_line(a.add(from.scale(r)), b.add(from.scale(r))), "an edge's line")?;
    let surface = geometry(make_revolution(a, d, &line, sweep), "an edge's cylinder")?;
    face_from_surface(&surface)
}

/// A flat face through `corners` (a convex loop) with normal `n`.
fn flat_face(corners: &[Vec3], n: Vec3) -> Result<BrepSolid, KernelRefusal> {
    let e1 = unit(corners[1].sub(corners[0]));
    let e2 = n.cross(e1);
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in corners {
        let q = [p.sub(corners[0]).dot(e1), p.sub(corners[0]).dot(e2)];
        for k in 0..2 {
            lo[k] = lo[k].min(q[k]);
            hi[k] = hi[k].max(q[k]);
        }
    }
    // A plane a little larger than the face, which the loop trims.
    let margin = 0.01 * (hi[0] - lo[0]).max(hi[1] - lo[1]);
    let origin = corners[0].add(e1.scale(lo[0] - margin)).add(e2.scale(lo[1] - margin));
    let plane: NurbsSurface = geometry(make_plane(origin, e1, e2, hi[0] - lo[0] + 2.0 * margin, hi[1] - lo[1] + 2.0 * margin), "a face's plane")?;
    let lines = (0..corners.len()).map(|i| geometry(make_line(corners[i], corners[(i + 1) % corners.len()]), "a face's side")).collect::<Result<Vec<_>, _>>()?;
    face_from_surface_trimmed(&plane, &[lines])
}

fn ball(c: Vec3, r: f64) -> Result<BrepSolid, KernelRefusal> {
    let surface = geometry(make_sphere_surface_framed(c, r, Vec3::new(0.0, 0.0, 1.0), None), "a ball")?;
    face_from_surface(&surface)
}

/// A cylinder about `a`→`b` and a half ball on each end.
fn capsule(a: Vec3, b: Vec3, r: f64) -> Result<Vec<BrepSolid>, KernelRefusal> {
    let d = unit(b.sub(a));
    let side = geometry(d.perpendicular(), "a capsule's frame")?;
    let mut sheets = vec![sector(a, b, r, side, TAU)?];
    for (end, from, to) in [(a, -PI / 2.0, 0.0), (b, 0.0, PI / 2.0)] {
        let meridian = geometry(make_arc(end, side, d, r, from, to), "a capsule's end")?;
        sheets.push(face_from_surface(&geometry(make_revolution(end, d, &meridian, TAU), "a capsule's end")?)?);
    }
    Ok(sheets)
}

/// A rounded plate: the flat polygon `corners` (counter-clockwise about `n`)
/// grown by `r`.
fn plate(corners: &[Vec3], n: Vec3, r: f64, tol: f64) -> Result<Vec<BrepSolid>, KernelRefusal> {
    let k = corners.len();
    let mut sheets = Vec::new();
    for side in [1.0, -1.0] {
        let moved: Vec<Vec3> = corners.iter().map(|c| c.add(n.scale(side * r))).collect();
        let moved: Vec<Vec3> = if side > 0.0 { moved } else { moved.into_iter().rev().collect() };
        sheets.push(flat_face(&moved, n.scale(side))?);
    }
    // Each side's outward normal in the plane.
    let outward: Vec<Vec3> = (0..k).map(|i| unit(corners[(i + 1) % k].sub(corners[i])).cross(n)).collect();
    for i in 0..k {
        let (a, b) = (corners[i], corners[(i + 1) % k]);
        if b.sub(a).length() <= tol {
            return Err(refuse("grown_convex_sliver", "a side of the plate is shorter than the tolerance"));
        }
        // From n, about a→b, through the side's outward normal to -n.
        sheets.push(sector(a, b, r, n, PI)?);
        // The corner at b: a lune from this side's normal to the next one's.
        let (o, next) = (outward[i], outward[(i + 1) % k]);
        let turn = angle(o, next);
        if r * turn <= tol {
            return Err(refuse("grown_convex_sliver", "a corner of the plate turns too little to round"));
        }
        let meridian = geometry(make_arc(b, o, n, r, -PI / 2.0, PI / 2.0), "a corner's meridian")?;
        sheets.push(face_from_surface(&geometry(make_revolution(b, n, &meridian, turn), "a corner's lune")?)?);
    }
    Ok(sheets)
}

/// The hull of points that span a volume, grown by `r`.
fn solid(points: &[Vec3], r: f64, tol: f64) -> Result<Vec<BrepSolid>, KernelRefusal> {
    let (corners, faces) = convex_hull_polyhedron(points)?;
    // Each face's outward normal (its loop runs counter-clockwise seen from outside).
    let normals: Vec<Vec3> = faces
        .iter()
        .map(|f| {
            let mut n = Vec3::new(0.0, 0.0, 0.0);
            for i in 0..f.len() {
                let (p, q) = (corners[f[i]], corners[f[(i + 1) % f.len()]]);
                n = n.add(p.cross(q));
            }
            unit(n)
        })
        .collect();
    // Each directed side i→j of a face, and the face it belongs to. Ordered: the faces, and so their names, follow it.
    let mut sides: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    for (k, f) in faces.iter().enumerate() {
        for i in 0..f.len() {
            sides.insert((f[i], f[(i + 1) % f.len()]), k);
        }
    }
    let mut sheets = Vec::new();
    for (k, f) in faces.iter().enumerate() {
        let moved: Vec<Vec3> = f.iter().map(|&i| corners[i].add(normals[k].scale(r))).collect();
        sheets.push(flat_face(&moved, normals[k])?);
    }
    for (&(i, j), &f) in &sides {
        if i > j {
            continue;
        }
        let g = *sides.get(&(j, i)).ok_or_else(|| refuse("grown_convex_input", "the hull's faces do not meet edge to edge"))?;
        let (a, b) = (corners[i], corners[j]);
        if b.sub(a).length() <= tol {
            return Err(refuse("grown_convex_sliver", "an edge of the hull is shorter than the tolerance"));
        }
        // Face f runs i→j counter-clockwise about its normal, so turning
        // about i→j takes its normal outward, toward g's.
        let sweep = angle(normals[f], normals[g]);
        if r * sweep <= tol {
            return Err(refuse("grown_convex_sliver", "two faces of the hull meet too nearly flat to round"));
        }
        sheets.push(sector(a, b, r, normals[f], sweep)?);
    }
    // Each corner: its faces in turn about it, the patch of the ball between
    // their normals.
    for v in 0..corners.len() {
        let Some(&start) = sides.iter().find(|(&(i, _), _)| i == v).map(|(_, f)| f) else { continue };
        let mut around = vec![start];
        loop {
            // Face f comes into v along prev→v; the next face about v is the
            // one across that side, which runs v→prev.
            let f = *around.last().unwrap();
            let face = &faces[f];
            let at = face.iter().position(|&c| c == v).unwrap();
            let prev = face[(at + face.len() - 1) % face.len()];
            let next = *sides.get(&(v, prev)).ok_or_else(|| refuse("grown_convex_input", "the hull's faces do not close about a corner"))?;
            if next == start {
                break;
            }
            if around.len() > faces.len() {
                return Err(refuse("grown_convex_input", "the hull's faces do not close about a corner"));
            }
            around.push(next);
        }
        let n: Vec<Vec3> = around.iter().map(|&f| normals[f]).collect();
        let mean = unit(n.iter().fold(Vec3::new(0.0, 0.0, 0.0), |s, x| s.add(*x)));
        // The ball's poles and seam away from the patch.
        let base = geometry(mean.perpendicular(), "a corner's frame")?;
        let other = mean.cross(base);
        let reach = |axis: Vec3| {
            (0..n.len())
                .flat_map(|i| {
                    let (p, q) = (n[i], n[(i + 1) % n.len()]);
                    (0..=16).map(move |s| unit(p.scale(1.0 - s as f64 / 16.0).add(q.scale(s as f64 / 16.0))).dot(axis).abs())
                })
                .fold(0.0f64, f64::max)
        };
        let pole = (0..36)
            .map(|s| {
                let t = PI * s as f64 / 36.0;
                base.scale(t.cos()).add(other.scale(t.sin()))
            })
            .min_by(|a, b| reach(*a).total_cmp(&reach(*b)))
            .unwrap_or(base);
        let sphere = geometry(make_sphere_surface_framed(corners[v], r, pole, Some(mean.scale(-1.0))), "a corner's ball")?;
        let arcs = (0..n.len()).map(|i| arc(corners[v], r, n[i], n[(i + 1) % n.len()])).collect::<Result<Vec<_>, _>>()?;
        sheets.push(face_from_surface_trimmed(&sphere, &[arcs])?);
    }
    Ok(sheets)
}

