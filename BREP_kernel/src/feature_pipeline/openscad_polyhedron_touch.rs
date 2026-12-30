//! Input repair of an OpenSCAD `polyhedron()` whose faces enclose a definite
//! volume but touch one another along an edge or over a face, or hold a face of
//! no area: a Polyhedron feature takes every edge once each way.
//!
//! The faces of no area are left out, pairs of equal faces running opposite
//! ways cancel, and where an even number of faces, four or more, meet at one
//! edge they are paired by their angle around it, every fan of faces around a
//! corner of such an edge getting its own copy of the corner. The pairs have
//! material between their two faces; where that leaves two copies of the edge
//! on the same two corners (two pits meeting along their bottoms), the pairs
//! have the empty side between them. Either lists the same solid. No corner moves and the volume stays;
//! on any doubt nothing is repaired and the feature refuses the faces as given.

use std::collections::HashMap;

use super::openscad_polyhedron::{centre_of, dot, drop_repeated_corners, newell, volume6};

type Point = [f64; 3];

/// Two half planes around an edge closer than this (radians) are not told apart.
const LEAST_ANGLE: f64 = 1e-6;

/// The faces, repaired, and what was done, faces by their numbers in the file.
pub(super) struct Mended {
    pub points: Vec<Point>,
    pub faces: Vec<Vec<usize>>,
    /// Faces of no area, left out.
    pub flat: Vec<usize>,
    /// Pairs of equal faces running opposite ways, left out.
    pub cancelled: Vec<(usize, usize)>,
    /// The ends of each edge where the faces touch, and how many faces meet there.
    pub touching: Vec<(Point, Point, usize)>,
}

fn sub(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn cross(a: Point, b: Point) -> Point {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn length(a: Point) -> f64 {
    dot(a, a).sqrt()
}

/// The distance below which the Polyhedron feature takes a corner to lie in a
/// face's plane (`make_polyhedron_brep`), and the corners' diagonal.
fn flat_distance(points: &[Point], faces: &[Vec<usize>]) -> (f64, f64) {
    let (mut low, mut high, mut reach) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3], 0.0f64);
    for &i in faces.iter().flatten() {
        for k in 0..3 {
            low[k] = low[k].min(points[i][k]);
            high[k] = high[k].max(points[i][k]);
            reach = reach.max(points[i][k].abs());
        }
    }
    let size = length(sub(high, low));
    (1e-9 * size + 16.0 * f64::EPSILON * reach, size)
}

/// Whether the Polyhedron feature reads the face as one of no area.
fn no_area(points: &[Point], face: &[usize], flat: f64) -> bool {
    let centre = centre_of(points, std::slice::from_ref(&face.to_vec()));
    let ring: Vec<Point> = face.iter().map(|&i| sub(points[i], centre)).collect();
    !(length(newell(&ring)) > flat * flat)
}

/// Whether any face has no area.
pub(super) fn any_without_area(points: &[Point], faces: &[Vec<usize>]) -> bool {
    let (flat, _) = flat_distance(points, faces);
    faces.iter().any(|face| no_area(points, face, flat))
}

/// Whether the face's corners lie on one line.
fn on_a_line(points: &[Point], face: &[usize], flat: f64) -> bool {
    let o = points[face[0]];
    let far = face.iter().map(|&i| sub(points[i], o)).fold([0.0; 3], |a, b| if length(b) > length(a) { b } else { a });
    let l = length(far);
    l == 0.0 || face.iter().all(|&i| length(cross(sub(points[i], o), far)) / l <= flat)
}

/// Every edge between two corners, the lesser first, with its uses: the face,
/// the place in it the edge starts at, and whether it runs lesser to greater.
fn uses(faces: &[Vec<usize>]) -> HashMap<(usize, usize), Vec<(usize, usize, bool)>> {
    let mut edges: HashMap<(usize, usize), Vec<(usize, usize, bool)>> = HashMap::new();
    for (f, face) in faces.iter().enumerate() {
        for k in 0..face.len() {
            let (a, b) = (face[k], face[(k + 1) % face.len()]);
            edges.entry((a.min(b), a.max(b))).or_default().push((f, k, a < b));
        }
    }
    edges
}

fn balanced(users: &[(usize, usize, bool)]) -> bool {
    2 * users.iter().filter(|u| u.2).count() == users.len()
}

/// The faces around the edge `a` to `b` in pairs, each with material (or,
/// not `material`, the empty side) between its two faces; `None` when the
/// sides do not alternate or two faces are too close in angle to order. A face running `a` to `b` has its material behind
/// it, turning about that direction; one running `b` to `a` ahead of it.
fn pairs(points: &[Point], faces: &[Vec<usize>], a: usize, b: usize, users: &[(usize, usize, bool)], material: bool) -> Option<Vec<(usize, usize)>> {
    let along = sub(points[b], points[a]);
    let d = along.map(|c| c / length(along));
    let least = (0..3).min_by(|&i, &j| d[i].abs().total_cmp(&d[j].abs()))?;
    let e1 = cross(d, std::array::from_fn(|k| if k == least { 1.0 } else { 0.0 }));
    let e1 = e1.map(|c| c / length(e1));
    let e2 = cross(d, e1);
    let mut around: Vec<(f64, usize)> = users
        .iter()
        .enumerate()
        .map(|(u, &(f, _, forward))| {
            let ring: Vec<Point> = faces[f].iter().map(|&i| sub(points[i], points[a])).collect();
            let inward = cross(newell(&ring), if forward { d } else { d.map(|c| -c) });
            (dot(inward, e2).atan2(dot(inward, e1)), u)
        })
        .collect();
    around.sort_by(|x, y| x.0.total_cmp(&y.0));
    let n = around.len();
    let turn = |k: usize| {
        let next = around[(k + 1) % n].0 + if k + 1 == n { 2.0 * std::f64::consts::PI } else { 0.0 };
        next - around[k].0
    };
    let forward = |k: usize| users[around[k % n].1].2;
    if (0..n).any(|k| !(turn(k) > LEAST_ANGLE) || forward(k) == forward(k + 1)) {
        return None;
    }
    Some((0..n).filter(|&k| forward(k) != material).map(|k| (around[k].1, around[(k + 1) % n].1)).collect())
}

/// The corners and faces with every edge of four or more faces listed once for
/// each pair of them ([`pairs`]), each fan of faces around its corners on its own
/// copy of the corner; and the ends of those edges, with their faces' count.
fn split_touching(points: &[Point], faces: &[Vec<usize>], material: bool) -> Option<(Vec<Point>, Vec<Vec<usize>>, Vec<(Point, Point, usize)>)> {
    let (mut points, mut faces, mut touching) = (points.to_vec(), faces.to_vec(), Vec::new());
    // The corners of the faces, joined across each edge between paired faces.
    let edges = uses(&faces);
    let start: Vec<usize> = faces.iter().scan(0, |at, face| { let s = *at; *at += face.len(); Some(s) }).collect();
    let mut fan: Vec<usize> = (0..faces.iter().map(Vec::len).sum()).collect();
    fn root(fan: &mut [usize], mut i: usize) -> usize {
        while fan[i] != i {
            fan[i] = fan[fan[i]];
            i = fan[i];
        }
        i
    }
    let mut ends: Vec<usize> = Vec::new();
    let mut keys: Vec<(usize, usize)> = edges.keys().copied().collect();
    keys.sort_unstable();
    for (a, b) in keys {
        let users = &edges[&(a, b)];
        if !balanced(users) {
            return None;
        }
        let paired = if users.len() == 2 { vec![(0, 1)] } else { pairs(&points, &faces, a, b, users, material)? };
        if users.len() > 2 {
            touching.push((points[a], points[b], users.len()));
            ends.extend([a, b]);
        }
        for (u, v) in paired {
            // Where each use holds the corners `a` and `b`.
            let at = |(f, k, forward): (usize, usize, bool)| {
                let (from, to) = (start[f] + k, start[f] + (k + 1) % faces[f].len());
                if forward { (from, to) } else { (to, from) }
            };
            let ((ua, ub), (va, vb)) = (at(users[u]), at(users[v]));
            for (i, j) in [(ua, va), (ub, vb)] {
                let (i, j) = (root(&mut fan, i), root(&mut fan, j));
                fan[i.max(j)] = i.min(j);
            }
        }
    }
    let mut copies: HashMap<usize, Vec<(usize, usize)>> = HashMap::new();
    for f in 0..faces.len() {
        for k in 0..faces[f].len() {
            let corner = faces[f][k];
            if !ends.contains(&corner) {
                continue;
            }
            let own = root(&mut fan, start[f] + k);
            let known = copies.entry(corner).or_default();
            faces[f][k] = match known.iter().find(|c| c.0 == own) {
                Some(&(_, copy)) => copy,
                None => {
                    let copy = if known.is_empty() { corner } else { points.push(points[corner]); points.len() - 1 };
                    known.push((own, copy));
                    copy
                }
            };
        }
    }
    Some((points, faces, touching))
}

/// The repair of `faces` (counter-clockwise from outside, numbered in the file
/// by `file`); `None` when there is nothing to repair, or on any doubt: an edge
/// not used as often one way as the other, faces around an edge that do not pair,
/// a volume that is not positive or that the repair changes.
pub(super) fn mend(points: &[Point], faces: &[Vec<usize>], file: &[usize]) -> Option<Mended> {
    let (flat, size) = flat_distance(points, faces);
    let centre = centre_of(points, faces);
    let volume = volume6(points, faces, centre);
    let mut out = Mended { points: points.to_vec(), faces: faces.to_vec(), flat: Vec::new(), cancelled: Vec::new(), touching: Vec::new() };

    // Faces of no area: two corners left, or every corner on one line.
    let (_, dropped) = drop_repeated_corners(&mut out.faces);
    let mut number: Vec<usize> = Vec::with_capacity(out.faces.len());
    for (f, &n) in file.iter().enumerate() {
        if dropped.contains(&f) { out.flat.push(n) } else { number.push(n) }
    }
    let mut on_lines: Vec<usize> = Vec::new();
    let mut kept = (Vec::new(), Vec::new());
    for (face, n) in out.faces.drain(..).zip(number) {
        if !no_area(points, &face, flat) {
            kept.0.push(face);
            kept.1.push(n);
        } else if on_a_line(points, &face, flat) {
            on_lines.extend(&face);
            out.flat.push(n);
        } else {
            return None;
        }
    }
    (out.faces, number) = kept;
    out.flat.sort_unstable();
    on_lines.sort_unstable();
    on_lines.dedup();

    // A face left out had a corner on the edge of its neighbour: the neighbour
    // gets that corner, where the edge is otherwise not closed.
    let open: Vec<(usize, usize)> = uses(&out.faces).into_iter().filter(|(_, u)| !balanced(u)).map(|(e, _)| e).collect();
    for face in &mut out.faces {
        let mut ring = Vec::with_capacity(face.len());
        for k in 0..face.len() {
            let (a, b) = (face[k], face[(k + 1) % face.len()]);
            ring.push(a);
            if !open.contains(&(a.min(b), a.max(b))) {
                continue;
            }
            let (o, along) = (points[a], sub(points[b], points[a]));
            let l = length(along);
            let mut between: Vec<(f64, usize)> = on_lines
                .iter()
                .filter(|&&i| i != a && i != b)
                .map(|&i| (dot(sub(points[i], o), along) / l, i))
                .filter(|&(t, i)| t > flat && t < l - flat && length(cross(sub(points[i], o), along)) / l <= flat)
                .collect();
            between.sort_by(|x, y| x.0.total_cmp(&y.0));
            ring.extend(between.into_iter().map(|(_, i)| i));
        }
        *face = ring;
    }

    // Equal faces running opposite ways: material on both sides, or neither.
    let from_least = |face: &[usize]| {
        let k = (0..face.len()).min_by_key(|&k| face[k]).unwrap_or(0);
        face[k..].iter().chain(&face[..k]).copied().collect::<Vec<_>>()
    };
    let mut gone = vec![false; out.faces.len()];
    let mut seen: HashMap<Vec<usize>, Vec<usize>> = HashMap::new();
    for f in 0..out.faces.len() {
        let back: Vec<usize> = out.faces[f].iter().rev().copied().collect();
        if let Some(g) = seen.get_mut(&from_least(&back)).and_then(Vec::pop) {
            (gone[f], gone[g]) = (true, true);
            out.cancelled.push((number[g], number[f]));
        } else {
            seen.entry(from_least(&out.faces[f])).or_default().push(f);
        }
    }
    let mut f = 0;
    out.faces.retain(|_| {
        f += 1;
        !gone[f - 1]
    });
    if out.faces.len() < 4 {
        return None;
    }

    let (points, faces, touching) = [true, false].into_iter().find_map(|material| {
        let split = split_touching(&out.points, &out.faces, material)?;
        uses(&split.1).values().all(|u| u.len() == 2 && balanced(u)).then_some(split)
    })?;
    (out.points, out.faces, out.touching) = (points, faces, touching);
    if out.flat.is_empty() && out.cancelled.is_empty() && out.touching.is_empty() {
        return None;
    }
    let same = (volume6(&out.points, &out.faces, centre) - volume).abs() <= 1e-12 * size.powi(3);
    (same && volume > 0.0).then_some(out)
}

