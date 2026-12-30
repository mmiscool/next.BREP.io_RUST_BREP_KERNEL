//! Input repairs of an OpenSCAD `polyhedron()` before it becomes a
//! Polyhedron feature. The reference program reads a polyhedron whose faces
//! repeat a corner, or run the wrong way round, one with faces that are not
//! flat, and one whose faces form several solids; each repair here changes
//! only how the file's own faces are listed (never a corner's place), and
//! the importer names each one in a warning.
//!
//! Faces here run counter-clockwise seen from outside (the feature's order),
//! numbered as in the file.

use std::collections::HashMap;

/// A corner listed twice in a row in a face: `face` lists `corner` again.
pub(super) struct RepeatedCorner {
    pub face: usize,
    pub corner: usize,
}

/// Drops every corner a face lists again right after itself (its last
/// corner counting as before its first), and every face then left with fewer
/// than three corners; the repeats, and the faces dropped.
pub(super) fn drop_repeated_corners(faces: &mut Vec<Vec<usize>>) -> (Vec<RepeatedCorner>, Vec<usize>) {
    let mut repeats = Vec::new();
    for (f, face) in faces.iter_mut().enumerate() {
        let n = face.len();
        let kept: Vec<usize> = (0..n).filter(|&k| n < 2 || face[k] != face[(k + 1) % n]).map(|k| face[k]).collect();
        if kept.len() < n {
            for k in (0..n).filter(|&k| n >= 2 && face[k] == face[(k + 1) % n]) {
                repeats.push(RepeatedCorner { face: f, corner: face[k] });
            }
            *face = kept;
        }
    }
    let dropped: Vec<usize> = (0..faces.len()).filter(|&f| faces[f].len() < 3).collect();
    let mut f = 0;
    faces.retain(|_| {
        f += 1;
        !dropped.contains(&(f - 1))
    });
    (repeats, dropped)
}

/// A face that is not flat, split as the reference splits it.
pub(super) struct BentFace {
    /// The face's number in the list given.
    pub face: usize,
    /// The corner the triangles fan from.
    pub corner: usize,
    /// The flat pieces: runs of the fan's triangles that lie in one plane.
    pub pieces: usize,
}

/// Whether a face's corners lie in one plane: each within 1e-9 of the
/// face's size (at least 1) of the plane through the first, across the
/// face's Newell normal. A face of three corners is flat.
fn is_flat(points: &[[f64; 3]], face: &[usize]) -> bool {
    if face.len() <= 3 {
        return true;
    }
    let p: Vec<[f64; 3]> = face.iter().map(|&i| points[i]).collect();
    let n = newell(&p);
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    if len == 0.0 {
        return false;
    }
    let size = p.iter().flat_map(|q| q.iter()).fold(0.0f64, |m, v| m.max(v.abs())).max(1.0);
    let d0 = dot(n, p[0]) / len;
    p.iter().all(|q| (dot(n, *q) / len - d0).abs() <= 1e-9 * size)
}

pub(super) fn newell(p: &[[f64; 3]]) -> [f64; 3] {
    let mut n = [0.0; 3];
    for k in 0..p.len() {
        let (a, b) = (p[k], p[(k + 1) % p.len()]);
        n[0] += (a[1] - b[1]) * (a[2] + b[2]);
        n[1] += (a[2] - b[2]) * (a[0] + b[0]);
        n[2] += (a[0] - b[0]) * (a[1] + b[1]);
    }
    n
}

pub(super) fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Splits every face that is not flat as the reference program does
/// (observed from its results): into the triangles of a fan from the face's
/// corner that is least by x, then y, then z, whatever the order the
/// corners are listed in. Consecutive triangles of the fan that lie in one
/// plane are one flat piece (a triangle with no area, its far corner within
/// `r` of the line through the other two as a corner on an edge is, lies in
/// its neighbour's plane), so each piece is a flat face of
/// the fan's corner and a run of the face's corners. `file` maps each face
/// to its number in the file and is kept in step. A quad's two triangles may
/// fold back against each other (OpenSCAD builds such faces): out of one
/// plane they meet only along the fold, each a piece of its own; in one plane
/// (within `r`: a quad crossing itself) they overlap. A larger face whose fan
/// has a triangle turned against the face (a fan across a notch the corner
/// cannot see over, or a face crossing itself) runs its facets over one
/// another. Either, or a fan with no area at all, makes no valid solid and
/// is the error (the face's file number).
pub(super) fn fan_bent_faces(points: &[[f64; 3]], faces: &mut Vec<Vec<usize>>, file: &mut Vec<usize>, r: f64) -> Result<Vec<BentFace>, usize> {
    let mut bent = Vec::new();
    let mut out_faces = Vec::with_capacity(faces.len());
    let mut out_file = Vec::with_capacity(file.len());
    for (face, &number) in faces.iter().zip(file.iter()) {
        if is_flat(points, face) {
            out_faces.push(face.clone());
            out_file.push(number);
            continue;
        }
        let least = |a: &usize, b: &usize| {
            let (p, q) = (points[face[*a]], points[face[*b]]);
            p[0].total_cmp(&q[0]).then(p[1].total_cmp(&q[1])).then(p[2].total_cmp(&q[2]))
        };
        let start = (0..face.len()).min_by(least).expect("a face has corners");
        let ring: Vec<usize> = face[start..].iter().chain(&face[..start]).copied().collect();
        let o = points[ring[0]];
        let rel = |i: usize| [points[i][0] - o[0], points[i][1] - o[1], points[i][2] - o[2]];
        // Each triangle's normal (zero for one with no area).
        let tris: Vec<[f64; 3]> = (1..ring.len() - 1)
            .map(|k| {
                let (u, v) = (rel(ring[k]), rel(ring[k + 1]));
                [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
            })
            .collect();
        // A triangle has no area when its far corner is within the
        // resolution `r` of the line through the other two (a corner on an
        // edge): twice its area is at most r times its longer side.
        let size = ring.iter().flat_map(|&i| points[i]).fold(0.0f64, |m, v| m.max(v.abs())).max(1.0);
        let has_area = |k: usize| {
            let (u, v) = (rel(ring[k + 1]), rel(ring[k + 2]));
            dot(tris[k], tris[k]).sqrt() > r * dot(u, u).sqrt().max(dot(v, v).sqrt())
        };
        let overlaps = if let [first, second] = tris[..] {
            let len = dot(first, first).sqrt();
            has_area(0) && has_area(1) && dot(first, second) < 0.0 && (dot(first, rel(ring[3])) / len).abs() <= r
        } else {
            let normal = newell(&ring.iter().map(|&i| points[i]).collect::<Vec<_>>());
            (0..tris.len()).any(|k| has_area(k) && dot(tris[k], normal) < 0.0)
        };
        if overlaps {
            return Err(number);
        }
        // Runs of triangles in one plane: a triangle joins the run when its far
        // corner lies in the plane of the run's first triangle with area, and
        // it faces the same way.
        let mut runs: Vec<(usize, usize, Option<[f64; 3]>)> = Vec::new();
        for (k, t) in tris.iter().enumerate() {
            let len = dot(*t, *t).sqrt();
            let plane = has_area(k).then(|| [t[0] / len, t[1] / len, t[2] / len]);
            if let Some((_, end, run_plane)) = runs.last_mut() {
                let joins = match (*run_plane, plane) {
                    (None, _) | (_, None) => true,
                    (Some(n), Some(p)) => dot(n, p) > 0.0 && dot(n, rel(ring[k + 2])).abs() <= 1e-9 * size,
                };
                if joins {
                    *end = k;
                    if run_plane.is_none() {
                        *run_plane = plane;
                    }
                    continue;
                }
            }
            runs.push((k, k, plane));
        }
        if runs.iter().any(|r| r.2.is_none()) {
            return Err(number);
        }
        for &(first, last, _) in &runs {
            out_faces.push(std::iter::once(ring[0]).chain(ring[first + 1..=last + 2].iter().copied()).collect());
            out_file.push(number);
        }
        bent.push(BentFace { face: number, corner: ring[0], pieces: runs.len() });
    }
    *faces = out_faces;
    *file = out_file;
    Ok(bent)
}

/// Every edge between two corners, unordered, with the faces using it.
fn edge_faces(faces: &[Vec<usize>]) -> HashMap<(usize, usize), Vec<usize>> {
    let mut edges: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for (f, face) in faces.iter().enumerate() {
        for k in 0..face.len() {
            let (a, b) = (face[k], face[(k + 1) % face.len()]);
            edges.entry((a.min(b), a.max(b))).or_default().push(f);
        }
    }
    edges
}

/// Whether `face` runs from `a` to `b` (true) or from `b` to `a`.
fn runs(face: &[usize], a: usize, b: usize) -> bool {
    (0..face.len()).any(|k| face[k] == a && face[(k + 1) % face.len()] == b)
}

/// Six times the volume the faces enclose, fanned from each face's first
/// corner about `centre`.
pub(super) fn volume6(points: &[[f64; 3]], faces: &[Vec<usize>], centre: [f64; 3]) -> f64 {
    let at = |i: usize| [points[i][0] - centre[0], points[i][1] - centre[1], points[i][2] - centre[2]];
    let mut v = 0.0;
    for face in faces {
        let a = at(face[0]);
        for k in 1..face.len() - 1 {
            let (b, c) = (at(face[k]), at(face[k + 1]));
            v += a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0]);
        }
    }
    v
}

pub(super) fn centre_of(points: &[[f64; 3]], faces: &[Vec<usize>]) -> [f64; 3] {
    let mut s = [0.0; 3];
    let mut n = 0.0;
    for &i in faces.iter().flatten() {
        for k in 0..3 {
            s[k] += points[i][k];
        }
        n += 1.0;
    }
    [s[0] / n, s[1] / n, s[2] / n]
}

/// The faces' closed parts: faces reaching one another across edges. Each
/// part's faces, in file order.
fn parts(faces: &[Vec<usize>], edges: &HashMap<(usize, usize), Vec<usize>>) -> Vec<Vec<usize>> {
    let mut part = vec![usize::MAX; faces.len()];
    let mut out: Vec<Vec<usize>> = Vec::new();
    for start in 0..faces.len() {
        if part[start] != usize::MAX {
            continue;
        }
        let p = out.len();
        part[start] = p;
        let mut stack = vec![start];
        let mut members = Vec::new();
        while let Some(f) = stack.pop() {
            members.push(f);
            let face = &faces[f];
            for k in 0..face.len() {
                let (a, b) = (face[k], face[(k + 1) % face.len()]);
                for &g in &edges[&(a.min(b), a.max(b))] {
                    if part[g] == usize::MAX {
                        part[g] = p;
                        stack.push(g);
                    }
                }
            }
        }
        members.sort_unstable();
        out.push(members);
    }
    out
}

/// Turns the faces that run the wrong way round, when the faces otherwise
/// close: every edge is used by exactly two faces and each closed part can
/// be turned one way throughout. Each part keeps the way most of its faces
/// run, or, a polyhedron of one part, the way that encloses positive volume.
/// The faces turned, in file order; none when the faces already run one way
/// or do not close (an open shell's way is never guessed).
pub(super) fn turn_wrong_way_faces(points: &[[f64; 3]], faces: &mut [Vec<usize>]) -> Vec<usize> {
    let edges = edge_faces(faces);
    if edges.values().any(|users| users.len() != 2) {
        return Vec::new();
    }
    let mut keep: Vec<i8> = vec![0; faces.len()];
    let parts = parts(faces, &edges);
    for part in &parts {
        keep[part[0]] = 1;
        let mut stack = vec![part[0]];
        while let Some(f) = stack.pop() {
            let face = faces[f].clone();
            for k in 0..face.len() {
                let (a, b) = (face[k], face[(k + 1) % face.len()]);
                let users = &edges[&(a.min(b), a.max(b))];
                let g = if users[0] == f { users[1] } else { users[0] };
                if g == f {
                    return Vec::new();
                }
                // Kept as given, `g` must run b -> a where `f` (as it ends up) runs a -> b.
                let want = if runs(&faces[g], b, a) { keep[f] } else { -keep[f] };
                if keep[g] == 0 {
                    keep[g] = want;
                    stack.push(g);
                } else if keep[g] != want {
                    return Vec::new();
                }
            }
        }
    }
    for part in &parts {
        let kept = part.iter().filter(|&&f| keep[f] > 0).count();
        let flip_part = if parts.len() == 1 {
            let turned: Vec<Vec<usize>> =
                part.iter().map(|&f| if keep[f] > 0 { faces[f].clone() } else { faces[f].iter().rev().copied().collect() }).collect();
            volume6(points, &turned, centre_of(points, &turned)) < 0.0
        } else {
            2 * kept < part.len()
        };
        if flip_part {
            for &f in part {
                keep[f] = -keep[f];
            }
        }
    }
    let turned: Vec<usize> = (0..faces.len()).filter(|&f| keep[f] < 0).collect();
    for &f in &turned {
        faces[f].reverse();
    }
    turned
}

/// One solid of a polyhedron split into several: its corners and faces.
pub(super) struct Part {
    pub points: Vec<[f64; 3]>,
    pub faces: Vec<Vec<usize>>,
}

/// Whether a face of part `p` and a face of part `q`, both lying in the plane
/// where coordinate `k` is `c` (within `r`), overlap over an area; `None`
/// when such a face is not convex there, which this does not decide.
fn faces_overlap_on_plane(points: &[[f64; 3]], faces: &[Vec<usize>], p: &[usize], q: &[usize], k: usize, c: f64, r: f64) -> Option<bool> {
    let (u, v) = ((k + 1) % 3, (k + 2) % 3);
    let flat = |part: &[usize]| -> Option<Vec<Vec<[f64; 2]>>> {
        let mut out = Vec::new();
        for &f in part {
            if faces[f].iter().all(|&i| (points[i][k] - c).abs() <= r) {
                let ring: Vec<[f64; 2]> = faces[f].iter().map(|&i| [points[i][u], points[i][v]]).collect();
                if !convex2(&ring) {
                    return None;
                }
                out.push(ring);
            }
        }
        Some(out)
    };
    let (a, b) = (flat(p)?, flat(q)?);
    Some(a.iter().any(|x| b.iter().any(|y| overlap2(x, y, r))))
}

/// Whether a ring turns one way only (convex, either orientation).
fn convex2(ring: &[[f64; 2]]) -> bool {
    let n = ring.len();
    let turns: Vec<f64> = (0..n)
        .map(|i| {
            let (a, b, c) = (ring[i], ring[(i + 1) % n], ring[(i + 2) % n]);
            (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
        })
        .collect();
    turns.iter().all(|&t| t >= 0.0) || turns.iter().all(|&t| t <= 0.0)
}

/// Whether two convex rings overlap over an area: no edge direction of
/// either separates them by more than -`r` (they overlap by more than `r`
/// across every such direction).
fn overlap2(a: &[[f64; 2]], b: &[[f64; 2]], r: f64) -> bool {
    for ring in [a, b] {
        let n = ring.len();
        for i in 0..n {
            let (p, q) = (ring[i], ring[(i + 1) % n]);
            let (nx, ny) = (q[1] - p[1], p[0] - q[0]);
            let len = nx.hypot(ny);
            if len == 0.0 {
                continue;
            }
            let span = |s: &[[f64; 2]]| s.iter().map(|w| (w[0] * nx + w[1] * ny) / len).fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| (lo.min(x), hi.max(x)));
            let ((alo, ahi), (blo, bhi)) = (span(a), span(b));
            if ahi.min(bhi) - alo.max(blo) <= r {
                return false;
            }
        }
    }
    true
}

/// How a polyhedron's separate parts lie.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum PartsMeet {
    /// Every two are apart or meet in whole faces: one solid once joined.
    Join,
    /// Every two are apart, or touch only along an edge or at a point (their
    /// boxes overlap by at most `r` along some axis, and no face is shared).
    Touch,
}

/// The polyhedron's closed parts as separate solids, when it has more than
/// one and each encloses positive volume: joined when every two of them are
/// apart (their boxes more than `r` apart) or meet in whole faces (a face of
/// one has the corners of a face of the other, within `r`); kept apart when
/// every two are apart or touch only along an edge or at a point. Parts that
/// nest (a void), overlap, or both touch and share faces are left to the
/// Polyhedron feature: none.
pub(super) fn separate_parts(points: &[[f64; 3]], faces: &[Vec<usize>], r: f64) -> Option<(Vec<Part>, PartsMeet)> {
    let edges = edge_faces(faces);
    let parts = parts(faces, &edges);
    if parts.len() < 2 {
        return None;
    }
    let boxes: Vec<([f64; 3], [f64; 3])> = parts
        .iter()
        .map(|part| {
            let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
            for &i in part.iter().flat_map(|&f| &faces[f]) {
                for k in 0..3 {
                    lo[k] = lo[k].min(points[i][k]);
                    hi[k] = hi[k].max(points[i][k]);
                }
            }
            (lo, hi)
        })
        .collect();
    let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|k| (a[k] - b[k]).abs() <= r);
    let same_face = |f: &[usize], g: &[usize]| {
        f.len() == g.len() && f.iter().all(|&i| g.iter().any(|&j| near(points[i], points[j]))) && g.iter().all(|&j| f.iter().any(|&i| near(points[i], points[j])))
    };
    let (mut glued_any, mut touch_any) = (false, false);
    for p in 0..parts.len() {
        for q in p + 1..parts.len() {
            let ((lp, hp), (lq, hq)) = (boxes[p], boxes[q]);
            let apart = (0..3).any(|k| lp[k] > hq[k] + r || lq[k] > hp[k] + r);
            if apart {
                continue;
            }
            let glued = parts[p].iter().any(|&f| parts[q].iter().any(|&g| same_face(&faces[f], &faces[g])));
            // Boxes that overlap by no more than r along an axis: the parts meet
            // only on the plane between them. They touch along an edge or at
            // a point unless faces of both lie in that plane and overlap over
            // an area (a contact the union joins, as whole shared faces).
            let thin = (0..3).find(|&k| hp[k].min(hq[k]) - lp[k].max(lq[k]) <= r);
            let (glued, touch) = match thin {
                _ if glued => (true, false),
                None => (false, false),
                Some(k) => {
                    let c = 0.5 * (hp[k].min(hq[k]) + lp[k].max(lq[k]));
                    match faces_overlap_on_plane(points, faces, &parts[p], &parts[q], k, c, r) {
                        Some(true) => (true, false),
                        Some(false) => (false, true),
                        None => return None,
                    }
                }
            };
            match (glued, touch) {
                (true, _) => glued_any = true,
                (false, true) => touch_any = true,
                (false, false) => return None,
            }
        }
    }
    if glued_any && touch_any {
        return None;
    }
    let mut out = Vec::with_capacity(parts.len());
    for part in parts {
        let mut index: HashMap<usize, usize> = HashMap::new();
        let mut part_points = Vec::new();
        let part_faces: Vec<Vec<usize>> = part
            .iter()
            .map(|&f| {
                faces[f]
                    .iter()
                    .map(|&i| {
                        *index.entry(i).or_insert_with(|| {
                            part_points.push(points[i]);
                            part_points.len() - 1
                        })
                    })
                    .collect()
            })
            .collect();
        if !(volume6(&part_points, &part_faces, centre_of(&part_points, &part_faces)) > 0.0) {
            return None;
        }
        out.push(Part { points: part_points, faces: part_faces });
    }
    Some((out, if touch_any { PartsMeet::Touch } else { PartsMeet::Join }))
}

