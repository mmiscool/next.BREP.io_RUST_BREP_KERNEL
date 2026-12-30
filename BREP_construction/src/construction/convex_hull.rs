//! The convex hull of a set of points, as a closed polyhedron: its corners
//! are the extreme points, its faces the hull's flat facets (coplanar
//! triangles merged into one polygon each), so a hull of box corners is a box
//! of six faces.
//!
//! Points closer than the tolerance are one point, and a point within it of
//! a facet's plane counts as on the facet. The tolerance is a ten-billionth
//! of the points' extent (with a floor of a few ulps of the largest
//! coordinate), under the flatness [`crate::make_polyhedron_brep`] asks of a
//! face.

use crate::{make_polyhedron_brep, BrepSolid, KernelRefusal, KernelStage, Vec3};
use std::collections::{BTreeSet, HashMap};

#[path = "convex_hull_exact.rs"]
mod exact;

/// The prefix of every refusal of this module.
pub const CONVEX_HULL_REFUSAL: &str = "convex_hull";

fn input(what: &'static str, message: String) -> KernelRefusal {
    KernelRefusal::input(KernelStage::Collect, what, format!("{CONVEX_HULL_REFUSAL}: {message}"))
}

/// The convex hull of `points` as a solid. Refuses a non-finite point and
/// points that span no volume (all on one plane or line), by name
/// (`convex_hull_points`, `convex_hull_flat`).
pub fn convex_hull_brep(points: &[Vec3]) -> Result<BrepSolid, KernelRefusal> {
    let (pts, first, eps) = spanned(points)?;
    let loops = swept(&pts, first, eps);
    if exact::enabled() {
        if let Some(answer) = exact::Mesh::new(&pts, first, eps).and_then(|mesh| mesh.first_taken(loops.clone())) {
            return answer;
        }
        if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
            eprintln!("convex_hull: the exact check failed on {} points, the hull is given unchecked", pts.len());
        }
    }
    let (corners, faces) = numbered(&pts, loops);
    make_polyhedron_brep(&corners, &faces)
}

struct Facet {
    v: [usize; 3],
    normal: Vec3,
    offset: f64,
    alive: bool,
}

impl Facet {
    fn new(points: &[Vec3], v: [usize; 3]) -> Self {
        let n = points[v[1]].sub(points[v[0]]).cross(points[v[2]].sub(points[v[0]]));
        let normal = n.scale(1.0 / n.length().max(f64::MIN_POSITIVE));
        Facet { v, normal, offset: normal.dot(points[v[0]]), alive: true }
    }

    fn height(&self, p: Vec3) -> f64 {
        self.normal.dot(p) - self.offset
    }
}

/// The convex hull of `points` as corners and faces, each face a loop of
/// corner indices running counter-clockwise seen from outside, flat, with no
/// corner in the middle of a straight run unless a neighbouring face turns
/// there (so faces meet edge to edge). The corners are the extreme points of
/// `points`, in no particular order.
pub fn convex_hull_polyhedron(points: &[Vec3]) -> Result<(Vec<Vec3>, Vec<Vec<usize>>), KernelRefusal> {
    let (pts, first, eps) = spanned(points)?;
    Ok(numbered(&pts, swept(&pts, first, eps)))
}

/// The points of `points` their hull needs, in no particular order. The swept hull can lose a corner where points stand nearly in one
/// plane; with `BREP_HULL_EXACT` its corners are held to the exact hull's volume, and where they fall short that hull's are given.
pub fn convex_hull_corners(points: &[Vec3]) -> Result<Vec<Vec3>, KernelRefusal> {
    let (pts, first, eps) = spanned(points)?;
    let (kept, _) = numbered(&pts, swept(&pts, first, eps));
    if exact::enabled() {
        if let Some(corners) = exact::Mesh::new(&pts, first, eps).and_then(|mesh| mesh.corners_beyond(&kept)) {
            return Ok(corners);
        }
    }
    Ok(kept)
}

/// The points, one of each cluster closer than the tolerance, four of them that span a volume, and the tolerance.
fn spanned(points: &[Vec3]) -> Result<(Vec<Vec3>, [usize; 4], f64), KernelRefusal> {
    if let Some(p) = points.iter().find(|p| !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite())) {
        return Err(input("convex_hull_points", format!("a point is not finite ({p:?})")));
    }
    let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut largest = 0.0f64;
    for p in points {
        lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        largest = largest.max(p.x.abs()).max(p.y.abs()).max(p.z.abs());
    }
    let diagonal = if points.is_empty() { 0.0 } else { hi.sub(lo).length() };
    let eps = (1e-10 * diagonal).max(64.0 * f64::EPSILON * largest);
    let flat = || input("convex_hull_flat", format!("the {} points span no volume", points.len()));
    if diagonal <= eps {
        return Err(flat());
    }
    let pts = distinct(points, eps);

    // A first tetrahedron of points far apart.
    let a = (0..pts.len()).min_by(|&i, &j| pts[i].x.total_cmp(&pts[j].x)).ok_or_else(flat)?;
    let far = |from: &dyn Fn(Vec3) -> f64| (0..pts.len()).max_by(|&i, &j| from(pts[i]).total_cmp(&from(pts[j])));
    let b = far(&|p| p.sub(pts[a]).length()).ok_or_else(flat)?;
    let axis = pts[b].sub(pts[a]);
    let off_line = |p: Vec3| p.sub(pts[a]).cross(axis).length() / axis.length().max(f64::MIN_POSITIVE);
    let c = far(&off_line).ok_or_else(flat)?;
    if off_line(pts[c]) <= eps {
        return Err(flat());
    }
    let base = Facet::new(&pts, [a, b, c]);
    let d = far(&|p| base.height(p).abs()).ok_or_else(flat)?;
    if base.height(pts[d]).abs() <= eps {
        return Err(flat());
    }
    Ok((pts, [a, b, c, d], eps))
}

/// The hull's faces grown from the four corners `first`, everything within `eps` of a plane or a line counted as on it.
fn swept(pts: &[Vec3], [a, b, c, d]: [usize; 4], eps: f64) -> Vec<Vec<usize>> {
    let mut facets = Vec::new();
    let centre = pts[a].add(pts[b]).add(pts[c]).add(pts[d]).scale(0.25);
    for v in [[a, b, c], [a, b, d], [a, c, d], [b, c, d]] {
        let f = Facet::new(pts, v);
        facets.push(if f.height(centre) > 0.0 { Facet::new(pts, [v[0], v[2], v[1]]) } else { f });
    }

    // Grow it point by point: the facets a point sees go, and new ones join
    // their horizon to the point.
    for p in 0..pts.len() {
        if [a, b, c, d].contains(&p) {
            continue;
        }
        let visible: Vec<usize> = (0..facets.len()).filter(|&f| facets[f].alive && facets[f].height(pts[p]) > eps).collect();
        if visible.is_empty() {
            continue;
        }
        // Ordered: the new facets, and so the hull's faces, follow it.
        let edges: BTreeSet<(usize, usize)> =
            visible.iter().flat_map(|&f| { let v = facets[f].v; [(v[0], v[1]), (v[1], v[2]), (v[2], v[0])] }).collect();
        for &f in &visible {
            facets[f].alive = false;
        }
        for &(i, j) in &edges {
            if !edges.contains(&(j, i)) {
                facets.push(Facet::new(pts, [i, j, p]));
            }
        }
    }
    let facets: Vec<Facet> = facets.into_iter().filter(|f| f.alive).collect();

    // Merge coplanar neighbours into one face each.
    let mut by_edge: HashMap<(usize, usize), usize> = HashMap::new();
    for (f, facet) in facets.iter().enumerate() {
        let v = facet.v;
        for e in [(v[0], v[1]), (v[1], v[2]), (v[2], v[0])] {
            by_edge.insert(e, f);
        }
    }
    let mut group: Vec<usize> = (0..facets.len()).collect();
    fn root(group: &mut [usize], mut f: usize) -> usize {
        while group[f] != f {
            group[f] = group[group[f]];
            f = group[f];
        }
        f
    }
    for (f, facet) in facets.iter().enumerate() {
        let v = facet.v;
        for (i, j) in [(v[0], v[1]), (v[1], v[2]), (v[2], v[0])] {
            let Some(&g) = by_edge.get(&(j, i)) else { continue };
            let other = &facets[g];
            let coplanar = facet.normal.dot(other.normal) > 0.0 && other.v.iter().all(|&k| facet.height(pts[k]).abs() <= eps);
            if coplanar {
                let (rf, rg) = (root(&mut group, f), root(&mut group, g));
                group[rf] = rg;
            }
        }
    }
    let mut members: HashMap<usize, Vec<usize>> = HashMap::new();
    for f in 0..facets.len() {
        let r = root(&mut group, f);
        members.entry(r).or_default().push(f);
    }
    let mut groups: Vec<Vec<usize>> = members.into_values().collect();
    groups.sort_by_key(|g| g.iter().min().copied());

    let mut loops: Vec<Vec<usize>> = Vec::new();
    for g in groups {
        let mut normal = Vec3::new(0.0, 0.0, 0.0);
        let mut corners: Vec<usize> = Vec::new();
        for &f in &g {
            let v = facets[f].v;
            normal = normal.add(pts[v[1]].sub(pts[v[0]]).cross(pts[v[2]].sub(pts[v[0]])));
            corners.extend(v);
        }
        corners.sort_unstable();
        corners.dedup();
        let normal = normal.scale(1.0 / normal.length().max(f64::MIN_POSITIVE));
        loops.push(polygon(pts, &corners, normal, eps));
    }

    // A corner in the middle of a neighbour's edge joins that edge.
    let used: Vec<usize> = { let mut u: Vec<usize> = loops.iter().flatten().copied().collect(); u.sort_unstable(); u.dedup(); u };
    for face in &mut loops {
        let mut out = Vec::with_capacity(face.len());
        for k in 0..face.len() {
            let (s, e) = (face[k], face[(k + 1) % face.len()]);
            out.push(s);
            let dir = pts[e].sub(pts[s]);
            let len2 = dir.dot(dir);
            let mut between: Vec<(f64, usize)> = used
                .iter()
                .filter(|&&q| q != s && q != e)
                .filter_map(|&q| {
                    let t = pts[q].sub(pts[s]).dot(dir) / len2;
                    let off = pts[q].sub(pts[s].add(dir.scale(t))).length();
                    (t > 0.0 && t < 1.0 && off <= eps).then_some((t, q))
                })
                .collect();
            between.sort_by(|x, y| x.0.total_cmp(&y.0));
            out.extend(between.into_iter().map(|(_, q)| q));
        }
        *face = out;
    }

    loops
}

/// The corners `loops` use, and the loops over them.
fn numbered(pts: &[Vec3], mut loops: Vec<Vec<usize>>) -> (Vec<Vec3>, Vec<Vec<usize>>) {
    let mut index: HashMap<usize, usize> = HashMap::new();
    let mut corners = Vec::new();
    for face in &mut loops {
        for k in face.iter_mut() {
            *k = *index.entry(*k).or_insert_with(|| {
                corners.push(pts[*k]);
                corners.len() - 1
            });
        }
    }
    (corners, loops)
}

/// The points, one of each cluster closer than `eps`.
fn distinct(points: &[Vec3], eps: f64) -> Vec<Vec3> {
    let cell = |p: Vec3| ((p.x / eps).floor() as i64, (p.y / eps).floor() as i64, (p.z / eps).floor() as i64);
    let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    let mut kept: Vec<Vec3> = Vec::new();
    for &p in points {
        let (x, y, z) = cell(p);
        let near = (-1..=1).flat_map(|i| (-1..=1).flat_map(move |j| (-1..=1).map(move |k| (x + i, y + j, z + k)))).any(|c| {
            grid.get(&c).is_some_and(|list| list.iter().any(|&q| kept[q].sub(p).length() <= eps))
        });
        if !near {
            grid.entry((x, y, z)).or_default().push(kept.len());
            kept.push(p);
        }
    }
    kept
}

/// The convex polygon of coplanar `corners` (indices into `pts`) about
/// `normal`, counter-clockwise seen from where `normal` points, with no
/// corner where it runs straight on.
fn polygon(pts: &[Vec3], corners: &[usize], normal: Vec3, eps: f64) -> Vec<usize> {
    let helper = if normal.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
    let u = normal.cross(helper);
    let u = u.scale(1.0 / u.length());
    let v = normal.cross(u);
    let mut flat: Vec<(f64, f64, usize)> = corners.iter().map(|&i| (pts[i].dot(u), pts[i].dot(v), i)).collect();
    flat.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.total_cmp(&q.1)));
    // Monotone chain; a turn of height `eps` or less is straight.
    let turn = |o: &(f64, f64, usize), a: &(f64, f64, usize), b: &(f64, f64, usize)| {
        let cross = (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0);
        let base = ((b.0 - o.0).powi(2) + (b.1 - o.1).powi(2)).sqrt();
        cross > eps * base
    };
    let mut hull: Vec<(f64, f64, usize)> = Vec::new();
    for pass in 0..2 {
        let start = hull.len();
        let ordered: Box<dyn Iterator<Item = &(f64, f64, usize)>> = if pass == 0 { Box::new(flat.iter()) } else { Box::new(flat.iter().rev()) };
        for p in ordered {
            while hull.len() >= start + 2 && !turn(&hull[hull.len() - 2], &hull[hull.len() - 1], p) {
                hull.pop();
            }
            hull.push(*p);
        }
        hull.pop();
    }
    hull.into_iter().map(|p| p.2).collect()
}

