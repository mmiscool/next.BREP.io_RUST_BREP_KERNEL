//! The hull's faces from a triangle mesh that is exactly convex (`BREP_HULL_EXACT`, default on).
//!
//! Points meant for one plane or one line and out of it by about the tolerance came back as faces that do not close, for two reasons.
//! The mesh was grown with the tolerance: a point a little above one triangle and a little below its neighbour opened it. And
//! every face dropped its nearly straight corners by itself: one dropped by a face and kept by the next left an edge without partner.
//!
//! That hull is still asked first, and kept as it is where it passes the check below: what was right stays the same, face for face.
//!
//! Where it does not, a point is outside a triangle by the sign of an exact determinant, so the mesh closes; the tolerance
//! only merges. Triangles are merged while the WHOLE face stays flat, not one triangle after another. The faces are the
//! outlines of the merged triangles, and a corner between the same two faces is dropped from both or from neither.
//!
//! Only the hull as a solid is made so. `convex_hull_polyhedron`, the corners and faces for a rounded hull or a Minkowski sum, is the
//! same with the switch on: made this way it kept both of two corners a few tolerances apart, and sums that are built without
//! the switch were refused. A sum's corners alone (`convex_hull_corners`) are held to the mesh's volume, so that none is lost.
//!
//! What comes out is checked before it is taken, the loops ([`Mesh::taken`]) and the solid built from them ([`Mesh::holds`]): a plate a
//! few tolerances thick can lose its sides to its broad faces, and the solid's builder takes two corners very near one another for one.
//! Then less is merged, down to the bare triangles.
//!
//! Where the check itself fails (no closed mesh, a volume out of range, a solid that cannot be measured), nothing is known against the
//! hull made with the switch off, and it is the answer; `BREP_DEBUG_FALLBACK_FIRES` says so.
//!
//! WHAT STILL PASSES: with `eps` the tolerance (a ten-billionth of the size), a volume off by [`SLACK`] `eps` times the surface or a
//! thousandth of itself, whichever is less, an area off by [`SLACK`] `eps` times the length of the edges, and a point [`ASTRAY`]
//! `eps` outside, one more where it was taken for another point.
use super::{input, Facet};
use crate::{BrepSolid, KernelRefusal, Vec3};
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_HULL_EXACT", true)
}

/// How many tolerances the corners of a merged face may stand off its plane. A polyhedron's faces are asked for ten.
const FLAT: f64 = 8.0;
/// Up to how many tolerances across a triangle is a needle: its normal is mostly round-off, so it is merged by the whole
/// face's flatness alone. Under [`FLAT`], so that one along a true edge finds a face to join.
const NEEDLE: f64 = 7.0;

type Edge = (usize, usize);

fn edges([a, b, c]: [usize; 3]) -> [Edge; 3] {
    [(a, b), (b, c), (c, a)]
}

/// Whether `p` lies on the outer side of the triangle `v`, exactly.
fn outside(pts: &[Vec3], [a, b, c]: [usize; 3], p: usize) -> bool {
    let at = |k: usize| robust::Coord3D { x: pts[k].x, y: pts[k].y, z: pts[k].z };
    robust::orient3d(at(a), at(b), at(c), at(p)) < 0.0
}

/// `x`, or 0 where it is next to nothing beside the tolerance.
fn sited(x: f64, eps: f64) -> f64 {
    if x.abs() < 1e-20 * eps { 0.0 } else { x }
}

/// How many tolerances the surface may move in all, read from the volume and from the area. Right hulls of rounded coordinates
/// came to 1.
const SLACK: f64 = 4.0;
/// How many tolerances a point may stand outside a face. Right hulls of rounded coordinates came to 15.
const ASTRAY: f64 = 20.0;

/// The exactly convex triangle mesh, and what it measures.
pub(super) struct Mesh<'a> {
    pts: &'a [Vec3],
    facets: Vec<Facet>,
    by_edge: HashMap<Edge, usize>,
    /// The corners across the edges at each corner.
    beside: Vec<Vec<usize>>,
    volume: f64,
    area: f64,
    eps: f64,
}

/// Why a hull is not taken.
enum Fault {
    /// This corner is out of its face's plane.
    Astray(Vec3),
    /// It does not close, does not build, or does not measure what the mesh does.
    Wrong,
    /// Its solid could not be measured.
    Unread,
}

/// How much of the mesh is merged.
#[derive(Clone, Copy, PartialEq)]
enum Merge {
    /// Level triangles, then the needles.
    All,
    /// Level triangles.
    Level,
    /// None.
    Bare,
}

/// Six times the volume inside `loops`, read about one of its corners: about a far origin it would drown.
fn six_volumes(pts: &[Vec3], loops: impl Iterator<Item = Vec<usize>>) -> f64 {
    let about = pts[0];
    loops.flat_map(|v| (1..v.len() - 1).map(|k| [v[0], v[k], v[k + 1]]).collect::<Vec<_>>()).map(|v| v.map(|k| pts[k].sub(about))).map(|[a, b, c]| a.dot(b.cross(c))).sum()
}

impl<'a> Mesh<'a> {
    /// The mesh of `pts`, grown from the four corners `first`, which span a volume. None where it can judge no hull: its triangles
    /// do not close, or its volume is so small or so large that the products behind it are not exact.
    pub(super) fn new(pts: &'a [Vec3], first: [usize; 4], eps: f64) -> Option<Self> {
        let facets = mesh(pts, first, eps);
        let by_edge: HashMap<Edge, usize> = facets.iter().enumerate().flat_map(|(f, facet)| edges(facet.v).map(|edge| (edge, f))).collect();
        if by_edge.len() != 3 * facets.len() || by_edge.keys().any(|&(i, j)| !by_edge.contains_key(&(j, i))) {
            return None;
        }
        let mut beside = vec![Vec::new(); pts.len()];
        for &(i, j) in by_edge.keys() {
            beside[i].push(j);
        }
        let volume = six_volumes(pts, facets.iter().map(|facet| facet.v.to_vec())) / 6.0;
        let area = facets.iter().map(|f| 0.5 * pts[f.v[1]].sub(pts[f.v[0]]).cross(pts[f.v[2]].sub(pts[f.v[0]])).length()).sum();
        (1e-200..1e200).contains(&volume).then_some(Self { pts, facets, by_edge, beside, volume, area, eps })
    }

    /// The first hull that can be built and [`Mesh::attempt`] takes: `swept`, the one made with the switch off, then
    /// the merged ones. Or the refusal to give. None where the solid of `swept` could not be measured: nothing is known
    /// against it.
    pub(super) fn first_taken(&self, swept: Vec<Vec<usize>>) -> Option<Result<BrepSolid, KernelRefusal>> {
        match self.attempt(swept) {
            Ok(made) => return Some(Ok(made)),
            Err(Fault::Unread) => return None,
            Err(_) => {}
        }
        let mut astray = None;
        for merge in [Merge::All, Merge::Level, Merge::Bare] {
            let face_of = if merge == Merge::Bare { (0..self.facets.len()).collect() } else { merged(self.pts, &self.facets, &self.by_edge, self.eps, merge) };
            let Some(loops) = outlines(self.pts, &self.by_edge, &face_of, self.eps) else { continue };
            match self.attempt(loops) {
                Ok(made) => return Some(Ok(made)),
                Err(Fault::Astray(point)) => astray = astray.or(Some(point)),
                Err(_) => {}
            }
        }
        let at = astray.map_or(String::new(), |p: Vec3| format!(" One of them is at ({}, {}, {}).", p.x, p.y, p.z));
        Some(Err(input("convex_hull_nearly_flat", format!("some points are almost, but not quite, in one plane. Move them into the plane or further out of it.{at}"))))
    }

    /// `loops` checked, built, and the result checked.
    fn attempt(&self, loops: Vec<Vec<usize>>) -> Result<BrepSolid, Fault> {
        self.taken(&loops)?;
        let (corners, faces) = super::numbered(self.pts, loops);
        let made = crate::make_polyhedron_brep(&corners, &faces).map_err(|_| Fault::Wrong)?;
        let sides: Vec<usize> = faces.iter().map(Vec::len).collect();
        self.holds(&made, corners.len(), &sides).map(|()| made)
    }

    /// The mesh's corners, where the hull of `kept` is smaller than the mesh by more than the check lets pass.
    pub(super) fn corners_beyond(&self, kept: &[Vec3]) -> Option<Vec<Vec3>> {
        let same = super::spanned(kept).ok().and_then(|(pts, first, eps)| Some(Mesh::new(&pts, first, eps)?.volume));
        if same.is_some_and(|volume| self.volume - volume <= (SLACK * self.eps * self.area).min(1e-3 * self.volume)) {
            return None;
        }
        Some(self.beside.iter().zip(self.pts).filter(|(beside, _)| !beside.is_empty()).map(|(_, &p)| p).collect())
    }

    /// Whether a volume and an area over edges of this length in all are the mesh's.
    fn measures(&self, volume: f64, area: f64, edges: f64) -> bool {
        let slack = SLACK * self.eps;
        (volume - self.volume).abs() <= (slack * self.area).min(1e-3 * self.volume) && (area - self.area).abs() <= slack * edges
    }

    /// Whether `loops` close, are as flat as a polyhedron's faces are asked to be, measure what the mesh does and leave no point
    /// outside. The fault names the corner farthest out of its face's plane, if that is what is wrong.
    fn taken(&self, loops: &[Vec<usize>]) -> Result<(), Fault> {
        if loops.len() < 4 || loops.iter().any(|face| face.len() < 3) {
            return Err(Fault::Wrong);
        }
        let sides = || loops.iter().flat_map(|face| (0..face.len()).map(move |k| (face[k], face[(k + 1) % face.len()])));
        let once: HashSet<Edge> = sides().collect();
        if once.len() != sides().count() || once.iter().any(|&(i, j)| i == j || !once.contains(&(j, i))) {
            return Err(Fault::Wrong);
        }
        let limit = crate::polyhedron::flatness(loops.iter().flatten().map(|&k| self.pts[k]));
        let (mut areas, mut lengths) = (0.0, 0.0);
        let mut out_of_plane: Option<(f64, Vec3)> = None;
        let mut covered = true;
        for face in loops {
            let corners: Vec<Vec3> = face.iter().map(|&k| self.pts[k]).collect();
            let Some((centre, area)) = crate::polyhedron::face_plane(&corners, limit) else { return Err(Fault::Astray(corners[0])) };
            let round: f64 = (0..corners.len()).map(|k| corners[k].sub(corners[(k + 1) % corners.len()]).length()).sum();
            let normal = area.scale(1.0 / area.length());
            areas += 0.5 * area.length();
            lengths += 0.5 * round;
            for corner in corners {
                let off = corner.sub(centre).dot(normal).abs();
                if off > limit && out_of_plane.is_none_or(|(most, _)| off > most) {
                    out_of_plane = Some((off, corner));
                }
            }
            // The plane of a needle is mostly round-off, and says nothing of the points.
            covered &= area.length() <= 0.5 * ASTRAY * self.eps * 0.5 * round || self.outside(face, centre, normal) <= ASTRAY * self.eps;
        }
        if let Some((_, corner)) = out_of_plane {
            return Err(Fault::Astray(corner));
        }
        let volume = six_volumes(self.pts, loops.iter().cloned()) / 6.0;
        if covered && self.measures(volume, areas, lengths) { Ok(()) } else { Err(Fault::Wrong) }
    }

    /// How far a point stands outside the plane of a face. The mesh is convex, so its corners above any level hang together: walked
    /// from the face's own, those just under its plane too, none is missed.
    fn outside(&self, face: &[usize], centre: Vec3, normal: Vec3) -> f64 {
        let mut seen: HashSet<usize> = face.iter().copied().collect();
        let mut todo = face.to_vec();
        let mut most = 0.0f64;
        while let Some(corner) = todo.pop() {
            let height = self.pts[corner].sub(centre).dot(normal);
            most = most.max(height);
            if height > -ASTRAY * self.eps {
                todo.extend(self.beside[corner].iter().copied().filter(|&next| seen.insert(next)));
            }
        }
        most
    }

    /// Whether the solid built from `faces` over `corners` is valid, has just those faces, edges and corners, and measures what
    /// the mesh does.
    fn holds(&self, solid: &BrepSolid, corners: usize, faces: &[usize]) -> Result<(), Fault> {
        let edges: Vec<_> = solid.edges.iter().filter(|edge| !edge.degenerate).collect();
        let ends: HashSet<u64> = edges.iter().flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id]).collect();
        let places: HashMap<u64, Vec3> = solid.vertices.iter().map(|vertex| (vertex.id, vertex.point)).collect();
        let mut made: Vec<usize> = solid.shells.iter().flat_map(|shell| &shell.faces).map(|face| face.loops.iter().map(|ring| ring.coedges.len()).sum()).collect();
        let mut asked = faces.to_vec();
        made.sort_unstable();
        asked.sort_unstable();
        if made != asked || 2 * edges.len() != faces.iter().sum::<usize>() || ends.len() != corners || !solid.validate().is_empty() {
            return Err(Fault::Wrong);
        }
        let Some(length) = edges.iter().map(|edge| Some(places.get(&edge.end_vertex_id)?.sub(*places.get(&edge.start_vertex_id)?).length())).sum::<Option<f64>>() else { return Err(Fault::Wrong) };
        let got = crate::solid_mass_properties(solid).map_err(|_| Fault::Unread)?;
        if self.measures(got.volume, got.surface_area, length) { Ok(()) } else { Err(Fault::Wrong) }
    }
}

/// The triangles of the hull: point by point, those it is outside of go, and new ones join their horizon to it.
fn mesh(pts: &[Vec3], [a, b, c, d]: [usize; 4], eps: f64) -> Vec<Facet> {
    // A coordinate near the smallest number there is (5e-324 for 0) loses its products, and the side read from it is no longer
    // exact: the triangles then do not close. Asked with 0 in its place, for the sides only.
    let sited: Vec<Vec3> = pts.iter().map(|p| Vec3::new(sited(p.x, eps), sited(p.y, eps), sited(p.z, eps))).collect();
    let mut facets: Vec<Facet> = [([a, b, c], d), ([a, b, d], c), ([a, c, d], b), ([b, c, d], a)]
        .into_iter()
        .map(|(v, opposite)| Facet::new(pts, if outside(&sited, v, opposite) { [v[0], v[2], v[1]] } else { v }))
        .collect();
    for p in (0..pts.len()).filter(|p| ![a, b, c, d].contains(p)) {
        let seen: Vec<bool> = facets.iter().map(|facet| outside(&sited, facet.v, p)).collect();
        // Ordered: the new triangles, and so the hull's faces, follow it.
        let gone: BTreeSet<Edge> = facets.iter().zip(&seen).filter(|(_, &seen)| seen).flat_map(|(facet, _)| edges(facet.v)).collect();
        if gone.is_empty() {
            continue;
        }
        let mut seen = seen.into_iter();
        facets.retain(|_| !seen.next().unwrap_or(false));
        facets.extend(gone.iter().filter(|&&(i, j)| !gone.contains(&(j, i))).map(|&(i, j)| Facet::new(pts, [i, j, p])));
    }
    facets
}

/// The face each triangle belongs to.
fn merged(pts: &[Vec3], facets: &[Facet], by_edge: &HashMap<Edge, usize>, eps: f64, merge: Merge) -> Vec<usize> {
    let area: Vec<Vec3> = facets.iter().map(|f| pts[f.v[1]].sub(pts[f.v[0]]).cross(pts[f.v[2]].sub(pts[f.v[0]]))).collect();
    let length = |(i, j): Edge| pts[j].sub(pts[i]).length();
    let mut face_of: Vec<usize> = (0..facets.len()).collect();
    let mut members: Vec<Vec<usize>> = (0..facets.len()).map(|f| vec![f]).collect();
    let flat = |one: &[usize], other: &[usize]| {
        let both = || one.iter().chain(other);
        let normal = both().fold(Vec3::new(0.0, 0.0, 0.0), |sum, &f| sum.add(area[f]));
        let corners: BTreeSet<usize> = both().flat_map(|&f| facets[f].v).collect();
        let centre = corners.iter().fold(Vec3::new(0.0, 0.0, 0.0), |sum, &k| sum.add(pts[k])).scale(1.0 / corners.len() as f64);
        let size = normal.length();
        size > 0.0 && corners.iter().all(|&k| pts[k].sub(centre).dot(normal).abs() <= FLAT * eps * size)
    };
    // The widest triangles first: their planes are the surest.
    let mut order: Vec<usize> = (0..facets.len()).collect();
    order.sort_by(|&f, &g| area[g].length().total_cmp(&area[f].length()).then(f.cmp(&g)));
    let needle: Vec<bool> = facets.iter().zip(&area).map(|(facet, area)| area.length() <= NEEDLE * eps * edges(facet.v).into_iter().map(length).fold(0.0, f64::max)).collect();
    // The triangles across the sides of `f` that lie in its plane.
    let level = |f: usize| {
        let across = edges(facets[f].v).map(|(i, j)| by_edge[&(j, i)]);
        across.into_iter().filter(|&g| {
            !needle[f] && !needle[g] && facets[f].normal.dot(facets[g].normal) > 0.0 && facets[g].v.iter().all(|&k| facets[f].height(pts[k]).abs() <= eps)
        }).collect::<Vec<_>>()
    };
    // A patch of level triangles is asked as a whole first: a flat face of n corners is then read once, not n times.
    let mut asked = vec![false; facets.len()];
    for &first in &order {
        if std::mem::replace(&mut asked[first], true) {
            continue;
        }
        let mut patch = vec![first];
        let mut at = 0;
        while at < patch.len() {
            for g in level(patch[at]) {
                if !std::mem::replace(&mut asked[g], true) {
                    patch.push(g);
                }
            }
            at += 1;
        }
        if patch.len() > 1 && flat(&patch, &[]) {
            for &f in &patch {
                face_of[f] = first;
                members[f].clear();
            }
            members[first] = patch;
        }
    }
    // Joins two faces if they are flat together.
    let mut join = |face_of: &mut Vec<usize>, one: usize, other: usize| {
        let (from, to) = (face_of[one], face_of[other]);
        if from == to || !flat(&members[from], &members[to]) {
            return false;
        }
        let moved = std::mem::take(&mut members[from]);
        for &f in &moved {
            face_of[f] = to;
        }
        members[to].extend(moved);
        true
    };
    // Triangle by triangle where a patch was not flat.
    for &f in &order {
        for g in level(f) {
            join(&mut face_of, f, g);
        }
    }
    // Then the needles, each to the first face across its sides, the longest first, that stays flat with it.
    for &f in order.iter().filter(|&&f| merge == Merge::All && needle[f]) {
        let mut sides = edges(facets[f].v);
        sides.sort_by(|&one, &other| length(other).total_cmp(&length(one)));
        for (i, j) in sides {
            if join(&mut face_of, f, by_edge[&(j, i)]) {
                break;
            }
        }
    }
    // Last, neighbours that are flat together: a needle taken by one half of a side can part it from the other half.
    for &f in order.iter().filter(|_| merge == Merge::All) {
        for (i, j) in edges(facets[f].v) {
            join(&mut face_of, f, by_edge[&(j, i)]);
        }
    }
    face_of
}

/// The loops round the merged faces. A corner where three faces and more meet stays; between two such the run of corners is one that the
/// same two faces share, and [`bends`] says for both which of it stay. A face left with two corners was a needle: its
/// neighbours then meet along it. `None` where a face is not bounded by one loop through two such corners at least.
fn outlines(pts: &[Vec3], by_edge: &HashMap<Edge, usize>, face_of: &[usize], eps: f64) -> Option<Vec<Vec<usize>>> {
    let mut next: BTreeMap<usize, BTreeMap<usize, usize>> = BTreeMap::new();
    let mut meeting: HashMap<usize, usize> = HashMap::new();
    for (&(i, j), &f) in by_edge {
        if face_of[by_edge[&(j, i)]] == face_of[f] {
            continue;
        }
        if next.entry(face_of[f]).or_default().insert(i, j).is_some() {
            return None;
        }
        *meeting.entry(i).or_default() += 1;
    }
    let mut loops = Vec::with_capacity(next.len());
    for around in next.values() {
        let start = *around.keys().find(|corner| meeting[*corner] > 2)?;
        let (mut corners, mut run, mut walked) = (Vec::new(), vec![start], 0);
        let mut turns = 0;
        loop {
            let corner = *around.get(run.last()?)?;
            walked += 1;
            run.push(corner);
            if meeting[&corner] > 2 {
                turns += 1;
                corners.push(run[0]);
                // Read from the same end for both faces.
                if run[0] < corner {
                    corners.extend(bends(pts, &run, eps));
                } else {
                    run.reverse();
                    corners.extend(bends(pts, &run, eps).into_iter().rev());
                }
                run = vec![corner];
            }
            if corner == start {
                break;
            }
            if walked > around.len() {
                return None;
            }
        }
        if walked != around.len() || turns < 2 {
            return None;
        }
        if corners.len() > 2 {
            loops.push(corners);
        }
    }
    Some(loops)
}

/// The corners inside `run` without which it would stray more than `eps` from its straight pieces.
fn bends(pts: &[Vec3], run: &[usize], eps: f64) -> Vec<usize> {
    let mut kept = Vec::new();
    let mut todo = vec![(0, run.len() - 1)];
    while let Some((from, to)) = todo.pop() {
        let (start, along) = (pts[run[from]], pts[run[to]].sub(pts[run[from]]));
        let off = |k: usize| {
            let aside = pts[run[k]].sub(start);
            aside.sub(along.scale((aside.dot(along) / along.dot(along)).clamp(0.0, 1.0))).length()
        };
        let Some(far) = (from + 1..to).max_by(|&one, &other| off(one).total_cmp(&off(other))) else { continue };
        if off(far) > eps {
            kept.push(far);
            todo.extend([(from, far), (far, to)]);
        }
    }
    kept.sort_unstable();
    kept.into_iter().map(|k| run[k]).collect()
}
