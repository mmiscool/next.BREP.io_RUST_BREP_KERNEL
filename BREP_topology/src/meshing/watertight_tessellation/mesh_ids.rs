//! One proof in place of three passes over a finished mesh.
//!
//! [`super::orient`] drops triangles two faces emitted on the same positions,
//! winds the mesh coherently, and parts vertices that would weld at single
//! precision. Each pass matches every position afresh. A mesh that comes out
//! of the face meshers closed and coherent needs only the sign of each
//! component and of its stored normals, and [`settle`] shows that from one
//! matching of the positions:
//! - no two positions round to one f32 point, so nothing is to be parted;
//! - every edge between positions is used exactly twice, once each way, so
//!   there is no seam to match on a grid and no triangle to turn over within
//!   its component;
//! - no component is two triangles, the only closed coherent pair on the
//!   same three positions.
//! Where any of it does not hold it leaves the mesh as it was, and the three
//! passes run.
//!
//! The signs are settled as steps (e-orient) and (f) of
//! [`super::orient::orient_mesh_coherently_with`] settle them, in the same
//! order of summing: [`settle`] must change whenever those steps do.

use super::orient::{tetra_signed_volume, tri_geometric_normal};
use super::*;

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_MESH_SHARED_IDS", true)
}

const NONE: u32 = u32::MAX;

/// A position's id for every vertex. Zero is read without its sign, as the
/// orientation pass reads it. `None` where two positions share an f32 point,
/// or a coordinate is not finite.
fn position_ids(positions: &[f64]) -> Option<(Vec<u32>, usize)> {
    let vertices = positions.as_chunks::<3>().0;
    let mut first: FxHashMap<[u32; 3], (u32, u32)> = FxHashMap::default();
    first.reserve(vertices.len());
    let mut ids = Vec::with_capacity(vertices.len());
    for (i, point) in vertices.iter().enumerate() {
        if point.iter().any(|x| !x.is_finite()) {
            return None;
        }
        // Adding zero turns -0 into 0 and changes nothing else.
        let key = point.map(|x| (x as f32 + 0.0).to_bits());
        let next = first.len() as u32;
        let &mut (id, owner) = first.entry(key).or_insert((next, i as u32));
        if id != next && vertices[owner as usize] != *point {
            return None;
        }
        ids.push(id);
    }
    let count = first.len();
    Some((ids, count))
}

fn root(parent: &mut [u32], mut t: u32) -> u32 {
    while parent[t as usize] != t {
        let up = parent[parent[t as usize] as usize];
        parent[t as usize] = up;
        t = up;
    }
    t
}

/// The component of every triangle and how many there are, where every edge
/// is used once each way. An edge between two copies of one position is no
/// edge, as in the orientation pass.
fn coherent_components(indices: &[u32], ids: &[u32], positions: usize) -> Option<(Vec<u32>, usize)> {
    let triangles = indices.as_chunks::<3>().0;
    let edges = || {
        triangles.iter().enumerate().flat_map(|(t, corners)| {
            let [a, b, c] = corners.map(|v| ids[v as usize]);
            [(a, b), (b, c), (c, a)].into_iter().filter(|(a, b)| a != b).map(move |(a, b)| (t as u32, a, b))
        })
    };
    // The uses of the edges out of each position, by the position they leave.
    let mut start = vec![0u32; positions + 1];
    for (_, a, _) in edges() {
        start[a as usize + 1] += 1;
    }
    for i in 0..positions {
        start[i + 1] += start[i];
    }
    let mut fill = start.clone();
    let mut out = vec![(NONE, NONE); start[positions] as usize];
    for (t, a, b) in edges() {
        let slot = &mut fill[a as usize];
        out[*slot as usize] = (b, t);
        *slot += 1;
    }
    for a in 0..positions {
        let own = &mut out[start[a] as usize..start[a + 1] as usize];
        own.sort_unstable();
        if own.windows(2).any(|pair| pair[0].0 == pair[1].0) {
            return None;
        }
    }
    let mut parent: Vec<u32> = (0..triangles.len() as u32).collect();
    for (t, a, b) in edges() {
        let back = &out[start[b as usize] as usize..start[b as usize + 1] as usize];
        let other = back[back.binary_search_by_key(&a, |&(to, _)| to).ok()?].1;
        if a < b {
            let (p, q) = (root(&mut parent, t), root(&mut parent, other));
            parent[p.max(q) as usize] = p.min(q);
        }
    }
    let mut component = vec![NONE; triangles.len()];
    let mut sizes: Vec<u32> = Vec::new();
    for t in 0..triangles.len() as u32 {
        // The root is the component's lowest triangle, met first.
        let r = root(&mut parent, t);
        if r == t {
            component[t as usize] = sizes.len() as u32;
            sizes.push(0);
        }
        component[t as usize] = component[r as usize];
        sizes[component[t as usize] as usize] += 1;
    }
    sizes.iter().all(|&size| size > 2).then_some((component, sizes.len()))
}

/// Finish `mesh` where it can be shown the three passes would change no more
/// than the sign of a component and of its normals; `false`, and the mesh
/// untouched, where not.
pub(super) fn settle(mesh: &mut Mesh, face_shell_signs: &[i8], one_shell: bool) -> bool {
    let count = mesh.indices.len() / 3;
    if count == 0 || mesh.face_ids.len() != count || mesh.normals.len() != mesh.positions.len() {
        return false;
    }
    let Some((ids, positions)) = position_ids(&mesh.positions) else { return false };
    let Some((component, components)) = coherent_components(&mesh.indices, &ids, positions) else { return false };
    // One shell in several components takes its signs from the B-rep.
    if components > 1 && one_shell {
        return false;
    }
    let mut volume = vec![0.0f64; components];
    let mut target = vec![0i8; components];
    for t in 0..count {
        let c = component[t] as usize;
        volume[c] += tetra_signed_volume(&mesh.positions, &mesh.indices, t);
        let Some(&sign) = face_shell_signs.get(mesh.face_ids[t] as usize) else { return false };
        if target[c] != 0 && target[c] != sign {
            return false;
        }
        target[c] = sign;
    }
    let flip: Vec<bool> = volume.iter().zip(&target).map(|(v, sign)| (if *v < 0.0 { -1 } else { 1 }) != *sign).collect();
    let mut outward = vec![[0.0f64; 3]; mesh.positions.len() / 3];
    for t in 0..count {
        let mut g = tri_geometric_normal(&mesh.positions, &mesh.indices, t);
        if flip[component[t] as usize] {
            g = [-g[0], -g[1], -g[2]];
        }
        for k in 0..3 {
            let sum = &mut outward[mesh.indices[3 * t + k] as usize];
            for axis in 0..3 {
                sum[axis] += g[axis];
            }
        }
    }
    for (normal, r) in mesh.normals.as_chunks_mut::<3>().0.iter_mut().zip(&outward) {
        if normal[0] * r[0] + normal[1] * r[1] + normal[2] * r[2] < 0.0 {
            *normal = [-normal[0], -normal[1], -normal[2]];
        }
    }
    if flip.contains(&true) {
        for t in 0..count {
            if flip[component[t] as usize] {
                mesh.indices.swap(3 * t + 1, 3 * t + 2);
            }
        }
    }
    true
}

