//! A chord two faces both use inside them: the zero-volume fold
//! (`BREP_TESS_SPLIT_SHARED_CHORDS`, default off).
//!
//! Two faces that meet at a small angle, or that lie within the chord of each
//! other (a sphere shaved by a hair, a torus resting on a cylinder, a helical
//! wall against its cap), each triangulate their side of the shared edges from
//! the same edge samples. Where both surfaces are within the chord of the same
//! straight line between two non-adjacent samples, both faces may take that
//! line as an interior edge. The mesh then has four triangles on one chord and
//! encloses no volume there. `drop_coincident_face_triangles` removes a pair of
//! triangles only when all three corners agree; this pass handles a shared
//! chord whose third corners differ.
//!
//! The chord is split at its surface point in the face whose surface lies
//! farthest from the chord. Only that face's two triangles on it change, so
//! every boundary edge keeps its samples and the mesh stays watertight. A chord
//! is left alone when no face's surface moves its midpoint off the line.

use super::*;

/// Whether shared interior chords are split (`BREP_TESS_SPLIT_SHARED_CHORDS`).
pub(super) fn enabled() -> bool {
    crate::switch!("BREP_TESS_SPLIT_SHARED_CHORDS", false)
}

/// Passes over the mesh: a split can expose another shared chord in a
/// neighbouring triangle; a few passes settle every fold the suites show.
const PASSES: usize = 4;

type Key = [u64; 3];

/// Split every interior chord used by two faces at its surface point in one of
/// them. `solid` gives the faces in the order of `mesh.face_ids`.
pub(super) fn split_shared_chords(mesh: &mut Mesh, solid: &BrepSolid) {
    let faces: Vec<&FaceRecord> = solid.shells.iter().flat_map(|shell| shell.faces.iter()).collect();
    for _ in 0..PASSES {
        if split_pass(mesh, &faces) == 0 {
            return;
        }
    }
}

fn position(mesh: &Mesh, index: u32) -> Vec3 {
    let i = 3 * index as usize;
    Vec3::new(mesh.positions[i], mesh.positions[i + 1], mesh.positions[i + 2])
}

fn key(mesh: &Mesh, index: u32) -> Key {
    let i = 3 * index as usize;
    [
        (mesh.positions[i] + 0.0).to_bits(),
        (mesh.positions[i + 1] + 0.0).to_bits(),
        (mesh.positions[i + 2] + 0.0).to_bits(),
    ]
}

/// One pass: returns the number of chords split.
fn split_pass(mesh: &mut Mesh, faces: &[&FaceRecord]) -> usize {
    let triangles = mesh.indices.len() / 3;
    // Weld once, then look for a directed edge used twice in one sorted list of
    // words: a mesh without a fold (nearly all of them) leaves here.
    let mut ids: FxHashMap<Key, u32> = FxHashMap::default();
    let weld: Vec<u32> = (0..mesh.positions.len() / 3)
        .map(|i| {
            let next = ids.len() as u32;
            *ids.entry(key(mesh, i as u32)).or_insert(next)
        })
        .collect();
    let directed = |t: usize, corner: usize| {
        let (a, b) = (mesh.indices[3 * t + corner], mesh.indices[3 * t + (corner + 1) % 3]);
        ((weld[a as usize] as u64) << 32) | weld[b as usize] as u64
    };
    let mut words: Vec<u64> = (0..triangles).flat_map(|t| (0..3).map(move |corner| (t, corner))).map(|(t, c)| directed(t, c)).collect();
    words.sort_unstable();
    let mut repeated: rustc_hash::FxHashSet<u64> = rustc_hash::FxHashSet::default();
    for pair in words.windows(2) {
        if pair[0] == pair[1] {
            repeated.insert(pair[0]);
            repeated.insert(pair[0].rotate_left(32));
        }
    }
    if repeated.is_empty() {
        return 0;
    }
    // Directed welded edge -> (face, triangle) of every triangle using it,
    // for the repeated edges and their reverses only.
    let mut uses: FxHashMap<(Key, Key), Vec<(u32, usize)>> = FxHashMap::default();
    for t in 0..triangles {
        for corner in 0..3 {
            if !repeated.contains(&directed(t, corner)) {
                continue;
            }
            let (a, b) = (mesh.indices[3 * t + corner], mesh.indices[3 * t + (corner + 1) % 3]);
            uses.entry((key(mesh, a), key(mesh, b))).or_default().push((mesh.face_ids[t], t));
        }
    }
    // Chords that two faces or more each hold as an interior edge: exactly one
    // triangle of the face on each side.
    let mut chords: Vec<(Key, Key)> = uses
        .keys()
        .filter(|(a, b)| a < b)
        .filter(|&&(a, b)| {
            let (forward, backward) = (&uses[&(a, b)], uses.get(&(b, a)));
            let Some(backward) = backward else { return false };
            let interior = |face: u32| {
                forward.iter().filter(|(f, _)| *f == face).count() == 1
                    && backward.iter().filter(|(f, _)| *f == face).count() == 1
            };
            let mut holders: Vec<u32> = forward.iter().map(|(f, _)| *f).filter(|&f| interior(f)).collect();
            holders.sort_unstable();
            holders.dedup();
            holders.len() >= 2
        })
        .copied()
        .collect();
    // Hash order must not decide which chord takes a triangle first.
    chords.sort_unstable();
    let debug = brep_geometry::env_read::var("BREP_DEBUG_TESS").is_ok();
    if debug {
        eprintln!("[shared-chords] {} chords held inside two faces", chords.len());
    }
    let mut touched = vec![false; triangles];
    let mut splits: Vec<(usize, usize, Vec3, Vec3)> = Vec::new();
    for (a, b) in chords {
        let forward = &uses[&(a, b)];
        let backward = &uses[&(b, a)];
        let mut best: Option<(f64, usize, usize, Vec3, Vec3)> = None;
        for &(face, t1) in forward {
            let Some(&(_, t2)) = backward.iter().find(|(f, _)| *f == face) else { continue };
            if touched[t1] || touched[t2] || backward.iter().filter(|(f, _)| *f == face).count() != 1 {
                continue;
            }
            let Some(record) = faces.get(face as usize) else { continue };
            let (pa, pb) = (corner_at(mesh, t1, a), corner_at(mesh, t1, b));
            let (Some(ia), Some(ib)) = (pa, pb) else { continue };
            let (va, vb) = (position(mesh, ia), position(mesh, ib));
            let length = vb.sub(va).length();
            let middle = Vec3::new((va.x + vb.x) * 0.5, (va.y + vb.y) * 0.5, (va.z + vb.z) * 0.5);
            let Ok(foot) = crate::project_point_to_surface(&record.surface, middle) else { continue };
            if debug {
                eprintln!("[shared-chords]   face {face} chord {length:.3e} foot {:.3e}", foot.distance);
            }
            // A foot off the line by rounding gains nothing; one farther than
            // half the chord is not this chord's surface point.
            if !(foot.distance > 1e-9 * length && foot.distance <= 0.5 * length) {
                continue;
            }
            if best.as_ref().is_none_or(|(distance, ..)| foot.distance > *distance) {
                let normal = normal_between(mesh, ia, ib);
                best = Some((foot.distance, t1, t2, foot.point, normal));
            }
        }
        if let Some((_, t1, t2, point, normal)) = best {
            touched[t1] = true;
            touched[t2] = true;
            splits.push((t1, t2, point, normal));
        }
    }
    let count = splits.len();
    for (t1, t2, point, normal) in splits {
        split_chord(mesh, t1, t2, point, normal);
    }
    count
}

/// The corner of triangle `t` that welds to `at`.
fn corner_at(mesh: &Mesh, t: usize, at: Key) -> Option<u32> {
    mesh.indices[3 * t..3 * t + 3].iter().copied().find(|&i| key(mesh, i) == at)
}

fn normal_between(mesh: &Mesh, a: u32, b: u32) -> Vec3 {
    let n = |i: u32| {
        let i = 3 * i as usize;
        Vec3::new(mesh.normals[i], mesh.normals[i + 1], mesh.normals[i + 2])
    };
    let (na, nb) = (n(a), n(b));
    let sum = Vec3::new(na.x + nb.x, na.y + nb.y, na.z + nb.z);
    let length = sum.length();
    if length > 0.0 { Vec3::new(sum.x / length, sum.y / length, sum.z / length) } else { na }
}

/// Split the chord triangles `t1` and `t2` share at a new vertex: each becomes
/// two, in its own winding; each keeps its slot and its second half is appended.
fn split_chord(mesh: &mut Mesh, t1: usize, t2: usize, point: Vec3, normal: Vec3) {
    // Both apexes are read before either triangle changes.
    let apex = |t: usize, other: usize| {
        let theirs: Vec<Key> = (0..3).map(|c| key(mesh, mesh.indices[3 * other + c])).collect();
        (0..3).find(|&c| !theirs.contains(&key(mesh, mesh.indices[3 * t + c])))
    };
    let (Some(apex1), Some(apex2)) = (apex(t1, t2), apex(t2, t1)) else { return };
    let m = (mesh.positions.len() / 3) as u32;
    mesh.positions.extend([point.x, point.y, point.z]);
    mesh.normals.extend([normal.x, normal.y, normal.z]);
    for (t, apex) in [(t1, apex1), (t2, apex2)] {
        // The corner off the chord, then the chord's two ends in winding order.
        let corners = [mesh.indices[3 * t], mesh.indices[3 * t + 1], mesh.indices[3 * t + 2]];
        let (c, a, b) = (corners[apex], corners[(apex + 1) % 3], corners[(apex + 2) % 3]);
        mesh.indices[3 * t..3 * t + 3].copy_from_slice(&[c, a, m]);
        mesh.indices.extend([c, m, b]);
        let face = mesh.face_ids[t];
        mesh.face_ids.push(face);
    }
}
