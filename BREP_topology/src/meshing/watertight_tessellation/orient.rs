use super::*;

/// Watertight tessellation of a closed solid: coincident triangulation along
/// every shared edge, density driven by `chord_tolerance`.
pub fn tessellate_brep_watertight(solid: &BrepSolid, chord_tolerance: f64) -> Result<Mesh, String> {
    tessellate_with_samples(solid, chord_tolerance, MeshPurpose::Question, None, None)
}

/// Hard triangle limit for a mesh exported at explicit quality.
pub const MAX_EXPORT_MESH_TRIANGLES: usize = 2_000_000;

pub(super) const EXPORT_MESH_LIMIT_ERROR: &str =
    "mesh export exceeds the 2,000,000-triangle limit; choose a coarser export quality";

/// Tessellate the exact solid with independent chord (model units) and normal
/// or tangent turn (radians) settings for this export only.
pub fn tessellate_brep_for_export(
    solid: &BrepSolid,
    chord_tolerance: f64,
    angle: f64,
) -> Result<Mesh, String> {
    tessellate_brep_for_export_with_uv(solid, chord_tolerance, angle, MeshPurpose::Question, None)
}

pub(super) fn tessellate_brep_for_export_with_uv(
    solid: &BrepSolid,
    chord_tolerance: f64,
    angle: f64,
    purpose: MeshPurpose,
    captured: Option<&mut super::spline_chord_audit::CapturedUvs>,
) -> Result<Mesh, String> {
    if !chord_tolerance.is_finite() || chord_tolerance <= 0.0 {
        return Err("export chord tolerance must be positive and finite".into());
    }
    if !angle.is_finite() || angle <= 0.0 || angle > std::f64::consts::PI {
        return Err("export angle must be greater than zero and at most 180 degrees".into());
    }
    let _angle = ExportAngleScope::set(Some(angle));
    if let Some(mesh) = super::display_cylinder::export_revolution_mesh(solid, chord_tolerance, purpose) {
        return Ok(mesh);
    }
    tessellate_with_samples_and_uv(solid, chord_tolerance, purpose, None, None, captured)
}

/// Tessellate with certified shared edge samples and typed edge failures.
/// This opt-in entry point does not depend on environment switches.
pub fn tessellate_brep_watertight_checked(solid: &BrepSolid, chord_tolerance: f64) -> Result<Mesh, TessellationError> {
    if !chord_tolerance.is_finite() || chord_tolerance <= 0.0 {
        return Err(TessellationError::Geometry("chord tolerance must be positive and finite".into()));
    }
    let samples = sample_all_edges_checked(solid, chord_tolerance, true)?;
    tessellate_with_samples(solid, chord_tolerance, MeshPurpose::Question, Some(&samples), None).map_err(Into::into)
}

pub(super) fn tessellate_with_samples(
    solid: &BrepSolid,
    chord_tolerance: f64,
    purpose: MeshPurpose,
    samples: Option<&HashMap<u64, EdgeSamples>>,
    display_chords: Option<&[Option<&super::display_cylinder::DisplayFaceBudget>]>,
) -> Result<Mesh, String> {
    tessellate_with_samples_and_uv(solid, chord_tolerance, purpose, samples, display_chords, None)
}

pub(super) fn tessellate_with_samples_and_uv(
    solid: &BrepSolid,
    chord_tolerance: f64,
    purpose: MeshPurpose,
    samples: Option<&HashMap<u64, EdgeSamples>>,
    display_chords: Option<&[Option<&super::display_cylinder::DisplayFaceBudget>]>,
    captured: Option<&mut super::spline_chord_audit::CapturedUvs>,
) -> Result<Mesh, String> {
    tessellate_with_parts(solid, chord_tolerance, purpose, samples, display_chords, captured, None)
}

pub(super) fn tessellate_with_parts(
    solid: &BrepSolid,
    chord_tolerance: f64,
    purpose: MeshPurpose,
    samples: Option<&HashMap<u64, EdgeSamples>>,
    display_chords: Option<&[Option<&super::display_cylinder::DisplayFaceBudget>]>,
    captured: Option<&mut super::spline_chord_audit::CapturedUvs>,
    parts: Option<super::stride_encode::DisplayFaceParts<'_>>,
) -> Result<Mesh, String> {
    // A disconnected shell is not necessarily another exterior component: in
    // a BREP_WITH_VOIDS its authored winding is negative so its normal points
    // away from material and into the cavity. Preserve that sign through the
    // mesh coherence pass. The overwhelmingly common one-shell path remains
    // the historical positive/outward convention without an extra integral.
    let mut face_shell_signs = Vec::new();
    if solid.shells.len() == 1 {
        face_shell_signs.resize(solid.shells[0].faces.len(), 1_i8);
    } else {
        for shell in &solid.shells {
            let volume = crate::mass_properties::shell_signed_volume(shell)?;
            let sign = if volume < 0.0 { -1_i8 } else { 1_i8 };
            face_shell_signs.resize(face_shell_signs.len() + shell.faces.len(), sign);
        }
    }
    // The whole solid is stride 1 (every face). Validation (closed-shell,
    // no odd-use edges) only makes sense on the complete mesh.
    let profile = crate::watertight_tessellation::profile::begin();
    let (mut mesh, already_finished) = if let Some(samples) = samples {
        super::stride_encode::tessellate_faces_stride_with_parts(
            solid, samples, chord_tolerance, purpose, 1, 0, None, display_chords, captured, parts,
        )?
    } else {
        (super::stride_encode::tessellate_face_stride_with_uv(solid, chord_tolerance, purpose, 1, 0, captured)?.0, false)
    };
    if already_finished {
        crate::watertight_tessellation::profile::end(profile, chord_tolerance, mesh.indices.len() / 3);
        return Ok(mesh);
    }
    if mesh_ids::enabled() && mesh_ids::settle(&mut mesh, &face_shell_signs, solid.shells.len() == 1) {
        let validation_timer = stage_timer(Stage::Validation);
        mesh.validate()?;
        drop(validation_timer);
        crate::watertight_tessellation::profile::end(profile, chord_tolerance, mesh.indices.len() / 3);
        return Ok(mesh);
    }
    drop_coincident_face_triangles(&mut mesh);
    if super::shared_chords::enabled() {
        super::shared_chords::split_shared_chords(&mut mesh, solid);
    }
    // Final orientation pass over the COMPLETE mesh: make every shared edge
    // coherent and match each component to its source shell's material-side
    // orientation. Faces are emitted
    // with the `same_sense` convention, which is per-face consistent but leaves
    // some faces (CW-in-uv seam bands / folded patches) or whole shells wound
    // inward; this pass repairs both at the mesh level. Positions are never
    // touched, so watertightness is preserved (validated below).
    let one_shell_faces: Option<Vec<&FaceRecord>> =
        (solid.shells.len() == 1).then(|| solid.shells[0].faces.iter().collect());
    orient_mesh_coherently_with(&mut mesh, chord_tolerance, &face_shell_signs, one_shell_faces.as_deref())?;
    let guard = (torus_band::mode() == crate::env_read::Mode::On
        || (trimmed_torus::mode() == crate::env_read::Mode::On && !scan_mesh::active())
        || (rational_trim::mode() == crate::env_read::Mode::On && !scan_mesh::active())
        || sphere_certificate::mode() == crate::env_read::Mode::On)
        .then_some((solid, chord_tolerance));
    separate_single_precision_twins(&mut mesh, guard);
    let validation_timer = stage_timer(Stage::Validation);
    mesh.validate()?;
    drop(validation_timer);
    crate::watertight_tessellation::profile::end(profile, chord_tolerance, mesh.indices.len() / 3);
    Ok(mesh)
}

/// SINGLE-PRECISION TWINS: two vertices at different
/// f64 positions that round to the same f32 point weld when the mesh is read at single
/// precision, and every edge round them is then used twice each way. One vertex of each such
/// group is moved along its tangent plane (square to its normal), from two float spacings of
/// its finest coordinate, doubling until its f32 point is unused. Only a vertex whose position no other vertex shares
/// moves: a shared position is an edge sample, emitted once per face, and moving one copy
/// would open the edge. The step stays under a tenth of the vertex's height above the opposite
/// side of every triangle round it, so no triangle turns over. A group with no such vertex,
/// or no step that clears, is left as it was.
fn separate_single_precision_twins(mesh: &mut Mesh, guard: Option<(&BrepSolid, f64)>) {
    let vertices = mesh.positions.len() / 3;
    let point = |positions: &[f64], i: usize| [positions[3 * i], positions[3 * i + 1], positions[3 * i + 2]];
    let bits64 = |p: [f64; 3]| [p[0].to_bits(), p[1].to_bits(), p[2].to_bits()];
    let bits32 = |p: [f64; 3]| [(p[0] as f32).to_bits(), (p[1] as f32).to_bits(), (p[2] as f32).to_bits()];
    let mut copies: FxHashMap<[u64; 3], u32> = FxHashMap::default();
    for i in 0..vertices {
        *copies.entry(bits64(point(&mesh.positions, i))).or_default() += 1;
    }
    // f32 point -> the distinct f64 positions on it (a representative vertex each)
    let mut single: FxHashMap<[u32; 3], Vec<([u64; 3], usize)>> = FxHashMap::default();
    for i in 0..vertices {
        let p = point(&mesh.positions, i);
        let owners = single.entry(bits32(p)).or_default();
        if !owners.iter().any(|(b, _)| *b == bits64(p)) {
            owners.push((bits64(p), i));
        }
    }
    let mut movers: Vec<usize> = Vec::new();
    for owners in single.values().filter(|owners| owners.len() > 1) {
        // keep one position (an edge sample if there is one), move the others that may move
        let keep = owners.iter().position(|(b, _)| copies[b] > 1).unwrap_or(0);
        movers.extend(owners.iter().enumerate().filter(|&(k, (b, _))| k != keep && copies[b] == 1).map(|(_, &(_, i))| i));
    }
    if movers.is_empty() {
        return;
    }
    // Carry the original sphere or torus certificate through the float-twin
    // repair by checking the incident triangles of each proposed move.
    let certificates = guard.map(|(solid, chord)| {
        let sphere_on = sphere_certificate::mode() == crate::env_read::Mode::On;
        let strict_torus = trimmed_torus::mode() == crate::env_read::Mode::On && !scan_mesh::active();
        let torus_on = torus_band::mode() == crate::env_read::Mode::On || strict_torus;
        let spline_on = rational_trim::mode() == crate::env_read::Mode::On && !scan_mesh::active();
        solid.shells.iter().flat_map(|shell| &shell.faces)
            .map(|face| {
                if sphere_on {
                    if let Some(atlas) = crate::SphereAtlas::of_surface(&face.surface) {
                        return sphere_certificate::Certificate::recognize(&face.surface, atlas)
                            .map(|certificate| RepairCertificate::Sphere(
                                certificate, export_chord_for_radius(chord, atlas.radius),
                            ));
                    }
                }
                if torus_on {
                    if let Some(band) = torus_band::Band::recognize(face) {
                        return Some(RepairCertificate::Torus(band, chord, strict_torus));
                    }
                }
                if spline_on && rational_trim::eligible(face) {
                    return Some(RepairCertificate::FixedSpline);
                }
                None
            })
            .collect::<Vec<_>>()
    });
    let mut guarded = FxHashMap::<usize, Vec<usize>>::default();
    let mut height = vec![f64::INFINITY; vertices];
    let wanted: rustc_hash::FxHashSet<usize> = movers.iter().copied().collect();
    for (triangle_index, triangle) in mesh.indices.chunks_exact(3).enumerate() {
        for corner in 0..3 {
            let i = triangle[corner] as usize;
            if !wanted.contains(&i) {
                continue;
            }
            if certificates.as_ref().is_some_and(|bands| {
                bands[mesh.face_ids[triangle_index] as usize].is_some()
            }) {
                guarded.entry(i).or_default().push(triangle_index);
            }
            let [p, a, b] = [i, triangle[(corner + 1) % 3] as usize, triangle[(corner + 2) % 3] as usize]
                .map(|v| Vec3::new(mesh.positions[3 * v], mesh.positions[3 * v + 1], mesh.positions[3 * v + 2]));
            let twice_area = a.sub(p).cross(b.sub(p)).length();
            height[i] = height[i].min(twice_area / b.sub(a).length().max(f64::MIN_POSITIVE));
        }
    }
    for i in movers {
        let p = Vec3::new(mesh.positions[3 * i], mesh.positions[3 * i + 1], mesh.positions[3 * i + 2]);
        let n = Vec3::new(mesh.normals[3 * i], mesh.normals[3 * i + 1], mesh.normals[3 * i + 2]);
        let Ok(n) = n.normalized() else { continue };
        let other = if n.x.abs() <= n.y.abs() && n.x.abs() <= n.z.abs() {
            Vec3::new(1.0, 0.0, 0.0)
        } else if n.y.abs() <= n.z.abs() {
            Vec3::new(0.0, 1.0, 0.0)
        } else {
            Vec3::new(0.0, 0.0, 1.0)
        };
        let Ok(first) = n.cross(other).normalized() else { continue };
        let second = n.cross(first);
        // start at the spacing of the finest coordinate: a step that changes its float is enough
        let finest = [p.x, p.y, p.z].into_iter().map(f64::abs).filter(|c| *c > 0.0).fold(f64::INFINITY, f64::min);
        let spacing = f32::EPSILON as f64 * finest.min(1.0).max(f32::MIN_POSITIVE as f64);
        let limit = 0.1 * height[i];
        let mut step = 2.0 * spacing;
        let mut moved = None;
        'search: while step <= limit {
            for direction in [first, first.scale(-1.0), second, second.scale(-1.0)] {
                let q = p.add(direction.scale(step));
                let key = bits32([q.x, q.y, q.z]);
                if !single.contains_key(&key) {
                    if let Some((bands, incident)) = certificates.as_ref().zip(guarded.get(&i)) {
                        if incident.iter().any(|&t| {
                            let band = bands[mesh.face_ids[t] as usize].as_ref().expect("guarded face");
                            let triangle = mesh.indices.as_chunks::<3>().0[t];
                            let original = triangle.map(|v| torus_band::mesh_point(mesh, v));
                            let moved = triangle.map(|v| {
                                if v as usize == i { q } else { torus_band::mesh_point(mesh, v) }
                            });
                            band.rejects_move(original, moved)
                        }) {
                            continue;
                        }
                    }
                    moved = Some((q, key));
                    break 'search;
                }
            }
            step *= 2.0;
        }
        if let Some((q, key)) = moved {
            if let Some(owners) = single.get_mut(&bits32([p.x, p.y, p.z])) {
                owners.retain(|&(_, v)| v != i);
            }
            single.entry(key).or_default().push((bits64([q.x, q.y, q.z]), i));
            mesh.positions[3 * i..3 * i + 3].copy_from_slice(&[q.x, q.y, q.z]);
        }
    }
}

enum RepairCertificate {
    Sphere(sphere_certificate::Certificate, f64),
    Torus(torus_band::Band, f64, bool),
    FixedSpline,
}

impl RepairCertificate {
    fn rejects_move(&self, original: [Vec3; 3], moved: [Vec3; 3]) -> bool {
        match self {
            Self::Sphere(certificate, chord) => {
                certificate.triangle(original) <= *chord && !(certificate.triangle(moved) <= *chord)
            }
            Self::Torus(band, chord, strict) => {
                let bound = |triangle| {
                    if *strict {
                        band.chord_bound(triangle, *chord)
                    } else {
                        band.triangle_bound(triangle)
                    }
                };
                bound(original) <= *chord && !(bound(moved) <= *chord)
            }
            // The spline proof uses UVs, which the solid mesh no longer
            // carries. Preserve the certified vertex positions.
            Self::FixedSpline => true,
        }
    }
}

/// PINCH: drop every pair of triangles that two DIFFERENT
/// faces emitted on the same three positions. At a pinch (brep-bench viviani-cut: a
/// ball bored by a cylinder tangent inside it) two faces bound a sliver whose
/// thickness falls off quadratically into the node; each face clips its corner ear
/// (node, a, b) from the same three shared edge samples, so the mesh holds that
/// triangle twice and the chord a-b four times. The pair is a zero-thickness slab:
/// removing both copies removes two uses of each of its three edges, one in each
/// direction for a coherent pair, so every other edge keeps its uses and the chord
/// a-b is left once each way between the two faces' next triangles. Positions are
/// compared by their bits, which is what the shared edge samples guarantee.
pub(super) fn drop_coincident_face_triangles(mesh: &mut Mesh) {
    let key = |i: u32| {
        let i = 3 * i as usize;
        [mesh.positions[i].to_bits(), mesh.positions[i + 1].to_bits(), mesh.positions[i + 2].to_bits()]
    };
    let mut seen: FxHashMap<[[u64; 3]; 3], Vec<usize>> = FxHashMap::default();
    let triangles = mesh.indices.len() / 3;
    for t in 0..triangles {
        let mut corners = [key(mesh.indices[3 * t]), key(mesh.indices[3 * t + 1]), key(mesh.indices[3 * t + 2])];
        corners.sort_unstable();
        if corners[0] == corners[1] || corners[1] == corners[2] {
            continue;
        }
        seen.entry(corners).or_default().push(t);
    }
    let mut drop = vec![false; triangles];
    let mut any = false;
    for owners in seen.values().filter(|owners| owners.len() >= 2) {
        // Pair copies across faces; a copy left without a partner from another
        // face stays.
        let mut open: Vec<usize> = Vec::new();
        for &t in owners {
            if let Some(slot) = open.iter().position(|&other| mesh.face_ids[other] != mesh.face_ids[t]) {
                let other = open.swap_remove(slot);
                drop[other] = true;
                drop[t] = true;
                any = true;
            } else {
                open.push(t);
            }
        }
    }
    if !any {
        return;
    }
    let mut indices = Vec::with_capacity(mesh.indices.len());
    let mut face_ids = Vec::with_capacity(mesh.face_ids.len());
    for t in 0..triangles {
        if !drop[t] {
            indices.extend_from_slice(&mesh.indices[3 * t..3 * t + 3]);
            face_ids.push(mesh.face_ids[t]);
        }
    }
    mesh.indices = indices;
    mesh.face_ids = face_ids;
}

/// Geometric normal of triangle `t` in its CURRENT winding (`(b-a)×(c-a)`),
/// magnitude 2·area. Read-only over the mesh arrays.
pub(super) fn tri_geometric_normal(positions: &[f64], indices: &[u32], t: usize) -> [f64; 3] {
    let p = |i: usize| {
        let i = i * 3;
        [positions[i], positions[i + 1], positions[i + 2]]
    };
    let a = p(indices[3 * t] as usize);
    let b = p(indices[3 * t + 1] as usize);
    let c = p(indices[3 * t + 2] as usize);
    let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    [
        e1[1] * e2[2] - e1[2] * e2[1],
        e1[2] * e2[0] - e1[0] * e2[2],
        e1[0] * e2[1] - e1[1] * e2[0],
    ]
}

/// Signed volume of the tetrahedron (origin, a, b, c) for triangle `t` in its
/// CURRENT winding: `a · (b × c) / 6`. Summed over a closed shell it is positive
/// iff the winding faces outward (translation-invariant for a closed surface).
pub fn tetra_signed_volume(positions: &[f64], indices: &[u32], t: usize) -> f64 {
    let p = |i: usize| {
        let i = i * 3;
        [positions[i], positions[i + 1], positions[i + 2]]
    };
    let a = p(indices[3 * t] as usize);
    let b = p(indices[3 * t + 1] as usize);
    let c = p(indices[3 * t + 2] as usize);
    (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
        + a[2] * (b[0] * c[1] - b[1] * c[0]))
        / 6.0
}


/// `orient_mesh_coherently`, given the faces of a ONE-shell solid. Where
/// that shell meshes into more than one closed component, each component's
/// target sign is read from the B-rep volume of its own faces instead of
/// being taken as outward: a hollow ball thickened from a whole sphere
/// (brep-bench thicken/sphere-skin) is one B-rep shell whose two skins are
/// joined only by zero-area pole walls, and its void skin was meshed facing
/// outward (mesh volume 1427.4, the two balls added, against the body's
/// 381.2). A component is re-signed only when the magnitude of its faces'
/// B-rep volume matches its own mesh volume to 2%, so a fragment of an open
/// or gapped mesh keeps the outward convention it had.
pub fn orient_mesh_coherently_with(
    mesh: &mut Mesh,
    chord: f64,
    face_shell_signs: &[i8],
    one_shell_faces: Option<&[&FaceRecord]>,
) -> Result<(), String> {
    let tri_count = mesh.indices.len() / 3;
    if tri_count == 0 {
        return Ok(());
    }
    let vcount = mesh.positions.len() / 3;
    if vcount == 0 {
        return Ok(());
    }
    let _timer = brep_geometry::env_read::var("BREP_TIME_ORIENT")
        .ok()
        .map(|_| web_time::Instant::now());

    // (a) Weld raw vertices by quantized position, so triangles from adjacent
    // faces that meet along a shared edge share welded endpoints.
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for i in 0..vcount {
        for k in 0..3 {
            let x = mesh.positions[3 * i + k];
            if x < lo[k] {
                lo[k] = x;
            }
            if x > hi[k] {
                hi[k] = x;
            }
        }
    }
    let diag = {
        let d = [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
        (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
    };
    if !(diag > 0.0) {
        return Ok(());
    }
    // Shared boundary samples are identical by construction. Preserve their
    // exact edge adjacency before considering approximate seam matches: a
    // chord-sized weld grid must not collapse a real, short boundary edge.
    let mut exact: FxHashMap<[u64; 3], u32> = FxHashMap::default();
    let mut welded = Vec::with_capacity(vcount);
    for point in mesh.positions.chunks_exact(3) {
        if point.iter().any(|x| !x.is_finite()) {
            return Err("orient_mesh_coherently: nonfinite vertex".into());
        }
        let key = std::array::from_fn(|i| {
            if point[i] == 0. {
                0
            } else {
                point[i].to_bits()
            }
        });
        let next = exact.len() as u32;
        welded.push(*exact.entry(key).or_insert(next));
    }
    let mut edge_tris: FxHashMap<(u32, u32), Vec<(u32, bool)>> = FxHashMap::default();
    edge_tris.reserve(tri_count * 3);
    for (t, triangle) in mesh.indices.chunks_exact(3).enumerate() {
        for i in 0..3 {
            let a = welded[triangle[i] as usize];
            let b = welded[triangle[(i + 1) % 3] as usize];
            if a == b {
                continue;
            }
            let (key, forward) = if a < b {
                ((a, b), true)
            } else {
                ((b, a), false)
            };
            edge_tris.entry(key).or_default().push((t as u32, forward));
        }
    }
    // Only one-use exact edges need a geometric seam match. Approximate
    // groups use a disjoint ID range and cannot change an exact shared edge.
    let mut unmatched: Vec<_> = edge_tris
        .iter()
        .filter(|(_, uses)| uses.len() == 1)
        .map(|(&key, _)| key)
        .collect();
    unmatched.sort_unstable();
    if !unmatched.is_empty() {
        let quant = (chord * 1e-2).max(1e-12);
        let mut coarse: FxHashMap<[i64; 3], u32> = FxHashMap::default();
        let mut coarse_id = vec![None; exact.len()];
        for (raw, point) in mesh.positions.chunks_exact(3).enumerate() {
            let coordinates: [f64; 3] =
                std::array::from_fn(|i| ((point[i] - lo[i]) / quant).round());
            // Unrepresentable grid coordinates decline only the approximate match;
            // exact adjacency remains available, without saturating integer keys.
            if coordinates
                .iter()
                .any(|x| !x.is_finite() || x.abs() >= i64::MAX as f64)
            {
                continue;
            }
            let key = coordinates.map(|x| x as i64);
            let next = u32::try_from(exact.len() + coarse.len())
                .map_err(|_| "orient_mesh_coherently: too many welded vertices")?;
            coarse_id[welded[raw] as usize] = Some(*coarse.entry(key).or_insert(next));
        }
        let mut approximate: FxHashMap<(u32, u32), Vec<(u32, bool)>> = FxHashMap::default();
        for (a, b) in unmatched {
            let (Some(ca), Some(cb)) = (coarse_id[a as usize], coarse_id[b as usize]) else {
                continue;
            };
            if ca == cb {
                continue;
            } // never erase a finite edge for a seam match
            let uses = edge_tris.remove(&(a, b)).unwrap();
            let key = if ca < cb { (ca, cb) } else { (cb, ca) };
            approximate.entry(key).or_default().extend(
                uses.into_iter()
                    .map(|(t, forward)| (t, if ca < cb { forward } else { !forward })),
            );
        }
        edge_tris.extend(approximate);
    }

    // (c) Triangle adjacency across 2-manifold edges. `same_dir` means both
    // triangles currently traverse the shared edge the SAME way (incoherent), so
    // their flip bits must DIFFER to become coherent. Non-manifold seam / pole
    // edges (welded to > 2 triangles) are NOT propagated across — pairing their
    // triangles is geometrically ambiguous and forcing a pairing injects
    // contradictory constraints. Leaving them unpropagated only splits the mesh
    // into more components; the outward pass below orients each independently.
    let mut adj: Vec<Vec<(u32, bool)>> = vec![Vec::new(); tri_count];
    for (key, uses) in &edge_tris {
        // Establish exact components first. Approximate seam matches may
        // orient whole components, never contradict an exact shared edge.
        if key.0 >= exact.len() as u32 || uses.len() != 2 {
            continue;
        }
        let (t0, d0) = uses[0];
        let (t1, d1) = uses[1];
        let same_dir = d0 == d1;
        adj[t0 as usize].push((t1, same_dir));
        adj[t1 as usize].push((t0, same_dir));
    }
    // Canonical neighbour order so the flood-fill (and thus every flip) is
    // deterministic regardless of hash-map iteration order.
    for a in adj.iter_mut() {
        a.sort_unstable();
    }

    // Flood-fill: propagate a coherent winding across each connected component
    // (fragments split at non-manifold seams) and record each triangle's
    // component index.
    let mut flip = vec![false; tri_count];
    let mut comp_of = vec![u32::MAX; tri_count];
    let mut stack: Vec<u32> = Vec::new();
    let mut ncomp = 0u32;
    for seed in 0..tri_count {
        if comp_of[seed] != u32::MAX {
            continue;
        }
        comp_of[seed] = ncomp;
        stack.push(seed as u32);
        while let Some(t) = stack.pop() {
            let tf = flip[t as usize];
            for &(nb, same_dir) in &adj[t as usize] {
                if comp_of[nb as usize] != u32::MAX {
                    continue;
                }
                flip[nb as usize] = tf ^ same_dir;
                comp_of[nb as usize] = ncomp;
                stack.push(nb);
            }
        }
        ncomp += 1;
    }
    let ncomp = ncomp as usize;

    // (d) Fragments split at non-manifold seams are re-joined into whole SHELLS.
    // A component is internally coherent but its GLOBAL sign is an independent
    // gauge; two fragments meeting at a seam edge must traverse it oppositely, so
    // their relative gauge is fixed by that edge. A parity union-find over the
    // seam edges resolves every fragment's sign relative to its shell. (Open
    // fragments have no reliable inside/outside on their own — this is why a
    // per-fragment vote fails — but a fully assembled shell is closed, so its
    // signed volume gives a robust outward test.)
    let mut parent: Vec<u32> = (0..ncomp as u32).collect();
    let mut prel = vec![false; ncomp]; // parity from node to its parent
    fn find(parent: &mut [u32], prel: &mut [bool], mut c: u32) -> (u32, bool) {
        let mut par = false;
        // Walk to root accumulating parity.
        let mut path = Vec::new();
        while parent[c as usize] != c {
            path.push(c);
            par ^= prel[c as usize];
            c = parent[c as usize];
        }
        // Path-compress: point every visited node straight at the root with its
        // total parity to the root.
        let mut acc = par;
        for &node in path.iter() {
            let this = prel[node as usize];
            parent[node as usize] = c;
            prel[node as usize] = acc;
            acc ^= this;
        }
        (c, par)
    }
    let mut fwd: Vec<u32> = Vec::new();
    let mut rev: Vec<u32> = Vec::new();
    // Process seam edges in a CANONICAL (sorted) order so the union-find gauge is
    // deterministic regardless of hash-map iteration order.
    let mut seam_keys: Vec<(u32, u32)> = edge_tris.keys().copied().collect();
    seam_keys.sort_unstable();
    for key in &seam_keys {
        let uses = &edge_tris[key];
        // A two-use seam has an unambiguous triangle pair regardless of its
        // initial winding. For non-manifold seams retain the legacy pairing
        // of opposite raw directions. A coherent continuation
        // traverses the edge once each way, so the required relative gauge between
        // the two fragments is 1 exactly when they currently traverse it the SAME
        // effective way (effective dir = raw dir XOR flip).
        fwd.clear();
        rev.clear();
        for &(t, d) in uses {
            if d {
                fwd.push(t);
            } else {
                rev.push(t);
            }
        }
        let pairs = if uses.len() == 2 {
            1
        } else {
            fwd.len().min(rev.len())
        };
        for i in 0..pairs {
            let ((ta, da), (tb, db)) = if uses.len() == 2 {
                (uses[0], uses[1])
            } else {
                ((fwd[i], true), (rev[i], false))
            };
            let (ca, cb) = (comp_of[ta as usize], comp_of[tb as usize]);
            if ca == cb {
                continue;
            }
            let eff_a = da ^ flip[ta as usize];
            let eff_b = db ^ flip[tb as usize];
            let rel = eff_a == eff_b;
            let (ra, pa) = find(&mut parent, &mut prel, ca);
            let (rb, pb) = find(&mut parent, &mut prel, cb);
            if ra != rb {
                parent[ra as usize] = rb;
                prel[ra as usize] = pa ^ pb ^ rel;
            }
        }
    }
    // crel[c] = gauge of fragment c relative to its shell root.
    let mut crel = vec![false; ncomp];
    let mut root_of = vec![0u32; ncomp];
    for c in 0..ncomp as u32 {
        let (r, p) = find(&mut parent, &mut prel, c);
        crel[c as usize] = p;
        root_of[c as usize] = r;
    }
    // Bake the shell-relative gauge into flip, so each shell is now consistently
    // oriented (up to one global sign per shell).
    for t in 0..tri_count {
        if crel[comp_of[t] as usize] {
            flip[t] = !flip[t];
        }
    }

    // (e-orient) Match each coherent component to its SOURCE shell's material
    // orientation. Exterior/disconnected material shells target positive
    // volume; cavity shells target negative volume. A welded component may not
    // mix the two roles.
    let mut shell_vol: HashMap<u32, f64> = HashMap::default();
    let mut shell_target: HashMap<u32, i8> = HashMap::default();
    for t in 0..tri_count {
        let v = tetra_signed_volume(&mesh.positions, &mesh.indices, t);
        let v = if flip[t] { -v } else { v };
        let root = root_of[comp_of[t] as usize];
        *shell_vol.entry(root).or_insert(0.0) += v;
        let face_id = mesh.face_ids.get(t).copied().ok_or_else(|| {
            "orient_mesh_coherently: triangle is missing its source face id".to_string()
        })? as usize;
        let target = *face_shell_signs.get(face_id).ok_or_else(|| {
            format!("orient_mesh_coherently: source face id {face_id} is out of range")
        })?;
        if let Some(previous) = shell_target.insert(root, target) {
            if previous != target {
                return Err(
                    "orient_mesh_coherently: one welded component spans oppositely oriented shells"
                        .into(),
                );
            }
        }
    }
    if let Some(faces) = one_shell_faces.filter(|_| shell_vol.len() > 1) {
        let mut faces_of_root: HashMap<u32, Vec<usize>> = HashMap::default();
        for t in 0..tri_count {
            let root = root_of[comp_of[t] as usize];
            let face = mesh.face_ids[t] as usize;
            let list = faces_of_root.entry(root).or_default();
            if !list.contains(&face) {
                list.push(face);
            }
        }
        for (root, face_indices) in &faces_of_root {
            let mut brep_volume = 0.0;
            for &index in face_indices {
                let Some(face) = faces.get(index) else { continue };
                brep_volume += crate::mass_properties::face_volume_contribution(face)?;
            }
            let mesh_volume = shell_vol.get(root).copied().unwrap_or(0.0);
            let scale = brep_volume.abs().max(mesh_volume.abs());
            if scale > 0.0 && (brep_volume.abs() - mesh_volume.abs()).abs() <= 0.02 * scale {
                shell_target.insert(*root, if brep_volume < 0.0 { -1 } else { 1 });
            }
        }
    }
    if brep_geometry::env_read::var("BREP_DEBUG_ORIENT_SHELLS").is_ok() {
        let mut roots: std::collections::BTreeMap<u32, usize> = Default::default();
        for t in 0..tri_count {
            *roots.entry(root_of[comp_of[t] as usize]).or_insert(0) += 1;
        }
        let mut edge_use: std::collections::BTreeMap<usize, usize> = Default::default();
        for uses in edge_tris.values() {
            *edge_use.entry(uses.len()).or_insert(0) += 1;
        }
        eprintln!(
            "[orient-shells] {ncomp} components -> {} shells | edge-use histogram {edge_use:?}",
            roots.len()
        );
        for (r, n) in roots.iter().filter(|(_, n)| **n > 1) {
            let v = shell_vol.get(r).copied().unwrap_or(0.0);
            let tgt = shell_target.get(r).copied().unwrap_or(1);
            eprintln!("  shell {r}: {n} tris, vol={v:.3e}, target={tgt}");
        }
    }
    for t in 0..tri_count {
        let r = root_of[comp_of[t] as usize];
        let volume_sign = if shell_vol.get(&r).copied().unwrap_or(0.0) < 0.0 {
            -1_i8
        } else {
            1_i8
        };
        if volume_sign != shell_target.get(&r).copied().unwrap_or(1) {
            flip[t] = !flip[t];
        }
    }
    // (f) Make stored normals continuous and material-outward, matching the
    // FINAL winding (into the cavity for a void shell).
    // Reference per raw vertex = sum of the post-flip geometric normals of the
    // triangles touching it; flip any stored normal that opposes it. This turns
    // the folded region's flipped analytic normals continuous (and outward).
    let mut vnref = vec![[0.0f64; 3]; vcount];
    for t in 0..tri_count {
        let mut g = tri_geometric_normal(&mesh.positions, &mesh.indices, t);
        if flip[t] {
            g = [-g[0], -g[1], -g[2]];
        }
        for k in 0..3 {
            let v = mesh.indices[3 * t + k] as usize;
            vnref[v][0] += g[0];
            vnref[v][1] += g[1];
            vnref[v][2] += g[2];
        }
    }
    for v in 0..vcount {
        let r = vnref[v];
        let dot = mesh.normals[3 * v] * r[0]
            + mesh.normals[3 * v + 1] * r[1]
            + mesh.normals[3 * v + 2] * r[2];
        if dot < 0.0 {
            mesh.normals[3 * v] = -mesh.normals[3 * v];
            mesh.normals[3 * v + 1] = -mesh.normals[3 * v + 1];
            mesh.normals[3 * v + 2] = -mesh.normals[3 * v + 2];
        }
    }

    // (e) Apply the winding flips (swap 2nd & 3rd index of each flipped triangle).
    for t in 0..tri_count {
        if flip[t] {
            mesh.indices.swap(3 * t + 1, 3 * t + 2);
        }
    }

    if let Some(start) = _timer {
        let nflip = flip.iter().filter(|&&f| f).count();
        eprintln!(
            "orient_mesh_coherently: {tri_count} tris, {vcount} verts, {ncomp} components, {nflip} flipped in {:?}",
            start.elapsed()
        );
    }
    Ok(())
}

