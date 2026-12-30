use super::*;
use super::display_cylinder::DisplayFaceBudget;
use super::spline_chord_audit::{CapturedUvs, FaceUvs, wants_uv};
use std::borrow::Cow;

/// Tessellate only the faces whose global sequential index `i` satisfies
/// `i % stride == offset`, leaving every other face out of the returned mesh.
///
/// This exists so a large solid can be meshed in parallel across several
/// worker WASM instances: dispatch `stride` calls with `offset` 0..stride-1
/// and concatenate the fragments. Two properties make that safe:
///  - Edge samples are recomputed here from the solid and are DETERMINISTIC
///    (interior points from `curve.evaluate`, endpoints pinned to the exact
///    shared vertex-record points), so two workers meshing disjoint face sets
///    produce byte-identical boundary vertices that weld into a watertight
///    whole — the same guarantee the single-call path relies on.
///  - The union over `offset` 0..stride-1 is exactly the set of all faces, so
///    coverage is complete even when the caller's face count is a stale
///    estimate (the caller only needs to pick `stride`, never an exact range).
///
/// Sequential face ids are assigned over ALL faces (not just the meshed ones),
/// so a fragment's `face_ids` match the single-call output for the same solid.
/// Unlike [`tessellate_brep_watertight`] this does NOT validate the mesh — a
/// face subset is not a closed shell; validate after concatenation.
pub fn tessellate_brep_watertight_face_stride(
    solid: &BrepSolid,
    chord_tolerance: f64,
    stride: usize,
    offset: usize,
) -> Result<Mesh, String> {
    tessellate_brep_watertight_face_stride_keyed(solid, chord_tolerance, stride, offset).map(|(mesh, _)| mesh)
}

/// [`tessellate_brep_watertight_face_stride`] handing back, beside the mesh,
/// each meshed face's content key (`face_memo::key`: the face record, its
/// coedges' shared samples and the chord), in the order the faces were meshed.
/// Two faces with equal keys mesh to the same bits; the soundness scan keys
/// its face-pair memo on them.
pub fn tessellate_brep_watertight_face_stride_keyed(
    solid: &BrepSolid,
    chord_tolerance: f64,
    stride: usize,
    offset: usize,
) -> Result<(Mesh, Vec<[u64; 2]>), String> {
    tessellate_face_stride_with_uv(solid, chord_tolerance, MeshPurpose::Question, stride, offset, None)
}

pub(super) fn tessellate_face_stride_with_uv(
    solid: &BrepSolid,
    chord_tolerance: f64,
    purpose: MeshPurpose,
    stride: usize,
    offset: usize,
    captured: Option<&mut CapturedUvs>,
) -> Result<(Mesh, Vec<[u64; 2]>), String> {
    if !(chord_tolerance > 0.0) || !chord_tolerance.is_finite() {
        return Err("tessellate_brep_watertight: chord tolerance must be positive".into());
    }
    let armed_here = arm_for_face_lines();
    let started = profile_started();
    let samples = sample_all_edges(solid, chord_tolerance)?;
    let sampling_ms = elapsed_ms(started);
    tess_profile(|p| p.edge_sampling_ms += sampling_ms);
    let mut keys = Vec::new();
    let mesh = tessellate_faces_stride_with_chords(
        solid, &samples, chord_tolerance, purpose, stride, offset, Some(&mut keys), None, captured,
    )?;
    profile::end(armed_here, chord_tolerance, mesh.indices.len() / 3);
    Ok((mesh, keys))
}

/// As [`tessellate_brep_watertight_face_stride`], but the caller supplies edge
/// samples already computed (and serialized) by [`sample_edges_encoded`]. The
/// worker-pool split uses this so `sample_all_edges` runs ONCE (in the prepare
/// step) instead of redundantly in every face-range worker. The samples are
/// deterministic, so meshing against a shared copy is identical to recomputing
/// them locally.
pub fn tessellate_brep_watertight_face_stride_with_samples(
    solid: &BrepSolid,
    chord_tolerance: f64,
    stride: usize,
    offset: usize,
    encoded_samples: &[f64],
) -> Result<Mesh, String> {
    if !(chord_tolerance > 0.0) || !chord_tolerance.is_finite() {
        return Err("tessellate_brep_watertight: chord tolerance must be positive".into());
    }
    let armed_here = arm_for_face_lines();
    let samples = decode_edge_samples(encoded_samples)?;
    let mesh = tessellate_faces_stride(solid, &samples, chord_tolerance, MeshPurpose::Question, stride, offset)?;
    profile::end(armed_here, chord_tolerance, mesh.indices.len() / 3);
    Ok(mesh)
}

/// A `(face_id, &FaceRecord)` that can cross rayon worker threads.
///
/// SAFETY: `FaceRecord` is `!Sync` only because its owned `NurbsSurface`
/// memoizes derived data (analytic carrier, seam closure, projection grid) in
/// `Cell`/`OnceCell` acceleration caches. Those caches live INSIDE each face's
/// own surface (surfaces are stored inline per face, never shared or `Rc`'d),
/// and `tessellate_faces_stride` hands each face to exactly one rayon task, so
/// no cache is ever read or written by two threads at once. The only other
/// shared input is the edge-sample map, which is immutable and free of interior
/// mutability. Under those invariants sharing `&FaceRecord` across threads is
/// sound; if faces ever come to share a surface, revisit this.
#[cfg(feature = "parallel")]
pub(super) struct SyncFace<'a>(u32, &'a FaceRecord);
#[cfg(feature = "parallel")]
unsafe impl Sync for SyncFace<'_> {}

/// Mesh the faces of the stride/offset class against a shared edge-sample map.
///
/// Each face is meshed into its OWN fragment and the fragments are concatenated
/// in face order — bit-identical to folding them one after another into a
/// single mesh (a face's triangle indices are relative to its fragment's own
/// vertex base, which the concat re-bases exactly as the sequential fold did).
/// Because the fragments are independent, the map is a rayon `par_iter` under
/// the `parallel` feature (shared-memory in-process threading), and an ordinary
/// serial map otherwise — the DEFAULT build is unchanged.
pub(super) fn tessellate_faces_stride(
    solid: &BrepSolid,
    samples: &HashMap<u64, EdgeSamples>,
    chord_tolerance: f64,
    purpose: MeshPurpose,
    stride: usize,
    offset: usize,
) -> Result<Mesh, String> {
    tessellate_faces_stride_keyed(solid, samples, chord_tolerance, purpose, stride, offset, None)
}

/// [`tessellate_faces_stride`], filling `keys` (when asked) with each meshed
/// face's content key in meshing order.
pub(super) fn tessellate_faces_stride_keyed(
    solid: &BrepSolid,
    samples: &HashMap<u64, EdgeSamples>,
    chord_tolerance: f64,
    purpose: MeshPurpose,
    stride: usize,
    offset: usize,
    keys: Option<&mut Vec<[u64; 2]>>,
) -> Result<Mesh, String> {
    tessellate_faces_stride_with_chords(solid, samples, chord_tolerance, purpose, stride, offset, keys, None, None)
}

pub(super) fn tessellate_faces_stride_with_chords(
    solid: &BrepSolid,
    samples: &HashMap<u64, EdgeSamples>,
    chord_tolerance: f64,
    purpose: MeshPurpose,
    stride: usize,
    offset: usize,
    keys: Option<&mut Vec<[u64; 2]>>,
    display_chords: Option<&[Option<&super::display_cylinder::DisplayFaceBudget>]>,
    captured: Option<&mut CapturedUvs>,
) -> Result<Mesh, String> {
    tessellate_faces_stride_with_parts(
        solid, samples, chord_tolerance, purpose, stride, offset, keys, display_chords, captured, None,
    ).map(|(mesh, _)| mesh)
}

/// Raw face fragments belong to one display payload before body-wide finishing.
/// A retained face is reusable only with its ordinary budget and edge samples.
pub(super) enum DisplayFaceParts<'a> {
    Keep(&'a mut Vec<Mesh>),
    Reuse {
        ordinary: &'a [Mesh],
        remesh: &'a [bool],
        finished: &'a Mesh,
    },
}

/// Returns the assembled mesh and whether it includes the ordinary finishing.
pub(super) fn tessellate_faces_stride_with_parts(
    solid: &BrepSolid,
    samples: &HashMap<u64, EdgeSamples>,
    chord_tolerance: f64,
    purpose: MeshPurpose,
    stride: usize,
    offset: usize,
    keys: Option<&mut Vec<[u64; 2]>>,
    display_chords: Option<&[Option<&super::display_cylinder::DisplayFaceBudget>]>,
    captured: Option<&mut CapturedUvs>,
    parts: Option<DisplayFaceParts<'_>>,
) -> Result<(Mesh, bool), String> {
    let stride = stride.max(1);
    let offset = offset % stride;
    debug_assert!(parts.is_none() || (stride == 1 && captured.is_none()));
    let mut work: Vec<(u32, &FaceRecord)> = Vec::new();
    let mut sequential_face_id = 0u32;
    for shell in &solid.shells {
        for face in &shell.faces {
            if (sequential_face_id as usize) % stride == offset {
                work.push((sequential_face_id, face));
            }
            sequential_face_id += 1;
        }
    }
    // `BREP_PROFILE_TESS_FACES`: arm the counters when nothing outer did (the
    // soundness scan enters here, not through the orient entry) and print one
    // `tess.face` line per face; the whole call's `tess.profile` line follows
    // at the end when this call armed them. Nothing here touches the mesh.
    let armed_here = arm_for_face_lines();
    let face_lines = face_lines_enabled();
    tess_profile(|p| p.faces += work.len() as u64);
    let mesh_fresh = |face_id: u32, face: &FaceRecord, uv: Option<&mut Vec<[f64; 2]>>| -> Result<Mesh, String> {
        let mut fragment = Mesh::default();
        let budget = display_chords.and_then(|chords| chords[face_id as usize]);
        let build = |fragment: &mut Mesh| match budget {
            Some(DisplayFaceBudget::Cylinder { chord, ruled_band: true }) => {
                tessellate_partial_cylinder_display(face, samples, *chord, purpose, face_id, fragment)
            }
            Some(DisplayFaceBudget::Cylinder { chord, ruled_band: false }) => {
                tessellate_face_watertight(face, samples, *chord, purpose, face_id, fragment, uv)
            }
            Some(DisplayFaceBudget::Sector(directions)) => {
                if tessellate_sector_rectangle(face, samples, chord_tolerance, face_id, fragment, directions)? {
                    Ok(())
                } else {
                    tessellate_face_watertight(face, samples, chord_tolerance, purpose, face_id, fragment, uv)
                }
            }
            Some(DisplayFaceBudget::Spline(cap)) => {
                let _azimuth = super::triangulate::AzimuthCapScope::set(*cap);
                tessellate_face_watertight(face, samples, chord_tolerance, purpose, face_id, fragment, uv)
            }
            None => tessellate_face_watertight(face, samples, chord_tolerance, purpose, face_id, fragment, uv),
        };
        if face_lines {
            let before = snapshot();
            let started = web_time::Instant::now();
            tess_profile(|p| p.route = 0);
            build(&mut fragment)?;
            report_face(
                face_id,
                face,
                fragment.indices.len() / 3,
                started.elapsed().as_secs_f64() * 1_000.0,
                before,
            );
            return Ok(fragment);
        }
        build(&mut fragment)?;
        Ok(fragment)
    };
    let export_angle = export_angle();
    let memo = export_angle.is_none()
        && display_chords.is_none()
        && super::face_memo::enabled()
        && super::torus_band::mode() != crate::env_read::Mode::Check
        && super::sphere_certificate::mode() != crate::env_read::Mode::Check
        && super::trimmed_torus::mode() != crate::env_read::Mode::Check
        && super::rational_trim::mode() != crate::env_read::Mode::Check
        && super::skew_cone_trim::mode() != crate::env_read::Mode::Check
        && super::rectangle::sparse_rectangle_mode() != crate::env_read::Mode::Check;
    let metric_check = super::sphere_atlas::metric_interior_mode() == crate::env_read::Mode::Check
        && super::sphere_certificate::mode() == crate::env_read::Mode::On;
    // The faces' content keys, computed once here when the memo or the caller
    // wants them (the key is a hash of the face and its samples, cheap next to
    // a mesh).
    let face_keys: Option<Vec<[u64; 2]>> = (memo || keys.is_some())
        .then(|| work.iter().map(|&(_, face)| super::face_memo::key(face, samples, chord_tolerance, purpose)).collect());
    if let Some(keys) = keys {
        *keys = face_keys.clone().unwrap_or_default();
    }
    let scan_mesh = super::scan_mesh::active();
    let spline_force = super::scan_mesh::spline_force();
    let apex_force = super::scan_mesh::apex_force();
    let uv_slots = captured.as_ref().map(|_| {
        (0..work.len()).map(|_| std::sync::Mutex::new(None)).collect::<Vec<_>>()
    });
    let reused = match &parts {
        Some(DisplayFaceParts::Reuse { ordinary, remesh, .. }) => Some((*ordinary, *remesh)),
        _ => None,
    };
    let cylinder_context = if reused.is_some()
        && !scan_mesh && spline_force.is_none() && apex_force.is_none()
        && export_angle.is_none()
        && super::face_memo::enabled()
    {
        super::display_cylinder_memo::context(tess_profile_enabled() || face_lines)
    } else {
        None
    };
    let mesh_one = |index: usize, face_id: u32, face: &FaceRecord| -> Result<Cow<'_, Mesh>, String> {
        if let Some((ordinary, remesh)) = reused {
            let face_index = face_id as usize;
            if !remesh[face_index] {
                return Ok(Cow::Borrowed(&ordinary[face_index]));
            }
        }
        let _angle = export_angle.map(|angle| ExportAngleScope::set(Some(angle)));
        let _scan_mesh = super::scan_mesh::ScanMeshScope::set(scan_mesh);
        let _spline_force = super::scan_mesh::SplineForceScope::set(spline_force);
        let _apex_force = super::scan_mesh::ApexForceScope::set(apex_force);
        let budget = display_chords.and_then(|chords| chords[face_id as usize]);
        if let (Some((context, mode)), Some(DisplayFaceBudget::Cylinder { chord, ruled_band: true })) =
            (cylinder_context, budget)
        {
            if let Some(key) = super::display_cylinder_memo::key(context, face, samples, *chord, purpose) {
                return super::display_cylinder_memo::read_face(key, mode, face_id, face.id, || {
                    mesh_fresh(face_id, face, None)
                }).map(Cow::Owned);
            }
        }
        // The content memo (`face_memo.rs`): a face meshed before under the
        // same carrier, trims, shared samples and chord is served its stored
        // fragment, restamped. A miss meshes as before and stores the result.
        let mut uv = (uv_slots.is_some() && wants_uv(face)).then(Vec::new);
        let key = if memo
            && uv.is_none()
            && !(metric_check && crate::SphereAtlas::of_surface(&face.surface).is_some())
        {
            face_keys.as_ref().map(|keys| keys[index])
        } else {
            None
        };
        if let Some(key) = key {
            if face_lines { super::face_memo::trace_key(face_id, face, samples, chord_tolerance, key); }
            if let Some(fragment) = super::face_memo::lookup(key, face_id) {
                if face_lines {
                    eprintln!(
                        "tess.face face={face_id} id={} memo=hit tris={}",
                        face.id,
                        fragment.indices.len() / 3
                    );
                }
                return Ok(Cow::Owned(fragment));
            }
        }
        let fragment = mesh_fresh(face_id, face, uv.as_mut())?;
        if let (Some(slots), Some(uv)) = (&uv_slots, uv) {
            if !uv.is_empty() && uv.len() == fragment.positions.len() / 3 {
                *slots[index].lock().expect("face UV slot") = Some(uv);
            }
        }
        if let Some(key) = key {
            super::face_memo::store(key, &fragment);
        }
        Ok(Cow::Owned(fragment))
    };
    #[cfg(feature = "parallel")]
    let fragments = {
        use rayon::prelude::*;
        let sync_work: Vec<SyncFace> = work.iter().map(|&(id, face)| SyncFace(id, face)).collect();
        // The caller's legacy-rerun forcing reaches each face's job (exactly, set and restored).
        let carried = brep_geometry::env_read::Carried::here();
        sync_work
            .par_iter()
            .enumerate()
            .map(|(index, face)| carried.run(|| mesh_one(index, face.0, face.1)))
            .collect::<Result<Vec<_>, _>>()?
    };
    #[cfg(not(feature = "parallel"))]
    let fragments = work
        .iter()
        .enumerate()
        .map(|(index, &(id, face))| mesh_one(index, id, face))
        .collect::<Result<Vec<_>, _>>()?;
    if export_angle.is_some()
        && fragments.iter().map(|mesh| mesh.indices.len() / 3).sum::<usize>()
            > super::orient::MAX_EXPORT_MESH_TRIANGLES
    {
        return Err(super::orient::EXPORT_MESH_LIMIT_ERROR.into());
    }
    if let (Some(captured), Some(slots)) = (captured, uv_slots) {
        let mut first_vertex = 0;
        for (((face_id, _), slot), fragment) in work.into_iter().zip(slots).zip(&fragments) {
            if let Some(values) = slot.into_inner().expect("face UV slot") {
                captured.insert(face_id, FaceUvs { first_vertex, values });
            }
            first_vertex += fragment.positions.len() / 3;
        }
    }
    let (mesh, already_finished) = match parts {
        // Finishing depends on the complete raw mesh and the unchanged solid.
        // Identical fragments in face order produce the same finished buffers.
        Some(DisplayFaceParts::Reuse { ordinary, finished, .. })
            if fragments.len() == ordinary.len()
                && fragments.iter().zip(ordinary).all(|(candidate, base)| match candidate {
                    Cow::Borrowed(_) => true,
                    Cow::Owned(candidate) => super::display_cylinder_memo::same_fragment_bits(candidate, base),
                }) => (finished.clone(), true),
        Some(DisplayFaceParts::Keep(ordinary)) => {
            let mut mesh = Mesh::default();
            ordinary.reserve(fragments.len());
            for fragment in fragments {
                append_fragment(&mut mesh, &fragment);
                ordinary.push(fragment.into_owned());
            }
            (mesh, false)
        }
        _ => {
            let mut mesh = Mesh::default();
            for fragment in fragments {
                append_fragment(&mut mesh, &fragment);
            }
            (mesh, false)
        }
    };
    if tess_profile_enabled() {
        let (hits, misses, entries, triangles) = super::face_memo::take_counts();
        profile_line!("tess.memo enabled={memo} hits={hits} misses={misses} entries={entries} stored_tris={triangles}");
    }
    if armed_here.is_some() {
        profile::end(armed_here, chord_tolerance, mesh.indices.len() / 3);
    }
    Ok((mesh, already_finished))
}

fn append_fragment(mesh: &mut Mesh, fragment: &Mesh) {
    let base = (mesh.positions.len() / 3) as u32;
    mesh.positions.extend_from_slice(&fragment.positions);
    mesh.normals.extend_from_slice(&fragment.normals);
    mesh.indices.extend(fragment.indices.iter().map(|index| index + base));
    mesh.face_ids.extend_from_slice(&fragment.face_ids);
}

/// Display edge polylines for native in-process consumers (brep-render): every
/// NON-degenerate edge's chord-tolerance samples as `(edge_id, points)`, sorted
/// by edge id so the output is deterministic (the sample map is a HashMap).
/// The samples are the same shared samples the watertight tessellation uses, so
/// the displayed edges lie exactly on the mesh's face boundaries.
pub fn sample_edge_polylines(
    solid: &BrepSolid,
    chord_tolerance: f64,
) -> Result<Vec<(u64, Vec<Vec3>)>, String> {
    if !(chord_tolerance > 0.0) || !chord_tolerance.is_finite() {
        return Err("tessellate_brep_watertight: chord tolerance must be positive".into());
    }
    let samples = sample_all_edges(solid, chord_tolerance)?;
    Ok(edge_polylines(solid, samples))
}

pub(super) fn edge_polylines(solid: &BrepSolid, samples: HashMap<u64, EdgeSamples>) -> Vec<(u64, Vec<Vec3>)> {
    let degenerate: std::collections::HashSet<u64> = solid
        .edges
        .iter()
        .filter(|edge| edge.degenerate)
        .map(|edge| edge.id)
        .collect();
    let mut out: Vec<(u64, Vec<Vec3>)> = samples
        .into_iter()
        .filter(|(id, samples)| !degenerate.contains(id) && samples.positions.len() >= 2)
        .map(|(id, samples)| (id, samples.positions))
        .collect();
    out.sort_by_key(|(id, _)| *id);
    out
}

/// Compute every edge's shared samples and serialize them into a flat f64
/// buffer for transfer to face-range workers. Layout:
/// `[edge_count, (edge_id, sample_count, frac_0..n, x_0,y_0,z_0, ...), ...]`
/// (`fractions.len() == positions.len()`, so one count per edge). Edge ids ride
/// as f64 exactly as the solid codec already carries them.
pub fn sample_edges_encoded(solid: &BrepSolid, chord_tolerance: f64) -> Result<Vec<f64>, String> {
    if !(chord_tolerance > 0.0) || !chord_tolerance.is_finite() {
        return Err("tessellate_brep_watertight: chord tolerance must be positive".into());
    }
    let armed_here = arm_for_face_lines();
    let started = profile_started();
    let samples = sample_all_edges(solid, chord_tolerance)?;
    tess_profile(|p| p.edge_sampling_ms += elapsed_ms(started));
    let encoded = encode_edge_samples(&samples);
    profile::end(armed_here, chord_tolerance, 0);
    Ok(encoded)
}

pub(super) fn encode_edge_samples(samples: &HashMap<u64, EdgeSamples>) -> Vec<f64> {
    let _timer = stage_timer(Stage::Encode);
    let mut out = Vec::new();
    out.push(samples.len() as f64);
    for (edge_id, edge) in samples {
        out.push(*edge_id as f64);
        out.push(edge.fractions.len() as f64);
        out.push(edge.worst_sag);
        out.extend_from_slice(&edge.fractions);
        for position in &edge.positions {
            out.push(position.x);
            out.push(position.y);
            out.push(position.z);
        }
    }
    out
}

pub(super) fn decode_edge_samples(data: &[f64]) -> Result<HashMap<u64, EdgeSamples>, String> {
    let _timer = stage_timer(Stage::Decode);
    let mut cursor = 0usize;
    let mut take = |count: usize| -> Result<&[f64], String> {
        let end = cursor
            .checked_add(count)
            .filter(|end| *end <= data.len())
            .ok_or("watertight tessellation: truncated edge-sample buffer")?;
        let slice = &data[cursor..end];
        cursor = end;
        Ok(slice)
    };
    let edge_count = take(1)?[0] as usize;
    let mut samples = HashMap::with_capacity(edge_count);
    for _ in 0..edge_count {
        let header = take(3)?;
        let edge_id = header[0] as u64;
        let sample_count = header[1] as usize;
        let worst_sag = header[2];
        let fractions = take(sample_count)?.to_vec();
        let position_values = take(sample_count * 3)?;
        let positions = position_values
            .chunks_exact(3)
            .map(|chunk| Vec3::new(chunk[0], chunk[1], chunk[2]))
            .collect();
        samples.insert(
            edge_id,
            EdgeSamples {
                fractions,
                positions,
                worst_sag,
                // Not in the buffer: only a picture asks it, and this is a question's.
                one_vertex: false,
            },
        );
    }
    Ok(samples)
}
