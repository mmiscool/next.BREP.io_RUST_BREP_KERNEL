//! TF — Transform Face.
//!
//! Carries the selected faces of a single solid by ONE RIGID MOTION — a rotation
//! about a stated pivot followed by a translation — preserving each carrier's
//! shape, and re-intersects the neighbours the motion moves the selection
//! relative to. The motion is the `transform` parameter the transform gizmo
//! edits: dragging an axis or the centre handle writes `position`, dragging a
//! ring writes `rotationEuler`.
//!
//! # The motion
//!
//! `p ↦ pivot + position + R·(p − pivot)`, with `R` the intrinsic XYZ Euler
//! rotation of `rotationEuler` (degrees) — exactly
//! [`common::compose_trs_matrix`]`(position, rotationEuler, [1,1,1], pivot)`, the
//! one feature-transform convention the Transform feature, the assembly pose and
//! the gizmo already speak. The gizmo is drawn at `pivot + position`, which is
//! where the pivot point lands, so a ring drag turns the faces about the handle
//! the user is holding.
//!
//! `scale` has no meaning for a face edit — a scaled carrier is a different
//! surface, not a moved one. The schema's `default_value` omits it, which hides
//! it in the form and in the tool schema, and a document that carries a
//! non-unit scale anyway is refused BY NAME rather than silently ignored.
//!
//! # A rotation is not a mode of a translation — and this feature does not pretend it is
//!
//! [`crate::move_faces`] moves a carrier's POSITION and leaves its normal alone;
//! [`crate::rotate_faces`] moves the normal too, so the neighbour pairs are
//! re-intersected differently and the invariants that let a corner ride rigidly
//! are different invariants (a cone about its own axis is invariant under a
//! rotation and not under a translation). The two primitives stay two roads, and
//! this feature is a DISPATCHER over them, not a third solver:
//!
//! * a pure TRANSLATION (`rotationEuler` is the identity) goes to `move_faces`
//!   with `position` — Move Face's road, unchanged;
//! * a pure ROTATION (`position` is zero) goes to `rotate_faces` about the axis
//!   LINE through `pivot` along the rotation's own axis, by its own angle —
//!   Rotate Face's road, unchanged. `R` is converted to that axis and angle from
//!   the same matrix the compose builds, so the stored Euler angles and the
//!   kernel's Rodrigues rotation are one rotation;
//! * a COMBINED motion goes through the rotation solver with the translation
//!   composed into its affine before any corner is solved. The carrier normals
//!   turn and their positions move together, and every edge inversion, winding
//!   and soundness check sees the final geometry. A rotation-only intermediate
//!   can invert a wall that the final translation extends safely; it is not a
//!   shape the user requested and must not block the edit.
//!
//! The rigid regime requires the fixed carrier to be invariant under both
//! parts: an in-plane spin does not leave a plane invariant when followed by a
//! normal translation, and a cone cannot ride an axial translation. Cylinders
//! still admit an axial slide. Other pairs use the existing re-intersection
//! and re-trimming machinery against the final moved planes and ruled frames.
//!
//! # The pivot
//!
//! `pivot` is a stored vec3. When it is null the pivot is the SELECTION'S CENTRE,
//! computed by [`selection_centre`] from the feature's INPUT solid: the centre of
//! the axis-aligned bounds of every vertex on the selected faces' boundaries and
//! of each boundary edge sampled at [`CENTRE_SAMPLES`] equal steps across its
//! active parameter range (a face with no edge at all — a closed sphere —
//! contributes its surface control points). Exact for straight-edged faces.
//! Every run with a null `pivot` reports that value on its result
//! ([`DEFAULT_PIVOT_KEY`]), and the app stores it into `pivot` when the run
//! lands, so the rotation centre is a number in the document: re-running the history, dragging
//! the gizmo, or editing a feature upstream never moves it. A null pivot in a
//! hand-written document is resolved the same way on every run, from the same
//! input, so it cannot drift either.
//!
//! # Reference resolution and behaviour mapping
//!
//! `faces` is a `reference_selection` of FACE names — the declaration Push Face
//! and Delete Face use. A miss is an `unresolved` entry, never a panic. Every
//! `transform` component and every `pivot` component may be a number or an
//! expression.
//!
//! SOFT no-op (an empty result, no error) for an empty selection, names that all
//! fail to resolve (reported as lost picks), and the IDENTITY motion — a
//! half-filled dialog must not shout. Faces of several bodies are refused by
//! name. A kernel `Err` → `ctx.fail` (halt): the
//! refusal names the offending entity, and neither primitive mutates its input,
//! so the source solid is untouched.
//!
//! # Name preservation and the exit
//!
//! Both roads are pure geometry edits: no face, edge or vertex is created or
//! destroyed, so every id and name survives. Names are COLLECTED, never
//! re-stamped, and the result reuses the TARGET solid's name. The result goes
//! through [`crate::accept_sound`] once, at the exit, as Move Face and Rotate
//! Face each did.
//!
//! The acceptance is the one step that can change topology, and only on a
//! BREAKOUT — a motion that carries the selection clean out of the faces it
//! opened through, which both primitives build as a body passing through
//! itself. Its crossing repair then splits the pair along their carriers' exact
//! section, drops what ended up on the wrong side and RE-TRIMS the neighbour
//! that is left holding an unanswered boundary, so edges and vertices move
//! while every FACE name still survives. It says so in the result's `notes`
//! rather than changing the answer silently.

use crate::face_refusal_slugs::{PIVOT_GEOMETRY, RIGID_SCALE};
use std::collections::HashSet;

use crate::feature_pipeline::features::common;
use crate::feature_pipeline::{FeatureContext, FeatureRefusal, FeatureResult, SceneMap};
use crate::{move_faces_unchecked, rotate_faces_unchecked, BrepSolid, KernelRefusal, KernelStage, Vec3};

/// Stations per boundary edge in [`selection_centre`]. A power of two, so a
/// rational circle split into quarter spans is sampled at its span ends — the
/// points where an axis-aligned circle reaches its bounds.
/// [`FeatureResult::refused_step`] of a Transform Face whose ROTATION refused
/// (a turn alone, or a combined rigid motion through the rotation solver).
pub const REFUSED_STEP_ROTATION: &str = "rotation";
/// … whose pure TRANSLATION refused.
pub const REFUSED_STEP_TRANSLATION: &str = "translation";

pub const CENTRE_SAMPLES: usize = 64;

pub fn execute(ctx: &FeatureContext) -> FeatureResult {
    let mut result = match build(ctx) {
        Ok(result) => result,
        Err(error) => ctx.fail(error),
    };
    if let Some(report) = default_pivot_report(ctx) {
        result.persistent_data = Some(report);
    }
    result
}

/// The key of the [`FeatureResult::persistent_data`] a Transform Face with a
/// NULL `pivot` reports: `{"defaultPivot": {"pivot": [x, y, z], "faces": [...]}}`,
/// the selection's centre over this run's input and the `faces` it was
/// computed for. The app stores that value into `pivot` when the run lands
/// (and only while `faces` still match), so the default reaches the document
/// from the run that already resolved it — never from a second history replay
/// on the app's own thread, which has no warm history cache and froze the UI
/// for as long as a cold rebuild of the whole prefix. Reported on success AND
/// on refusal: a refused motion still has a pivot for its gizmo.
pub const DEFAULT_PIVOT_KEY: &str = "defaultPivot";

fn default_pivot_report(ctx: &FeatureContext) -> Option<serde_json::Value> {
    if !matches!(ctx.param("pivot"), None | Some(serde_json::Value::Null)) {
        return None;
    }
    let names = common::reference_name_array(ctx.param("faces"));
    if names.is_empty() {
        return None;
    }
    let (handle, face_ids) = resolve_selection(ctx.scene, &names, &mut Vec::new())?;
    let centre =
        crate::with_registered_solid_str(handle, |solid| Ok(selection_centre(solid, &face_ids)))
            .ok()??;
    Some(serde_json::json!({
        DEFAULT_PIVOT_KEY: { "pivot": [centre.x, centre.y, centre.z], "faces": names },
    }))
}

/// The selection resolved against a scene: the one target solid's handle and
/// the deduplicated face ids on it, or `None` for the soft no-ops (nothing
/// resolved, or faces on more than one solid). Misses land in `unresolved`.
fn resolve_selection(
    scene: &SceneMap,
    names: &[String],
    unresolved: &mut Vec<String>,
) -> Option<(u32, Vec<u64>)> {
    let mut resolved: Vec<(u32, u64)> = Vec::new();
    for name in names {
        match scene.resolve_face(name) {
            Some(face_ref) => resolved.push((face_ref.handle, face_ref.face_id)),
            None => unresolved.push(name.clone()),
        }
    }
    let &(target, _) = resolved.first()?;
    if resolved.iter().any(|(handle, _)| *handle != target) {
        return None;
    }
    let mut seen: HashSet<u64> = HashSet::new();
    let face_ids = resolved
        .iter()
        .map(|(_, face_id)| *face_id)
        .filter(|face_id| seen.insert(*face_id))
        .collect();
    Some((target, face_ids))
}

/// The centre of the selection's boundary bounds — the default pivot. See the
/// module doc for exactly what is bounded. `None` only when the faces carry no
/// geometry at all.
pub fn selection_centre(solid: &BrepSolid, face_ids: &[u64]) -> Option<Vec3> {
    let selected: HashSet<u64> = face_ids.iter().copied().collect();
    let mut low = [f64::INFINITY; 3];
    let mut high = [f64::NEG_INFINITY; 3];
    let mut include = |point: Vec3| {
        let point = [point.x, point.y, point.z];
        if point.iter().all(|c| c.is_finite()) {
            for axis in 0..3 {
                low[axis] = low[axis].min(point[axis]);
                high[axis] = high[axis].max(point[axis]);
            }
        }
    };
    let mut edge_ids: HashSet<u64> = HashSet::new();
    let mut edgeless = Vec::new();
    for face in solid.shells.iter().flat_map(|shell| &shell.faces) {
        if !selected.contains(&face.id) {
            continue;
        }
        let before = edge_ids.len();
        for coedge in face.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
            edge_ids.insert(coedge.edge_id);
        }
        if edge_ids.len() == before && face.loops.iter().all(|l| l.coedges.is_empty()) {
            edgeless.push(face);
        }
    }
    let vertex_ids: HashSet<u64> = solid
        .edges
        .iter()
        .filter(|edge| edge_ids.contains(&edge.id))
        .flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id])
        .collect();
    for vertex in &solid.vertices {
        if vertex_ids.contains(&vertex.id) {
            include(vertex.point);
        }
    }
    for edge in solid.edges.iter().filter(|edge| edge_ids.contains(&edge.id)) {
        if edge.degenerate {
            continue;
        }
        for station in 0..=CENTRE_SAMPLES {
            let t = edge.t0 + (edge.t1 - edge.t0) * station as f64 / CENTRE_SAMPLES as f64;
            if let Ok(point) = edge.curve.evaluate(t) {
                include(point);
            }
        }
    }
    for face in edgeless {
        for control in face.surface.control_points.iter().flatten() {
            if let Ok(point) = control.point() {
                include(point);
            }
        }
    }
    if !low[0].is_finite() {
        return None;
    }
    Some(Vec3::new(
        0.5 * (low[0] + high[0]),
        0.5 * (low[1] + high[1]),
        0.5 * (low[2] + high[2]),
    ))
}

/// The pivot a Transform Face whose `faces` are `names` gets by default, read
/// off the scene the results BEFORE it build — the value the app stores into
/// `pivot` when the selection is committed, and the value `build` falls back to
/// for a null `pivot`, because both go through `resolve_selection` and
/// `selection_centre`. `None` when the selection does not resolve to faces on
/// one solid.
pub fn face_transform_pivot(prefix: &[FeatureResult], names: &[String]) -> Option<[f64; 3]> {
    let mut scene = SceneMap::default();
    for result in prefix {
        scene.apply(result);
    }
    let (handle, face_ids) = resolve_selection(&scene, names, &mut Vec::new())?;
    let centre =
        crate::with_registered_solid_str(handle, |solid| Ok(selection_centre(solid, &face_ids)))
            .ok()??;
    Some([centre.x, centre.y, centre.z])
}

/// The point a PICKED entity puts the pivot on — what the dialog's pivot pick
/// stores, resolved against the scene the feature runs against (`prefix`, the
/// results before it), so the stored number is the entity as the user saw it:
///
/// - a vertex (`{solid}@x,y,z`, world coordinates) → that vertex, exactly;
/// - a straight edge → its midpoint, a point ON the line a rotation about that
///   edge needs; a circular edge → its centre; any other edge → the point at
///   the middle of its parameter range;
/// - a sphere face → its centre; an axis-bearing face (cylinder, cone, torus,
///   revolution) → the point of its axis level with the face's `selection_centre`;
///   any other face → that centre, the value a face SELECTION defaults to;
/// - a datum frame → its origin.
///
/// `Err` names what failed: an empty name, a name not in that scene, or an
/// entity whose geometry does not evaluate. Nothing is guessed.
pub fn reference_point(prefix: &[FeatureResult], name: &str) -> Result<[f64; 3], String> {
    use crate::feature_pipeline::pmi::resolve::resolve_reference;
    use crate::{resolve_edge_selection, resolve_face_selection, SelectionGeometry};
    let name = name.trim();
    if name.is_empty() {
        return Err("nothing was picked".into());
    }
    let mut scene = SceneMap::default();
    for result in prefix {
        scene.apply(result);
    }
    let point = if let Some(face) = scene.resolve_face(name) {
        crate::with_registered_solid_str(face.handle, |solid| {
            let centre = selection_centre(solid, &[face.face_id])
                .ok_or_else(|| format!("face '{name}' has no geometry to place a point on"))?;
            Ok(match resolve_face_selection(solid, face.face_id) {
                Ok(SelectionGeometry::Sphere { center, .. }) => center,
                Ok(SelectionGeometry::Axis { origin, direction, .. }) => {
                    origin.add(direction.scale(centre.sub(origin).dot(direction)))
                }
                _ => centre,
            })
        })?
    } else if let Some(edge) = scene.resolve_edge(name) {
        crate::with_registered_solid_str(edge.handle, |solid| {
            let record = solid
                .edges
                .iter()
                .find(|record| record.id == edge.edge_id)
                .ok_or_else(|| format!("edge '{name}' has no record"))?;
            let at = |t: f64| record.curve.evaluate(t).map_err(|error| format!("edge '{name}': {error}"));
            let (start, middle, end) = (at(record.t0)?, at(0.5 * (record.t0 + record.t1))?, at(record.t1)?);
            // The analytic classifier's tolerances grow with the distance from
            // the world origin; the point it names is taken only when the
            // edge's own middle agrees with it to a fraction of the edge's own
            // size, and otherwise the middle of the edge is the answer.
            let size = start.sub(middle).length().max(end.sub(middle).length());
            let reach = [start, middle, end].iter().map(|p| p.x.abs().max(p.y.abs()).max(p.z.abs())).fold(0.0, f64::max);
            let agrees = |distance: f64| distance <= 1e-9 * size + 64.0 * f64::EPSILON * reach;
            Ok(match resolve_edge_selection(solid, edge.edge_id) {
                Ok(SelectionGeometry::Line { origin, .. })
                    if agrees(middle.sub(start.add(end).scale(0.5)).length()) =>
                {
                    origin
                }
                Ok(SelectionGeometry::Circle { center, radius, .. })
                    if [start, middle, end].iter().all(|p| agrees((p.sub(center).length() - radius).abs())) =>
                {
                    center
                }
                _ => middle,
            })
        })?
    } else {
        match resolve_reference(&scene, name)? {
            SelectionGeometry::Point { position } => position,
            SelectionGeometry::Plane { origin, .. } => origin,
            SelectionGeometry::Sphere { center, .. } | SelectionGeometry::Circle { center, .. } => center,
            SelectionGeometry::Line { origin, .. } | SelectionGeometry::Axis { origin, .. } => origin,
        }
    };
    let point = [point.x, point.y, point.z];
    if point.iter().any(|c| !c.is_finite()) {
        return Err(format!("'{name}' did not evaluate to a finite point"));
    }
    Ok(point)
}

/// The rotation part of the motion as the axis and angle `rotate_faces` takes:
/// `R` is built by the shared compose (so the Euler convention is single-sourced)
/// and converted through its quaternion, choosing the numerically largest
/// component first so a half turn keeps its axis. `None` for the identity.
pub fn rotation_axis_angle(rotation_deg: [f64; 3]) -> Option<(Vec3, f64)> {
    if rotation_deg == [0.0; 3] {
        return None;
    }
    let radians = rotation_deg.map(f64::to_radians);
    let m = common::compose_trs_matrix([0.0; 3], radians, [1.0; 3], [0.0; 3]);
    let at = |row: usize, col: usize| m[row * 4 + col];
    let (m00, m11, m22) = (at(0, 0), at(1, 1), at(2, 2));
    let trace = m00 + m11 + m22;
    // [x, y, z, w]
    let q = if trace >= m00 && trace >= m11 && trace >= m22 {
        let w = 0.5 * (1.0 + trace).max(0.0).sqrt();
        let k = 0.25 / w;
        [(at(2, 1) - at(1, 2)) * k, (at(0, 2) - at(2, 0)) * k, (at(1, 0) - at(0, 1)) * k, w]
    } else if m00 >= m11 && m00 >= m22 {
        let x = 0.5 * (1.0 + m00 - m11 - m22).max(0.0).sqrt();
        let k = 0.25 / x;
        [x, (at(0, 1) + at(1, 0)) * k, (at(0, 2) + at(2, 0)) * k, (at(2, 1) - at(1, 2)) * k]
    } else if m11 >= m22 {
        let y = 0.5 * (1.0 - m00 + m11 - m22).max(0.0).sqrt();
        let k = 0.25 / y;
        [(at(0, 1) + at(1, 0)) * k, y, (at(1, 2) + at(2, 1)) * k, (at(0, 2) - at(2, 0)) * k]
    } else {
        let z = 0.5 * (1.0 - m00 - m11 + m22).max(0.0).sqrt();
        let k = 0.25 / z;
        [(at(0, 2) + at(2, 0)) * k, (at(1, 2) + at(2, 1)) * k, z, (at(1, 0) - at(0, 1)) * k]
    };
    // One sign for the quaternion, so the angle lands in [0, π].
    let sign = if q[3] < 0.0 { -1.0 } else { 1.0 };
    let axis = Vec3::new(q[0] * sign, q[1] * sign, q[2] * sign);
    let half_sine = axis.length();
    let angle = 2.0 * half_sine.atan2(q[3] * sign);
    if angle <= 1e-12 {
        return None;
    }
    Some((axis.scale(1.0 / half_sine), angle))
}

/// A `transform` component, read through the shared vec3 reader under its
/// dotted name so an expression error names `transform.position` and not a bare
/// key.
fn transform_vec3(ctx: &FeatureContext, key: &str, default: [f64; 3]) -> Result<[f64; 3], String> {
    common::vec3_from_value(
        ctx.env,
        ctx.param("transform").and_then(|transform| transform.get(key)),
        &format!("transform.{key}"),
        default,
    )
}

fn build(ctx: &FeatureContext) -> Result<FeatureResult, FeatureRefusal> {
    let mut result = FeatureResult::empty(ctx.id.clone(), ctx.feature_type.clone());

    let names = common::reference_name_array(ctx.param("faces"));
    if names.is_empty() {
        return Ok(result); // Soft no-op — nothing selected.
    }
    let Some((target_handle, face_ids)) =
        resolve_selection(ctx.scene, &names, &mut result.unresolved)
    else {
        if result.unresolved.len() < names.len() {
            // Some faces did resolve, so they lie on several bodies. One
            // motion turns about ONE pivot, which no body of several owns.
            return Err("Transform Face: the selected faces belong to more than one body; pick faces of one body and give each other body a Transform Face of its own".into());
        }
        return Ok(result); // Only unresolved names.
    };
    // The feature proceeds on the faces that resolved: a miss is reported as
    // a typed partial fulfilment beside `unresolved`, never silently.
    result.note_partial_resolution(&names);

    // The motion. Scale first: a document that scales is refused before
    // anything else is read, because no reading of the rest makes it rigid.
    let scale = transform_vec3(ctx, "scale", [1.0; 3])?;
    if scale != [1.0; 3] {
        return Err(KernelRefusal::input(
            KernelStage::Collect,
            RIGID_SCALE,
            format!(
                "transformFace: `transform.scale` is {scale:?}, but a face transform is a RIGID \
                 motion — a scaled carrier is a different surface, not a moved one — so scale must \
                 be [1, 1, 1]; refusing"
            ),
        )
        .into());
    }
    let position = transform_vec3(ctx, "position", [0.0; 3])?;
    let rotation_deg = transform_vec3(ctx, "rotationEuler", [0.0; 3])?;
    let translation = Vec3::new(position[0], position[1], position[2]);
    let translates = translation.length() > 1e-12;
    let rotation = rotation_axis_angle(rotation_deg);
    if !translates && rotation.is_none() {
        return Ok(result); // Soft no-op — the identity motion.
    }

    let target_name = ctx
        .scene
        .solids
        .iter()
        .find(|(_, handle)| **handle == target_handle)
        .map(|(name, _)| name.clone())
        .ok_or("transformFace: target solid has no scene-map name")?;
    let solid = crate::with_registered_solid_str(target_handle, |solid| Ok(solid.clone()))?;

    // The rotation as the re-cut road needs it too: axis point, axis, angle.
    let turn = match rotation {
        None => None,
        Some((axis, angle)) => {
            let pivot = match ctx.param("pivot") {
                None | Some(serde_json::Value::Null) => selection_centre(&solid, &face_ids)
                    .ok_or_else(|| {
                        KernelRefusal::input(
                            KernelStage::Collect,
                            PIVOT_GEOMETRY,
                            "transformFace: the selected faces carry no geometry to centre a pivot on",
                        )
                    })?,
                Some(value) => {
                    let [x, y, z] = common::vec3_from_value(ctx.env, Some(value), "pivot", [0.0; 3])?;
                    Vec3::new(x, y, z)
                }
            };
            Some((pivot, axis, angle))
        }
    };
    // The motion records itself on refusal (`refused_step`), so the
    // app names the motion the user asked for without reading this text.
    let refused_at = |error: KernelRefusal, step: &str| {
        let mut refused = ctx.fail(error);
        refused.refused_step = Some(step.to_string());
        refused
    };
    // A face beside a VARIABLE-RADIUS fillet has no road of its own: the band
    // is a free-form carrier neither primitive re-intersects and the re-cut
    // cannot bound a tool by — and where the re-cut is reached anyway (another
    // fillet beside the face hands it the motion) it cuts the band where the
    // moved plane crosses it and leaves it there, no longer tangent, under its
    // name. The fillet is a derived face, so the motion is run on the body
    // without it and the fillet is re-made on the edge the motion leaves,
    // under its radius law (`edit/direct_edit/blend_rebuild.rs`). Offered
    // first, and only where such a fillet borders the selection: without one
    // it reads the selection's neighbours and steps aside.
    let (moved, notes) = match move_faces_road(&solid, &face_ids, turn, translates, translation) {
        Ok(solved) => solved,
        Err((refusal, step)) => {
            return match step {
                Some(step) => Ok(refused_at(refusal, step)),
                None => Err(refusal.into()),
            };
        }
    };
    result.notes.extend(notes);

    result.added.push(common::register_added(moved, &target_name));
    result.removed.push(target_name);
    Ok(result)
}

/// The motion's road with the variable-radius fillet rebuild offered first
/// (see `build`), shared with the public [`crate::transform_faces`]: `Ok` is
/// the edited body and its notes, `Err` the refusal (the rebuild's decline
/// appended) and the motion's step it names.
pub(crate) fn move_faces_road(
    solid: &BrepSolid,
    face_ids: &[u64],
    turn: Option<(Vec3, Vec3, f64)>,
    translates: bool,
    translation: Vec3,
) -> Result<(BrepSolid, Vec<String>), (KernelRefusal, Option<&'static str>)> {
    let without = crate::rebuild_displaced_blends(solid, face_ids, "transformFace", |sharp| {
        solve_motion(sharp, face_ids, turn, translates, translation).map_err(|(error, _)| error)
    });
    match without {
        Some(Ok(solved)) => Ok(solved),
        declined => solve_motion(solid, face_ids, turn, translates, translation).map_err(|(refusal, step)| {
            let refusal = match &declined {
                Some(Err(decline)) => crate::with_blend_rebuild_decline(refusal, decline),
                _ => refusal,
            };
            (refusal, step)
        }),
    }
}

/// The motion's whole road on one body: the direct re-solve, its acceptance,
/// and the re-cut where either hands the motion on. `Ok` is the edited body
/// and the notes the road left; `Err` is the refusal and, for a refusal of
/// the re-solve itself, the step of the motion it names (`refused_step`).
fn solve_motion(
    solid: &BrepSolid,
    face_ids: &[u64],
    turn: Option<(Vec3, Vec3, f64)>,
    translates: bool,
    translation: Vec3,
) -> Result<(BrepSolid, Vec<String>), (KernelRefusal, Option<&'static str>)> {
    let mut notes = Vec::new();
    let moved = match turn {
        None => match move_faces_unchecked(solid, face_ids, translation) {
            Ok(moved) => moved,
            // A straight edge the translation inverts or collapses on a face
            // with an ISLAND is that face carried past the far end of the
            // island's wall — a pocket floor pushed past the bottom of a hole
            // through it — whose answer has that wall STOP EXISTING. No re-solve has such a body, so the
            // re-cut is offered it, as it is offered an acceptance refusal
            // below; the re-solve's refusal stays the primary one if it
            // declines too.
            Err(error) if is_straight_edge_inversion(&error) && has_island(solid, face_ids) => {
                match recut_past_a_refusal(solid, face_ids, None, translation) {
                    Ok((body, lost)) => {
                        notes.push(format!(
                            "transformFace: the moved carriers could not be re-solved ({error}), \
                             so the selection was RE-CUT from the original body instead — the \
                             result is the boolean this motion defines, and a face whose carrier \
                             left the body is no longer on it"
                        ));
                        notes.extend(lost);
                        return Ok((body, notes));
                    }
                    Err(reason) => {
                        let error = error.with_message(|error| {
                            format!("{error}. The re-cut road was offered it too and declined: {reason}")
                        });
                        return Err((with_declines_class(error, &[&reason]), Some(REFUSED_STEP_TRANSLATION)));
                    }
                }
            }
            Err(error) if is_no_route_refusal(&error) => match by_regions(solid, face_ids, None, translation) {
                Ok((body, note)) => {
                    notes.push(format!("transformFace: the moved carriers could not be re-solved ({error}), {note}"));
                    body
                }
                Err(reason) => {
                    let error = error.with_message(|error| format!("{error}. {reason}"));
                    return Err((error, Some(REFUSED_STEP_TRANSLATION)));
                }
            },
            Err(error) => return Err((error, Some(REFUSED_STEP_TRANSLATION))),
        },
        Some((pivot, axis, angle)) => {
            let solved = if !translates {
                rotate_faces_unchecked(solid, face_ids, pivot, axis, angle)
            } else {
                crate::direct_edit::rotate_faces_rigid(
                    solid, face_ids, pivot, axis, angle, translation,
                )
                .map_err(|error| {
                    error.with_message(|error| {
                        format!("transformFace: the combined rigid motion refused — {error}")
                    })
                })
            };
            match solved {
                Ok(moved) => moved,
                // A face tangent to a fillet beside it has no rim to re-solve:
                // turned, it cuts that fillet in a different ruling or leaves
                // it altogether, and either way the answer is a different
                // topology. That is what the re-cut road below is for, so this
                // one refusal is offered to it directly. Its body still passes
                // the acceptance below.
                Err(error) if is_ruling_refusal(&error) => {
                    match crate::recut_moved_planes_rigid(solid, face_ids, turn, translation) {
                        Ok(body) => {
                            notes.push(format!(
                                "transformFace: the turned face could not be re-solved against \
                                 the fillet beside it ({error}), so the selection was RE-CUT \
                                 from the original body instead"
                            ));
                            let (body, lost) = crate::reblend_lost_fillets(solid, face_ids, body);
                            notes.extend(lost);
                            body
                        }
                        Err(reason) => {
                            let error = error.with_message(|error| {
                                format!(
                                    "{error}. The re-cut road was offered it too and declined: {reason}"
                                )
                            });
                            return Err((with_declines_class(error, &[&reason]), Some(REFUSED_STEP_ROTATION)));
                        }
                    }
                }
                // A turned face whose neighbour has no route on this road — a
                // plane's section of a cylinder or cone it cannot mint (a whole
                // frustum's top turned past the generatrices), a slanted cap on a
                // coaxial wall, a sphere, torus or quadric neighbour — still
                // has an answer where the body is the intersection of its faces'
                // own regions, or where the selection is a through bore
                // (`by_regions`). The rotation road's refusal stays the primary
                // one if both decline.
                Err(error) if is_no_route_refusal(&error) => match by_regions(solid, face_ids, turn, translation) {
                    Ok((body, note)) => {
                        notes.push(format!(
                            "transformFace: the turned face could not be re-solved ({error}), {note}"
                        ));
                        body
                    }
                    Err(reason) => {
                        let error = error.with_message(|error| format!("{error}. {reason}"));
                        return Err((error, Some(REFUSED_STEP_ROTATION)));
                    }
                },
                Err(error) => return Err((error, Some(REFUSED_STEP_ROTATION))),
            }
        }
    };
    // Carrying a face past a neighbour's own extent leaves it crossing one it
    // should have stopped at, and both roads are pure geometry edits that create
    // no cell for `validate()` to catch. The acceptance Push Face takes: split and
    // trim where that can be proved, refuse by name where it cannot. Where the
    // motion carried the selection clean OUT of the faces it opened through —
    // the breakout — that split also re-trims the neighbour left holding an
    // unanswered boundary, which is the only way such a body closes.
    //
    // And where the acceptance refuses, the RE-CUT road is offered the same
    // edit from the other end — the original body, the selection and the
    // motion, cut as a boolean rather than re-solved — because a motion whose
    // answer needs a face to STOP EXISTING has no body for a repair to reach.
    // A plane moved rigidly is still a plane, so the road takes a
    // rotate-then-translate as well as a translation (the 2026-09-22 slot
    // document with its wall also TURNED 16.9° refused here while the same
    // drag without the turn built). See `edit/direct_edit/face_move_recut.rs`.
    // It runs only after an acceptance refusal; a motion refused by the
    // direct re-intersection solver never reaches it.
    let moved = match crate::accept_sound(moved, "transformFace") {
        Ok(body) => body,
        Err(refusal) => {
            match recut_past_a_refusal(solid, face_ids, turn, translation) {
                Ok((body, lost)) => {
                    notes.push(format!(
                        "transformFace: the moved carriers could not be re-solved onto the body \
                         they left ({refusal}), so the selection was RE-CUT from the original \
                         body instead — the result is the boolean this motion defines, and a \
                         face whose carrier left the body is no longer on it"
                    ));
                    notes.extend(lost);
                    body
                }
                // A through bore's wall: the RE-DRILL road — the body with
                // the bore healed shut, less the moved carrier run the body's
                // whole way through (`edit/direct_edit/face_move_redrill.rs`).
                // It answers a mouth straddling a corner, whose two crossing
                // pairs the acceptance's repair does not take. The re-cut
                // declines every curved carrier, so this is the only road
                // left for a bore wall.
                Err(reason) => match redrill_past_a_refusal(solid, face_ids, turn, translation) {
                    Ok(body) => {
                        notes.push(format!(
                            "transformFace: the moved bore could not be re-trimmed onto the body \
                             ({refusal}), so the bore was RE-DRILLED instead — the body with the \
                             hole filled, less the moved carrier run the body's whole way through"
                        ));
                        body
                    }
                    // The acceptance's refusal stays the primary one — its
                    // class is what the boundary reports, unless a road's
                    // decline names the input (`with_declines_class`) — and
                    // the other roads' declines are appended as context.
                    Err(redrill) => match resink_past_a_refusal(solid, face_ids, turn, translation) {
                        // A pocket's faces carried into another face of the
                        // body: the pocket filled in, and its own volume cut
                        // again where the motion leaves it
                        // (`edit/direct_edit/face_move_cavity.rs`).
                        Some(Ok(body)) => {
                            notes.push(
                                "transformFace: the pocket was RE-SUNK: filled in, and cut again where \
                                 the motion leaves it"
                                    .to_string(),
                            );
                            body
                        }
                        resink => {
                            let resink = match resink {
                                Some(Err(decline)) => format!(". The re-sunk pocket declined: {decline}"),
                                _ => String::new(),
                            };
                            let combined = refusal.with_message(|refusal| {
                                format!(
                                    "{refusal}. The re-cut road was offered it too and declined: \
                                     {reason}. The re-drill road declined: {redrill}{resink}"
                                )
                            });
                            return Err((with_declines_class(combined, &[&reason, &redrill]), None))
                        }
                    },
                },
            }
        }
    };
    Ok((moved, notes))
}

/// A refusal whose other roads declined too, their declines appended to its
/// message by the caller: where a decline names the INPUT (ill-posed or
/// invalid: the re-cut finding the motion takes away all of the body's
/// material, or splits it), that is the act's answer and its class is the
/// refusal's; otherwise the primary refusal's class stands.
pub(crate) fn with_declines_class(mut refusal: KernelRefusal, declines: &[&KernelRefusal]) -> KernelRefusal {
    use crate::RefusalClass::{IllPosed, InvalidInput};
    if let Some(decline) = declines.iter().find(|d| matches!(d.class, IllPosed { .. } | InvalidInput { .. })) {
        refusal.class = decline.class.clone();
    }
    refusal
}

/// The re-cut offered after the acceptance refused the moved body.
///
/// The body passes the SAME acceptance the primitives' body did: a boolean's
/// output is sound by construction, so this is a check and not a repair, and a
/// body it refuses is refused by name rather than returned. Fillets the re-cut
/// filled in are then re-made one by one, and the second value names any that
/// could not be.
///
/// Where the re-cut declines a slide, a turned part's shoulder is moved by the
/// part's meridian ([`brep_direct_edit::direct_edit::move_turned_shoulder`]);
/// where that is no answer either, the re-cut's refusal stands.
pub(crate) fn recut_past_a_refusal(
    solid: &BrepSolid,
    face_ids: &[u64],
    turn: Option<(Vec3, Vec3, f64)>,
    translation: Vec3,
) -> Result<(BrepSolid, Vec<String>), KernelRefusal> {
    let body = match crate::recut_moved_planes_rigid(solid, face_ids, turn, translation) {
        Ok(body) => body,
        Err(reason) => {
            let slid = if turn.is_none() { brep_direct_edit::direct_edit::move_turned_shoulder(solid, face_ids, translation) } else { None };
            return match slid {
                Some(Ok(body)) => Ok((body, Vec::new())),
                _ => Err(reason),
            };
        }
    };
    let body = crate::accept_sound(body, "transformFace").map_err(|reason| {
        reason.with_message(|reason| format!("the re-cut built a body the acceptance refused — {reason}"))
    })?;
    Ok(crate::reblend_lost_fillets(solid, face_ids, body))
}

/// The re-drill offered after the acceptance and the re-cut refused: checked
/// by the same acceptance, as the re-cut's body is.
fn redrill_past_a_refusal(
    solid: &BrepSolid,
    face_ids: &[u64],
    turn: Option<(Vec3, Vec3, f64)>,
    translation: Vec3,
) -> Result<BrepSolid, KernelRefusal> {
    let body = crate::redrill_moved_bore(solid, face_ids, turn, translation)?;
    crate::accept_sound(body, "transformFace").map_err(|reason| {
        reason.with_message(|reason| format!("the re-drill built a body the acceptance refused — {reason}"))
    })
}

/// The re-sunk pocket offered last, for a translation, checked by the same
/// acceptance; `None` where the selection is not a pocket's.
fn resink_past_a_refusal(
    solid: &BrepSolid,
    face_ids: &[u64],
    turn: Option<(Vec3, Vec3, f64)>,
    translation: Vec3,
) -> Option<Result<BrepSolid, KernelRefusal>> {
    use brep_direct_edit::direct_edit::{resink_cavity, CavityEdit};
    if turn.is_some() {
        return None;
    }
    let body = resink_cavity(solid, face_ids, CavityEdit::Translate(translation))?;
    Some(body.and_then(|body| crate::accept_sound(body, "transformFace")))
}

/// The translation primitive's refusal for a straight edge it inverts or
/// collapses (`face_move.rs`).
fn is_straight_edge_inversion(error: &KernelRefusal) -> bool {
    matches!(&error.class, crate::RefusalClass::UnsupportedGeometry { what }
        if what == crate::face_refusal_slugs::EDGE_INVERSION || what == "edge_collapse")
}

/// Whether a selected face has an inner loop (an island: a hole through it or
/// a boss standing on it).
fn has_island(solid: &BrepSolid, face_ids: &[u64]) -> bool {
    solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .any(|face| face_ids.contains(&face.id) && face.loops.len() > 1)
}

/// The rotation primitive's refusal for a face tangent to a ruled neighbour.
fn is_ruling_refusal(error: &KernelRefusal) -> bool {
    matches!(&error.class, crate::RefusalClass::UnsupportedGeometry { what } if what == "ruling_edge")
}

/// A refusal of either primitive that says the neighbour or section has NO
/// ROUTE on that road — not that the motion inverts, collapses or tears
/// something, which stay refusals: a carrier kind it does not re-intersect, a
/// curved edge it cannot rebuild, a plane's section of a ruled wall it cannot
/// mint, a slanted chord off its wall, a sphere rim it does not model.
fn is_no_route_refusal(error: &KernelRefusal) -> bool {
    const NO_ROUTE: &[&str] = &[
        "carrier_kind",
        "curved_edge_rebuild",
        "curved_fixed_edge_pair",
        "ruled_section",
        "chord_off_carrier",
        "both_nappes",
        "asymptotic_ruling",
        "section_through_apex",
        "cap_through_apex",
        "sphere_oblique_rim",
        "sphere_mixed_neighbours",
        "sphere_open_rim",
        "sphere_group",
        // A moved ruled or revolved wall whose corner touches two fixed flats
        // (no one image for the corner on the re-solve): a through bore slid
        // across its plate, answered by the re-drill.
        "mirror_corner_flats",
    ];
    matches!(&error.class, crate::RefusalClass::UnsupportedGeometry { what } if NO_ROUTE.contains(&what.as_str()))
}

/// The two roads that answer a motion from the body's own regions rather than
/// by re-solving: the region re-cut for planar faces
/// ([`crate::recut_convex_body`]: the body is the intersection of its faces'
/// regions), the re-drill for a through bore ([`crate::redrill_moved_bore`]).
/// `Ok` carries the body and the note naming the road; `Err` the declines.
fn by_regions(
    solid: &BrepSolid,
    face_ids: &[u64],
    turn: Option<(Vec3, Vec3, f64)>,
    translation: Vec3,
) -> Result<(BrepSolid, String), String> {
    let recut = match crate::recut_convex_body(solid, face_ids, turn, translation) {
        Ok(body) => {
            return Ok((
                body,
                "so the body was RE-CUT as the intersection of its faces' own regions with the moved \
                 planes' — the body this motion defines"
                    .to_string(),
            ))
        }
        Err(reason) => reason,
    };
    match crate::redrill_moved_bore(solid, face_ids, turn, translation) {
        Ok(body) => Ok((
            body,
            "so the bore was RE-DRILLED — the body with the hole filled, less the moved carrier run \
             the body's whole way through"
                .to_string(),
        )),
        Err(redrill) => Err(format!(
            "The region re-cut was offered it too and declined: {recut}. The re-drill road declined: {redrill}"
        )),
    }
}

/// Context-bar applicability ([`crate::feature_pipeline::context_offer`]):
/// selected faces drive `faces`.
pub fn context_applicable(probe: &crate::feature_pipeline::SelectionProbe) -> bool {
    probe.faces > 0
}

pub fn schema() -> serde_json::Value {
    serde_json::json!({
    "type": "TF",
    "shortName": "TF",
    "longName": "Transform Face",
    "ribbonPath": "Home/Synchronous Modeling/Transform Face",
    "commandSize": "Compact",
    "displayBuilder": false,
    "inputParamsSchema": {
        "id": {
            "type": "string",
            "default_value": null,
            "hint": "Optional identifier for the transform face feature"
        },
        "faces": {
            "type": "reference_selection",
            "selectionFilter": [
                "FACE"
            ],
            "timestampDependency": "parentSolid",
            "multiple": true,
            "default_value": [],
            "hint": "Select one or more faces on a single solid to move and turn"
        },
        "pivot": {
            "type": "vec3",
            "label": "Pivot",
            "default_value": null,
            "selectionFilter": ["VERTEX", "EDGE", "FACE"],
            "hint": "The point the rotation turns about, in world millimetres; set to the centre of the selection when the faces are picked, or picked from a vertex, edge or face"
        },
        "transform": {
            "type": "transform",
            "default_value": {
                "position": [0, 0, 0],
                "rotationEuler": [0, 0, 0]
            },
            "hint": "Rotate the faces about the pivot, then move them; drag the gizmo or type the values"
        }
    }
})
}

