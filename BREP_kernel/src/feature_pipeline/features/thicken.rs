//! THK — Thicken. Grow one or more selected FACES of a prior solid into slab
//! solids, each bounded by the face and its offset plus ruled side walls.
//!
//! Semantics:
//!
//! - `inputParams.face` — a `reference_selection` (FACE names), `multiple`.
//!   Each selected face thickens into its OWN solid — or into SEVERAL, when a
//!   fold band across its trim is dropped and leaves a regular piece on either
//!   side of the band.
//! - `inputParams.distance` — the signed thickness along the face normal; NaN / 0
//!   is a soft no-op.
//! - A committed SKETCH is picked as `{sketch}:FACE` — its render-side display
//!   sheet, a name the kernel run never materializes (see
//!   `SKETCH_REFERENCE_ALIASES`). A selection that resolves to no resident face
//!   but to a sketch PROFILE (bare id, `:FACE` or `:PROFILE` spelling) thickens
//!   that profile: every region's planar sheet grown along the sketch normal is
//!   exactly the one-sided prism of its outer loop minus its holes, built by the
//!   extrude kernel, the regions unioned into one solid. The sketch is consumed
//!   (its display dropped) as extrude consumes it, unless
//!   `consumeProfileSketch: false`.
//!
//! Kernel path: the dedicated §5.9 sheet thickener
//! [`crate::thicken_trimmed_sheet`], fed the face's actual trim loops (the offset
//! shares the sheet basis, so a planar face thickens to an EXACT slab and a
//! circular hole grows an exact tube). The loop windings are normalized to the
//! outer-CCW / hole-CW convention the thickener requires; the thickness sign is
//! flipped for a `same_sense = false` face so the slab grows along the face's
//! OUTWARD normal (matching the established extrude-along-normal contract). A face whose
//! trim loops the thickener rejects (e.g. a general non-iso trim on a curved
//! sheet) REFUSES with that reason; it does not fall back to the full-domain
//! [`crate::thicken_face_sheet`], which would thicken the whole parameter
//! rectangle and ship a wrong-shape solid instead of the honest refusal.
//!
//! Naming (contract rule 2): a single selected face
//! names its solid `${featureId}`; with N > 1 faces each is
//! `${featureId}_${index:0width}_${sanitize(sourceFaceName)}` (width =
//! max(2, digits(N))).  A face that thickens into MORE THAN ONE body suffixes
//! each with `_${piece:0width}` on top of that, off the same rule. Per-face BUILD failures are collected and the feature
//! hard-errors ONLY if NOTHING thickened; a
//! reference miss records `unresolved` (contract rule 1) and is skipped.
//!
//! Face names follow the sweep standard. A picked face `F` gives the side on the
//! face `{id}:F_START`, the offset side `{id}:F_END`, and a wall on each of the
//! face's edges named after it, `{id}:{edge}:F_SW` (`{id}:EDGE_{n}:F_SW` for one
//! the thickener made, such as a carved fold's; the face is in the name because
//! each picked face is its own solid, and two that meet along an edge each stand a
//! wall on it): [`slab_faces`] sorts the slab's faces, the same sort Emboss names
//! its slabs by. The pieces of one face a fold band splits take `::{piece}`
//! (`::01`, `::02`); the band's far side stands on no part of the face, and its
//! builder says which of its faces are the offset side and which side of the
//! face's trim each wall belongs to. A sketch profile is named as Extrude names
//! one: caps `{id}:{sketch}:PROFILE:L{k}_START` / `_END` under the containers
//! `{id}:{sketch}:PROFILE_START` / `_END`, walls `{id}:{sketch}:G{g}_SW`, hole
//! walls `{id}:HOLE:L{k}`. Before 2026-12-24 a Thicken's faces had no names, so no
//! saved pick can hold one and no document needs bringing over.

use crate::feature_pipeline::features::common;
use crate::feature_pipeline::{FeatureContext, FeatureResult};
use crate::topology::{FaceRecord, LoopRecord};
use crate::{BrepSolid, NurbsCurve, NurbsSurface};

pub fn execute(ctx: &FeatureContext) -> FeatureResult {
    let mut result = FeatureResult::empty(ctx.id.clone(), ctx.feature_type.clone());

    // Distance: `Number(distance)`; NaN / 0 warns + no-ops (not a throw).
    let distance = match ctx.number("distance") {
        Ok(distance) if distance.is_finite() && distance != 0.0 => distance,
        _ => return result,
    };

    let selections = common::unique_reference_names(ctx.param("face"));
    // Resolve BY NAME; a miss is a structured `unresolved` entry (rule 1), skipped.
    // A resident face wins; a name that is no face but a sketch profile (the
    // `{sketch}:FACE` display pick) thickens the profile's planar regions.
    let mut faces: Vec<(String, Source)> = Vec::new();
    for name in &selections {
        if let Some(face) = ctx.scene.resolve_face(name) {
            faces.push((name.clone(), Source::Face(face)));
            continue;
        }
        match ctx.scene.resolve_profile_named(name) {
            Some((base, profile)) => faces.push((name.clone(), Source::Profile(base.to_string(), profile))),
            None => result.unresolved.push(name.clone()),
        }
    }
    if faces.is_empty() {
        // No valid face selections → the caller warns + returns empty (soft no-op).
        return result;
    }
    // The feature proceeds on the faces that resolved: a miss is reported as
    // a typed partial fulfilment beside `unresolved`, never silently.
    result.note_partial_resolution(&selections);

    let feature_id = if ctx.id.is_empty() {
        ctx.feature_type.clone()
    } else {
        ctx.id.clone()
    };
    // The sweep standard's tag: walls `{tag}{edge}_SW`, caps `{tag}{F}_START`.
    let tag = if ctx.id.is_empty() { String::new() } else { format!("{}:", ctx.id) };
    let multiple = faces.len() > 1;
    let width = faces.len().to_string().len().max(2);

    let mut failures: Vec<String> = Vec::new();
    // The first face's refusal carries its class to the feature result; the
    // text stays the joined sentence over every face that failed.
    let mut first_refusal: Option<crate::KernelRefusal> = None;
    for (index, (face_name, face)) in faces.iter().enumerate() {
        let result_name = if multiple {
            format!(
                "{feature_id}_{:0>width$}_{}",
                index + 1,
                sanitize_token(face_name),
                width = width,
            )
        } else {
            feature_id.clone()
        };
        let built = match face {
            Source::Face(face) => thicken_face(face.handle, face.face_id, distance, &tag, face_name).map(|bodies| (bodies, Vec::new())),
            Source::Profile(base, profile) => thicken_profile(profile, distance, &ctx.id, &tag, base)
                .map(|(solid, caps)| (vec![solid], caps.containers())),
        };
        match built {
            Ok((bodies, containers)) => {
                if let Source::Profile(base, _) = face {
                    common::consume_sketch(ctx, base, &mut result);
                }
                // ONE face can thicken into more than one body: a fold BAND
                // across its trim is dropped and the regular piece on either
                // side of the band is its own slab, sharing no edge with the
                // other. They are numbered off the same `_{index:0width}` shape
                // the multi-FACE rule uses, so a document that selected one face
                // and got two bodies still names them predictably.
                let bodies_width = bodies.len().to_string().len().max(2);
                let split = bodies.len() > 1;
                for (piece, solid) in bodies.into_iter().enumerate() {
                    let name = if split {
                        format!("{result_name}_{:0>width$}", piece + 1, width = bodies_width)
                    } else {
                        result_name.clone()
                    };
                    // The pieces of one face carry the same names; each is
                    // its own solid, so each takes its piece number.
                    let mut solid = solid;
                    if split {
                        common::namespace_copy_names(&mut solid, &format!("{:0>width$}", piece + 1, width = bodies_width));
                    }
                    result.added.push(common::register_added_grouped(solid, &name, &containers));
                }
            }
            Err(error) => {
                failures.push(format!("{face_name}: {error}"));
                first_refusal.get_or_insert(error);
            }
        }
    }

    // Hard error only when NOTHING was produced.
    if result.added.is_empty() {
        let message = format!(
            "Thicken failed to produce any solids: {}",
            failures.join("; ")
        );
        return match first_refusal {
            Some(refusal) => ctx.fail(refusal.with_message(|_| message)),
            None => ctx.fail(message),
        };
    }
    result
}

/// One resolved selection: a resident solid face, or a sketch profile (by its
/// canonical base name) picked through the sketch's display sheet.
enum Source<'a> {
    Face(crate::feature_pipeline::FaceRef),
    Profile(String, &'a crate::feature_pipeline::SketchProfile),
}

/// Thicken a sketch PROFILE: its planar regions grown `distance` along the
/// sketch normal (`z_axis`, the display sheet's normal). For a plane the slab
/// between the sheet and its offset IS the one-sided prism, so each region is
/// its outer loop extruded with its holes cut as through prisms — the extrude
/// feature's straight path with no back distance — and the regions are unioned.
fn thicken_profile(
    profile: &crate::feature_pipeline::SketchProfile,
    distance: f64,
    id: &str,
    tag: &str,
    sketch: &str,
) -> Result<(BrepSolid, common::CapNames), crate::KernelRefusal> {
    use crate::OrRefuse;
    let direction = profile.z_axis;
    // Named as Extrude names a sketch profile: caps keyed by loop, under the
    // containers `{tag}{sketch}:PROFILE_START` / `_END`; walls by sketch edge.
    let caps = common::CapNames::new(&format!("{tag}{sketch}:PROFILE"), &profile.regions);
    let mut region_solids = Vec::with_capacity(profile.regions.len());
    for (region_index, region) in profile.regions.iter().enumerate() {
        let outer = region
            .first()
            .ok_or_else(|| "thicken: sketch profile region has no outer loop".to_string())
            .or_refuse(crate::KernelStage::Collect, "thicken_profile_outer")?;
        let mut solid = crate::extrude_profile_brep_per_curve(&outer.curves, direction, distance)?;
        // The builder's face order: the walls in loop order, then the base, then the top.
        let count = outer.curves.len();
        if let Some(faces) = solid.shells.get_mut(0).map(|shell| &mut shell.faces).filter(|faces| faces.len() == count + 2) {
            for (index, face) in faces.iter_mut().take(count).enumerate() {
                let edge = outer.edge_names.get(index).cloned().flatten().unwrap_or_else(|| "EDGE".to_string());
                face.name = Some(common::WallNames::wall(tag, &edge));
            }
            let (start, end) = &caps.per_loop[region_index];
            faces[count].name = Some(start.clone());
            faces[count + 1].name = Some(end.clone());
        }
        for (loop_index, hole) in region.iter().enumerate().skip(1) {
            solid = common::subtract_hole_prism(
                "thicken",
                solid,
                &hole.curves,
                direction,
                distance,
                id,
                &common::hole_key(hole, loop_index),
            )
            .or_refuse(crate::KernelStage::Sew, "thicken_profile_hole")?;
        }
        region_solids.push(solid);
    }
    if region_solids.is_empty() {
        return Err("thicken: sketch profile has no closed region".to_string())
            .or_refuse(crate::KernelStage::Collect, "thicken_profile_empty");
    }
    let solid = common::union_region_solids(region_solids).or_refuse(crate::KernelStage::Sew, "thicken_profile_union")?;
    common::stamp_sweep_roles_multi(&solid, common::WallNames::SUFFIX, &caps.starts(), &caps.ends());
    Ok((solid, caps))
}

/// Token sanitization: disallowed characters collapse to
/// `_`; empty → `FACE`. (Faithful per-char; the original additionally collapses RUNS of
/// `:[]`/whitespace to a single `_` — a minor residual for names with such runs.)
fn sanitize_token(value: &str) -> String {
    let trimmed = value.trim();
    if trimmed.is_empty() {
        return "FACE".to_string();
    }
    let sanitized: String = trimmed
        .chars()
        .map(|ch| {
            if ch.is_ascii_alphanumeric() || ch == '_' || ch == '.' || ch == '-' {
                ch
            } else {
                '_'
            }
        })
        .collect();
    if sanitized.is_empty() {
        "FACE".to_string()
    } else {
        sanitized
    }
}

/// Thicken one face (by resident handle + face id) into a slab solid.
fn thicken_face(handle: u32, face_id: u64, distance: f64, tag: &str, face_name: &str) -> Result<Vec<BrepSolid>, crate::KernelRefusal> {
    crate::with_registered_solid_typed(handle, |solid| {
        let face = solid
            .shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .find(|face| face.id == face_id)
            .ok_or_else(|| {
                crate::KernelRefusal::internal(
                    crate::KernelStage::Collect,
                    "thicken_face_not_found",
                    format!("thicken: face {face_id} not found on solid"),
                )
            })?;
        // Grow along the face OUTWARD normal: the thickener's normal is Su×Sv, the
        // face normal is that only when `same_sense`, so flip the sign otherwise.
        let thickness = if face.same_sense { distance } else { -distance };
        // Thicken the face's REAL trim region, and refuse if that is not
        // supported.  There used to be a fallback here to the full-domain
        // `thicken_face_sheet` whenever the trimmed path errored — but that
        // thickens the WHOLE parameter rectangle, so for a genuinely trimmed
        // curved face it shipped a wrong-SHAPE solid in place of the kernel's
        // honest refusal.  That breaks the offset-shell work's standing rule —
        // never weaken the honesty gate, because a wrong-but-watertight result
        // is worse than a refusal — and it swallowed the
        // one refusal that tells a caller the general-trim capability is
        // missing (`offset/thicken.rs` non-iso trim on a curved sheet).
        // Propagate the real reason instead: a capability gap must present as
        // a refusal, never as a different solid.
        let loops = crate::OrRefuse::or_refuse(build_trim_loops(face), crate::KernelStage::Collect, "build_trim_loops")?;
        let (mut bodies, mut far_side) = brep_offset::thicken_trimmed_sheet_with_far_side(&face.surface, &loops, thickness, false)?;
        let count = bodies.len();
        for (index, body) in bodies.iter_mut().enumerate() {
            let faces = match far_side.take_if(|_| index + 1 == count) {
                Some(far_side) => SlabFaces {
                    bases: Vec::new(),
                    walls: far_side.walls.iter().map(|(id, side)| (*id, side_edge(face, solid, *side))).collect(),
                    caps: far_side.offset,
                },
                // A slab it cannot sort, or one with no face on the picked face,
                // keeps the builder's unnamed faces: naming never refuses.
                None => match slab_faces(body, face, solid, || 1e3 * super::split_face::snap_tolerance(solid).max(1e-9)) {
                    Ok(faces) if !faces.bases.is_empty() => faces,
                    _ => continue,
                },
            };
            name_face_slab(body, faces, tag, face_name);
        }
        Ok(bodies)
    })
}

/// Name a slab grown from the face `face_name` of `source` by the sweep
/// standard's face-profile rule: the side on the face `{tag}{F}_START`, the
/// offset side `{tag}{F}_END`, and each wall after the face's edge it stands
/// on and the face, `{tag}{edge}:{F}_SW` (`EDGE_{n}` for an edge the thickener
/// made, such as a carved fold's). The face is in the wall's name because each
/// picked face is its own solid and two live solids may not share a name: two
/// picked faces that meet along an edge each stand a wall on it. The far side
/// of a fold band has no face on the picked face, so no `_START`.
fn name_face_slab(slab: &mut BrepSolid, faces: SlabFaces, tag: &str, face_name: &str) {
    let start = format!("{tag}{face_name}_START");
    let end = format!("{tag}{face_name}_END");
    let mut names: std::collections::BTreeMap<u64, String> = faces.bases.iter().map(|id| (*id, start.clone())).collect();
    names.extend(faces.caps.iter().map(|id| (*id, end.clone())));
    for (index, (id, stands_on)) in faces.walls.iter().enumerate() {
        let edge = match stands_on.and_then(|edge| edge.name.clone()) {
            Some(name) => name,
            None => common::WallNames::unnamed_edge(index + 1),
        };
        names.insert(*id, common::WallNames::segment_wall(tag, &edge, face_name));
    }
    for record in slab.shells.iter_mut().flat_map(|shell| shell.faces.iter_mut()) {
        if let Some(name) = names.remove(&record.id) {
            record.name = Some(name);
        }
    }
    common::stamp_sweep_roles_multi(slab, common::WallNames::SUFFIX, &[start], &[end]);
}

/// The faces of a slab [`crate::thicken_trimmed_sheet`] grew from `region`, a
/// face of `source`, by their place in the slab.
pub(crate) struct SlabFaces<'a> {
    /// The faces on the region's surface (one, but for a sheet the thickener
    /// rebuilt in pieces).
    pub bases: Vec<u64>,
    /// The faces standing on a base edge, in face order, each with the edge of
    /// the region it stands on (none for an edge the thickener made, such as
    /// a carved fold's).
    pub walls: Vec<(u64, Option<&'a crate::topology::EdgeRecord>)>,
    /// Every other face: the offset side.
    pub caps: Vec<u64>,
}

/// Sort the faces of `slab`, grown from `region` of `source`, into base, walls
/// and caps.
///
/// The base lies on the region's carrier. A freeform sheet's base is a fitted
/// copy of the carrier, not the carrier itself: then the base is every face
/// whose corners all lie on the region within `fitted_reach()`, asked for only
/// in that case. A wall shares an edge with a base, and stands on the region
/// edge nearest that edge's middle (the nearest, not the first within reach:
/// on a large body the reach spans neighbouring edges).
pub(crate) fn slab_faces<'a>(
    slab: &BrepSolid,
    region: &FaceRecord,
    source: &'a BrepSolid,
    fitted_reach: impl FnOnce() -> f64,
) -> Result<SlabFaces<'a>, String> {
    use super::split_face;
    use std::collections::BTreeSet;
    let faces: Vec<(u64, bool, BTreeSet<u64>)> = slab
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .map(|face| {
            let edges: BTreeSet<u64> = face.loops.iter().flat_map(|l| &l.coedges).map(|c| c.edge_id).collect();
            (face.id, split_face::same_carrier(&face.surface, &region.surface), edges)
        })
        .collect();
    let mut bases: Vec<&(u64, bool, BTreeSet<u64>)> = faces.iter().filter(|(_, on_carrier, _)| *on_carrier).collect();
    if bases.len() != 1 {
        let reach = fitted_reach();
        let on_region = |edges: &BTreeSet<u64>| {
            edges.iter().all(|id| {
                slab.edges.iter().find(|edge| edge.id == *id).is_some_and(|edge| {
                    [edge.start_vertex_id, edge.end_vertex_id].iter().all(|v| {
                        slab.vertices.iter().find(|vertex| vertex.id == *v).is_some_and(|vertex| split_face::on_face(region, vertex.point, reach).unwrap_or(false))
                    })
                })
            })
        };
        bases = faces.iter().filter(|(_, _, edges)| on_region(edges)).collect();
    }
    let base_edges: BTreeSet<u64> = bases.iter().flat_map(|(_, _, edges)| edges.iter().copied()).collect();
    let region_edges: Vec<&crate::topology::EdgeRecord> = region
        .loops
        .iter()
        .flat_map(|l| &l.coedges)
        .filter_map(|coedge| source.edges.iter().find(|edge| edge.id == coedge.edge_id))
        .collect();
    let snap = split_face::snap_tolerance(source).max(1e-7);
    let mut out = SlabFaces { bases: bases.iter().map(|(id, _, _)| *id).collect(), walls: Vec::new(), caps: Vec::new() };
    for (id, _, edges) in &faces {
        if out.bases.contains(id) {
            continue;
        }
        let Some(shared) = edges.intersection(&base_edges).next() else {
            out.caps.push(*id);
            continue;
        };
        let edge = slab.edges.iter().find(|edge| edge.id == *shared).ok_or("a slab edge is missing")?;
        let middle = edge.curve.evaluate(0.5 * (edge.t0 + edge.t1))?;
        let stands_on = region_edges
            .iter()
            .filter_map(|candidate| {
                let projection = crate::project_point_to_curve(&candidate.curve, middle).ok()?;
                let (low, high) = (candidate.t0.min(candidate.t1), candidate.t0.max(candidate.t1));
                (projection.distance <= 1e3 * snap && projection.u >= low - 1e-9 && projection.u <= high + 1e-9).then_some((projection.distance, *candidate))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, edge)| edge);
        out.walls.push((*id, stands_on));
    }
    Ok(out)
}

/// The edge of `region`, a face of `source`, that is the whole of `side` of its
/// trim: none where the side is several edges.
fn side_edge<'a>(region: &FaceRecord, source: &'a BrepSolid, side: brep_offset::thicken::band::TrimSide) -> Option<&'a crate::topology::EdgeRecord> {
    let mut along = region.loops.iter().flat_map(|l| &l.coedges).filter(|coedge| side.is_whole(&region.surface, &coedge.pcurve));
    let (Some(coedge), None) = (along.next(), along.next()) else { return None };
    source.edges.iter().find(|edge| edge.id == coedge.edge_id)
}

/// The face's trim loops as `thicken_trimmed_sheet` wants them: outer loop first,
/// wound counter-clockwise in (u, v), hole loops clockwise. The stored
/// `coedge.pcurve` is already oriented along the loop traversal (verified by
/// `parameter_space_area`, which walks pcurves natively), so a loop is just its
/// pcurves in order; winding is normalized against the OUTER loop's signed area.
pub(crate) fn build_trim_loops(face: &FaceRecord) -> Result<Vec<Vec<NurbsCurve>>, String> {
    if face.loops.is_empty() {
        return Err("thicken: face has no trim loops".into());
    }
    // Order loops so the largest-|area| (outer) loop is first.
    let mut ordered: Vec<(usize, f64)> = Vec::with_capacity(face.loops.len());
    for (index, loop_record) in face.loops.iter().enumerate() {
        ordered.push((index, loop_signed_area(&face.surface, loop_record)?));
    }
    ordered.sort_by(|a, b| b.1.abs().partial_cmp(&a.1.abs()).unwrap_or(std::cmp::Ordering::Equal));
    // If the outer loop is clockwise, flip EVERY loop together (outer → CCW,
    // holes → CW) so the whole trim matches the thickener's convention.
    let reverse = ordered[0].1 < 0.0;
    let mut loops = Vec::with_capacity(face.loops.len());
    for (index, _) in &ordered {
        let curves: Vec<NurbsCurve> = face.loops[*index]
            .coedges
            .iter()
            .map(|coedge| coedge.pcurve.clone())
            .collect();
        loops.push(if reverse { reverse_loop(&curves)? } else { curves });
    }
    Ok(loops)
}

/// Reverse a loop's traversal: reverse the pcurve order AND each pcurve.
fn reverse_loop(curves: &[NurbsCurve]) -> Result<Vec<NurbsCurve>, String> {
    curves.iter().rev().map(|curve| curve.reversed()).collect()
}

/// Signed (u, v) area of one loop (Green's theorem over its pcurves).
/// `parameter_space_area` reads only the coedge pcurves, so any surface serves.
fn loop_signed_area(surface: &NurbsSurface, loop_record: &LoopRecord) -> Result<f64, String> {
    let face = FaceRecord {
        id: 0,
        surface: surface.clone(),
        same_sense: true,
        loops: vec![loop_record.clone()],
        name: None,
    };
    crate::parameter_space_area(&face)
}


/// Context-bar applicability ([`crate::feature_pipeline::context_offer`]):
/// a selected face drives `face`.
pub fn context_applicable(probe: &crate::feature_pipeline::SelectionProbe) -> bool {
    probe.faces > 0
}

pub fn schema() -> serde_json::Value {
    serde_json::json!({
    "type": "THK",
    "shortName": "THK",
    "longName": "Thicken",
    "ribbonPath": "Home/Modeling/Thicken",
    "commandSize": "Compact",
    "displayBuilder": false,
    "inputParamsSchema": {
        "id": {
            "type": "string",
            "default_value": null,
            "hint": "Optional identifier for the thicken feature."
        },
        "face": {
            "type": "reference_selection",
            "label": "Faces",
            "selectionFilter": [
                "FACE"
            ],
            "multiple": true,
            "default_value": [],
            "hint": "Select one or more open faces to thicken into individual solids."
        },
        "consumeProfileSketch": {
            "type": "boolean",
            "appliesWhen": { "field": "face", "empty": false },
            "default_value": true,
            "hint": "Remove a picked sketch from the scene after thickening it. Turn off to keep it (a face of a solid is never removed)."
        },
        "distance": {
            "type": "number",
            "default_value": 1,
            "hint": "Signed thickness to apply along the face normals."
        }
    }
})
}

