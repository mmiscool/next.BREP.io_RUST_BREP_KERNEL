//! Rolling-ball edge blends, with optional taper through `radiusEnd`.
//!
//! Edge and face selections resolve to one solid and are blended together,
//! including shared convex corners. A selection across several bodies is refused by name.
//!
//! The result retains the target's name. Generated faces use the shared
//! `{featureID || 'F'}:BLEND:{edgeName}` naming scheme, with corner patches
//! under `{base}:CORNER:{adjacent edge names}`.

use crate::feature_pipeline::features::common;
use crate::feature_pipeline::{FeatureContext, FeatureRefusal, FeatureResult};
use crate::{KernelRefusal, KernelStage};

pub fn execute(ctx: &FeatureContext) -> FeatureResult {
    match build(ctx) {
        Ok(result) => result,
        Err(error) => ctx.fail(error),
    }
}

fn build(ctx: &FeatureContext) -> Result<FeatureResult, FeatureRefusal> {
    // "Rim": RIDE rounds a concave edge whose ball cannot reach its floor
    // (the floor ends at a rim nearer than the ball's contact) with the ball
    // riding that rim; absent (a document saved before the option) or CLIP
    // keeps the outline clip, so no saved document changes shape. A new
    // fillet is seeded RIDE (the schema default). The choice holds for every
    // build below: the options call, the variable radius, the wrapped and
    // reseamed corners, the rerun along a tangent chain.
    if ride_rims(ctx) {
        brep_blend::fillet::with_ridden_rims(|| build_with_rim(ctx, crate::FilletRim::Ride))
    } else {
        brep_blend::fillet::with_clipped_rims(|| build_with_rim(ctx, crate::FilletRim::Clip))
    }
}

fn build_with_rim(ctx: &FeatureContext, rim: crate::FilletRim) -> Result<FeatureResult, FeatureRefusal> {
    // The blend notes before any build of this fillet: an adaptive build takes back what the
    // builds that refused recorded.
    let notes_mark = brep_blend::blend::blend_notes_mark();
    let selection = common::resolve_blend_selection(ctx)?;
    let mut result = FeatureResult::empty(ctx.id.clone(), ctx.feature_type.clone());
    result.unresolved = selection.unresolved;

    // A cross-solid selection is refused by name, as Chamfer refuses it.
    if selection.multi_solid {
        return Err("fillet: the selected edges belong to more than one body; pick the edges of one body and give each other body a fillet of its own".into());
    }
    // A selection in which NOTHING resolves is refused by name.  Until
    // 2026-09-26 the misses rode along in `unresolved` and the feature
    // returned success for a document that blended no edge at all
    // (`Box_PY|Box_NZ[0]`, the faces in the wrong order, on the through-hole
    // case document): a no-op reported as a result.  A selection in which SOME
    // names resolve still blends those and reports the misses — that is the
    // engine's contract (rule 1: a miss is recorded in `unresolved`, annotated
    // with the name that replaced it, never a no-op with no signal), and two
    // reported documents rely on it: the 2026-09-10 mouth-over-wall and
    // collapsed-fillet reports both select `Box_PY|Box_PZ[0]`, which their own
    // r = 18 blend consumed, beside the live mouth edge.  Whether that partial
    // should refuse too is a contract question, not this feature's alone.
    let Some(mut target) = selection.target else {
        if result.unresolved.is_empty() {
            return Ok(result);
        }
        let mut refused = ctx.fail(unresolved_refusal("fillet", ctx.scene, &result.unresolved));
        refused.unresolved = result.unresolved;
        return Ok(refused);
    };
    // The feature proceeds on the references that resolved: a miss is
    // reported as a typed partial fulfilment beside `unresolved`, never
    // silently (the engine annotates both with the rename hint).
    result.note_partial_resolution(&common::reference_names(ctx.param("edges")));

    // A picked SEAM (an edge with the same face on both sides: the line
    // where a cylinder's surface closes on itself) has no corner to round.
    // It is skipped with a note, and the rest of the selection is blended;
    // before 2026-11-16 the blend refused the whole selection ("edge borders
    // 1 faces") over the seam a user picked with the cylinder's edges.
    let seams = drop_seam_edges(&mut target)?;
    if !seams.is_empty() {
        result.notes.push(format!(
            "Fillet: {} closes a face on itself (a seam, not a corner) and was skipped",
            seams.join(", ")
        ));
        if target.edge_points.is_empty() {
            return Ok(result);
        }
    }

    // A picked FACE means the corners along its boundary. A boundary edge
    // where the face runs on smoothly into its neighbour (tangent along its
    // whole length: a plane leaving a round, or a shelled body's offset of
    // one) has no corner, and the blend refused the whole selection over it
    // ("dihedral angle too degenerate"). Such an edge is skipped with a note.
    // An edge picked by name is never skipped.
    let smooth = drop_smooth_face_edges(&mut target)?;
    if !smooth.is_empty() {
        if target.edge_points.is_empty() {
            let refusal = KernelRefusal::input(
                KernelStage::Collect,
                "smooth_face_edges",
                format!(
                    "fillet: every edge of the picked face{} meets its neighbour smoothly ({}), so there is no corner to round",
                    if smooth.len() == 1 { "" } else { "s" },
                    smooth.join(", ")
                ),
            );
            return Ok(ctx.fail(refusal));
        }
        result.notes.push(format!(
            "Fillet: {} {} a picked face smoothly into its neighbour (no corner to round) and {} skipped",
            smooth.join(", "),
            if smooth.len() == 1 { "joins" } else { "join" },
            if smooth.len() == 1 { "was" } else { "were" },
        ));
    }

    let radius = ctx.number("radius")?;
    // A non-positive / non-finite radius is a soft no-op.
    if !(radius.is_finite() && radius > 0.0) {
        return Ok(result);
    }

    // `radiusEnd > 0 && |radiusEnd − radius| > 1e-9` selects the VARIABLE
    // (tapered) fillet.
    let taper = common::optional_number(ctx, "radiusEnd")?
        .filter(|value| value.is_finite() && *value > 0.0 && (*value - radius).abs() > 1e-9);

    // "Follow tangent": every edge picked AS AN EDGE grows to its whole G1
    // tangent chain on the solid (a picked face, without the marker below,
    // keeps meaning its own boundary edges), derived
    // afresh on every run from the resolved references, so replay re-reads
    // it by name and never stores it. A key the document does not carry
    // reads as OFF: documents written before the option exist are unchanged;
    // a new feature takes the schema's `true`.
    //
    // A fillet made since the `faceTangentChains` marker exists (the schema
    // default; no form draws it) grows a picked FACE's boundary edges the same
    // way, so a face whose edge runs on tangentially past the face's corner
    // rounds the whole run. A walked edge along which the faces meet smoothly
    // has no corner and is not added. A saved fillet without the marker keeps
    // its face picks to their own edges.
    let faces_follow = follow_tangent(ctx) && face_tangent_chains(ctx);
    let (followed, smooth_walked) = if follow_tangent(ctx) { follow_tangent_chains(&mut target, faces_follow)? } else { (Vec::new(), Vec::new()) };
    if !smooth_walked.is_empty() {
        result.notes.push(format!(
            "Fillet: {} {} a picked face's tangent chain smoothly (no corner to round) and {} not added",
            smooth_walked.join(", "),
            if smooth_walked.len() == 1 { "continues" } else { "continue" },
            if smooth_walked.len() == 1 { "was" } else { "were" },
        ));
    }
    report_followed(ctx, &mut result, followed);

    // Names parallel the sampled edge points; the base also names corner patches.
    let blend_base = common::blend_face_base(&ctx.id);
    let blend_names: Vec<String> = target
        .edge_names
        .iter()
        .map(|edge_name| common::blend_face_name(&ctx.id, edge_name))
        .collect();
    // "Corners": MITRE meets two fillets over an unselected sharp edge in a
    // seam; the build runs inside the blend's mitre scope, which wins over
    // "Wrap sharp corners" and never returns a rolled corner instead.
    let mitre = mitre_corners(ctx);
    let build_plain = || crate::with_registered_solid_typed(target.handle, |solid| match taper {
        Some(radius_end) => crate::fillet_edges_variable(
            solid,
            &target.edge_points,
            Some(&blend_names),
            &[(0.0, radius), (1.0, radius_end)],
            false,
            Some(&blend_base),
        ),
        // Through the options call, so a sliver the round swallows is healed
        // where the plain build refuses (`fillet_edges_with_options`). The
        // chains are already followed above as the option asks, and the
        // pinch keeps its ridge: users get what they got, plus that heal.
        None => crate::fillet_edges_with_options(
            solid,
            &target.edge_points,
            Some(&blend_names),
            radius,
            crate::FilletOptions { follow_tangent_chains: false, refuse_pinch: false, rim, ..Default::default() },
            Some(&blend_base),
        ),
    })
    // The blend's refusal keeps its class through the feature's wrap.
    .map_err(|error| error.with_message(|error| format!("fillet failed: {error}")));
    // "Wrap sharp corners": the build runs with the ball rolled round each
    // unselected sharp edge two selected concave blends meet over on a curved
    // shared face. It must never do worse than the option off: when a corner
    // it took up could not be closed (a refusal, or a body the acceptance
    // rejected, which sends the ladder on to another composition), or the
    // build failed, the selection is built again without it and a note says so.
    let build_blend = || if mitre { brep_blend::blend::with_mitre_sharp_corners(&build_plain) } else { build_plain() };
    let blended = if wrap_corners(ctx) && !mitre {
        let (wrapped, outcome) = brep_blend::blend::with_wrap_sharp_corners(build_blend);
        // A closure built on a body some later stage threw away counts in
        // `outcome.wrapped`; the returned body must carry one itself.
        let carries = |body: &crate::BrepSolid| {
            brep_blend::blend::body_carries_wrapped_corner(body, &outcome, 1e-9 * (1.0 + crate::solid_scale(body)))
        };
        if outcome.candidates == 0 || (outcome.failed == 0 && wrapped.as_ref().is_ok_and(carries)) {
            // A document that a later feature built on this selection's sharp
            // seam (a second fillet picking the miter between two of these
            // blends, saved while that corner could not be wrapped) keeps the
            // seam: wrapping would remove the edge the later feature names.
            let kept = wrapped.as_ref().map(|body| seams_named_later(ctx, &target.edge_names, body)).unwrap_or_default();
            if kept.is_empty() {
                wrapped
            } else {
                result.notes.push(format!(
                    "Wrap sharp corners: a later feature references {}, the sharp seam wrapping would remove, so the fillet was built without the option; remove that reference to wrap the corner",
                    kept.join(", ")
                ));
                build_blend()
            }
        } else if let Some(body) = taper
            .is_none()
            .then(|| {
                // A corner that could
                // not be wrapped because a periodic support's seam vertex
                // stands in its reach is wrapped on the body with that seam
                // moved (the sphere-cylinder report at r >= 1.5).
                crate::with_registered_solid_typed(target.handle, |solid| {
                    Ok::<_, crate::KernelRefusal>(brep_blend::fillet::wrapped_round_reseamed(
                        solid,
                        &target.edge_points,
                        Some(&blend_names),
                        radius,
                        Some(&blend_base),
                    ))
                })
                .ok()
                .flatten()
            })
            .flatten()
            .filter(|(body, _)| seams_named_later(ctx, &target.edge_names, body).is_empty())
        {
            Ok(body.0)
        } else {
            result.notes.push(
                "Wrap sharp corners: a sharp-edge corner of this selection could not be wrapped, so the fillet was built without the option"
                    .to_string(),
            );
            build_blend()
        }
    } else {
        build_blend()
    };
    let blended = match blended {
        Ok(blended) => blended,
        Err(refusal) => {
            // A constant-radius selection that ends inside a tangent chain
            // and refused is rerun ONCE along the open chain; the plain
            // refusal stands unless that rerun builds.
            let along = || along_tangent_chain(ctx, &target, radius, &blend_base);
            let rerun = if taper.is_some() {
                None
            } else if mitre {
                brep_blend::blend::with_mitre_sharp_corners(along)
            } else {
                along()
            };
            let Some((blended, extended)) = rerun else {
                // "Adaptive radius": the selection is built anyway, with the
                // radius reduced (or the edge left sharp) where it must be,
                // each reduction a note on the feature. Only a constant
                // radius, and never for a caller error.
                if adaptive_radius(ctx) && taper.is_none() && crate::fillet_adaptive::answers(&refusal) {
                    let round = |base: &crate::BrepSolid, points: &[crate::Vec3], names: Option<&[String]>, r: f64| {
                        let plain = || crate::fillet_edges_with_options(
                            base,
                            points,
                            names,
                            r,
                            crate::FilletOptions { follow_tangent_chains: false, refuse_pinch: false, rim, ..Default::default() },
                            Some(&blend_base),
                        );
                        if mitre { brep_blend::blend::with_mitre_sharp_corners(plain) } else { plain() }
                    };
                    let adapted = crate::with_registered_solid_typed(target.handle, |solid| {
                        Ok::<_, crate::KernelRefusal>(crate::fillet_adaptive::adaptive_round(solid, &target.edge_points, Some(&blend_names), Some(&target.edge_names), radius, notes_mark, &refusal, &round))
                    });
                    match adapted {
                        Ok(Some(Ok(blended))) => {
                            common::note_flat_caps(&mut result, &target, &blend_names, &blended, "Fillet", "round");
                            result.added.push(common::register_added(blended, &target.name));
                            result.removed.push(target.name);
                            return Ok(result);
                        }
                        Ok(Some(Err(unbuilt))) => return Err(unbuilt.into()),
                        _ => {}
                    }
                }
                return Err(refusal.into());
            };
            let requested = common::reference_names(ctx.param("edges"));
            let fulfilment = result.fulfilment.get_or_insert_with(|| crate::feature_pipeline::Fulfilment {
                applied: requested.clone(),
                requested,
                ..Default::default()
            });
            fulfilment.extended = extended;
            blended
        }
    };

    common::note_flat_caps(&mut result, &target, &blend_names, &blended, "Fillet", "round");
    result.added.push(common::register_added(blended, &target.name));
    result.removed.push(target.name);
    Ok(result)
}

/// The `adaptiveRadius` input: on unless explicitly `false`, so a fillet
/// saved before the option builds with it on too. It acts only after the
/// fillet has refused, so a fillet that builds is unchanged.
fn adaptive_radius(ctx: &FeatureContext) -> bool {
    ctx.param("adaptiveRadius").and_then(|value| value.as_bool()).unwrap_or(true)
}

/// The `wrapCorners` input: only an explicit `true` turns it on.
fn wrap_corners(ctx: &FeatureContext) -> bool {
    ctx.param("wrapCorners").and_then(|value| value.as_bool()).unwrap_or(false)
}

/// The `rim` input: only an explicit `RIDE` asks for the ridden rim; absent
/// (a document saved before the option) or `CLIP` is the outline clip.
fn ride_rims(ctx: &FeatureContext) -> bool {
    ctx.param("rim").and_then(|value| value.as_str()).is_some_and(|rim| rim.eq_ignore_ascii_case("RIDE"))
}

/// The `cornerStyle` input: only an explicit `MITRE` asks for mitres; absent
/// (a document saved before the option) or `ROLLED` is the rolled corner.
fn mitre_corners(ctx: &FeatureContext) -> bool {
    ctx.param("cornerStyle").and_then(|value| value.as_str()).is_some_and(|style| style.eq_ignore_ascii_case("MITRE"))
}

/// A fillet descriptor with "Wrap sharp corners" on: the history walk hands
/// it the later references to its own blend faces and edges.
pub(crate) fn wraps_corners(descriptor: &crate::feature_pipeline::FeatureDescriptor) -> bool {
    matches!(descriptor.feature_type.as_str(), "F" | "FILLET")
        && descriptor.input_params.get("wrapCorners").and_then(|value| value.as_bool()).unwrap_or(false)
        && !descriptor.input_params.get("cornerStyle").and_then(|value| value.as_str()).is_some_and(|style| style.eq_ignore_ascii_case("MITRE"))
}

/// The later references (`ctx.later_inputs`) that name the seam between two
/// of this selection's blends where `wrapped` carries the corner patch that
/// replaced it: `{base}:CORNER:{a}+{b}` stands where the miter edge
/// `{base}:{a}|{base}:{b}[k]` (either order) would be.
fn seams_named_later(ctx: &FeatureContext, edge_names: &[String], wrapped: &crate::BrepSolid) -> Vec<String> {
    let Some(later) = ctx.later_inputs.filter(|later| !later.is_empty()) else { return Vec::new() };
    let base = common::blend_face_base(&ctx.id);
    let faces: std::collections::HashSet<&str> =
        wrapped.shells.iter().flat_map(|shell| &shell.faces).filter_map(|face| face.name.as_deref()).collect();
    let mut kept = Vec::new();
    for (i, a) in edge_names.iter().enumerate() {
        for b in &edge_names[i + 1..] {
            if !faces.contains(format!("{base}:CORNER:{a}+{b}").as_str()) && !faces.contains(format!("{base}:CORNER:{b}+{a}").as_str()) {
                continue;
            }
            let (fa, fb) = (common::blend_face_name(&ctx.id, a), common::blend_face_name(&ctx.id, b));
            let seams = [format!("{fa}|{fb}["), format!("{fb}|{fa}[")];
            // Exactly the edge's name, `…[k]` with nothing after it, as a
            // reference spells it.
            let is_seam = |name: &str| {
                seams.iter().any(|seam| {
                    name.strip_prefix(seam.as_str()).and_then(|rest| rest.strip_suffix(']')).is_some_and(|index| {
                        !index.is_empty() && index.bytes().all(|byte| byte.is_ascii_digit())
                    })
                })
            };
            kept.extend(later.iter().filter(|name| is_seam(name)).cloned());
        }
    }
    kept.sort();
    kept.dedup();
    kept
}

/// The edges Follow tangent added, listed on the feature.
pub(super) fn report_followed(ctx: &FeatureContext, result: &mut FeatureResult, followed: Vec<String>) {
    if followed.is_empty() {
        return;
    }
    let requested = common::reference_names(ctx.param("edges"));
    let fulfilment = result.fulfilment.get_or_insert_with(|| crate::feature_pipeline::Fulfilment {
        applied: requested.clone(),
        requested,
        ..Default::default()
    });
    fulfilment.followed = followed;
}

/// The `followTangent` input: only an explicit `true` turns it on.
pub(super) fn follow_tangent(ctx: &FeatureContext) -> bool {
    ctx.param("followTangent").and_then(|value| value.as_bool()).unwrap_or(false)
}

/// The `faceTangentChains` marker, read RAW: only an explicit `true` (every
/// fillet made since the marker exists, by its schema default) lets a picked
/// face's edges follow their tangent chains; a fillet saved before reads off.
fn face_tangent_chains(ctx: &FeatureContext) -> bool {
    ctx.param("faceTangentChains").and_then(|value| value.as_bool()).unwrap_or(false)
}

/// The fillet's always-hidden params: `faceTangentChains` is a marker, never
/// drawn, so editing a fillet saved without it never writes it.
pub fn hidden_params(_values: &serde_json::Value) -> Vec<&'static str> {
    vec!["faceTangentChains"]
}

/// Remove the target's seam edges (the same face on both sides), returning
/// their names.
fn drop_seam_edges(target: &mut common::BlendTarget) -> Result<Vec<String>, FeatureRefusal> {
    let seams: Vec<u64> = crate::with_registered_solid_str(target.handle, |solid| {
        Ok(target
            .edge_ids
            .iter()
            .copied()
            .filter(|edge_id| {
                let mut faces = solid
                    .shells
                    .iter()
                    .flat_map(|shell| &shell.faces)
                    .filter(|face| face.loops.iter().any(|lp| lp.coedges.iter().any(|coedge| coedge.edge_id == *edge_id)));
                let uses: usize = solid
                    .shells
                    .iter()
                    .flat_map(|shell| &shell.faces)
                    .flat_map(|face| &face.loops)
                    .flat_map(|lp| &lp.coedges)
                    .filter(|coedge| coedge.edge_id == *edge_id)
                    .count();
                faces.next().is_some() && faces.next().is_none() && uses == 2
            })
            .collect())
    })
    .map_err(|error| KernelRefusal::internal(KernelStage::Collect, "seam_edges", error))?;
    let mut names = Vec::new();
    let mut index = 0;
    while index < target.edge_ids.len() {
        if seams.contains(&target.edge_ids[index]) {
            let id = target.edge_ids.remove(index);
            target.edge_points.remove(index);
            names.push(target.edge_names.remove(index));
            target.picked_edge_ids.retain(|picked| *picked != id);
        } else {
            index += 1;
        }
    }
    Ok(names)
}

/// Remove the edges a picked face contributed (not picked by name) along
/// which the two faces meet smoothly, returning their names. Smooth means the
/// dihedral scan read every station and each is within the blend's own
/// degenerate-angle bar (1e-6 rad) of flat; an edge the scan cannot read, or
/// one that creases anywhere, stays in the selection.
fn drop_smooth_face_edges(target: &mut common::BlendTarget) -> Result<Vec<String>, FeatureRefusal> {
    const FLAT: f64 = 1e-6;
    let smooth: Vec<u64> = crate::with_registered_solid_str(target.handle, |solid| {
        Ok(target
            .edge_ids
            .iter()
            .copied()
            .filter(|edge_id| !target.picked_edge_ids.contains(edge_id))
            .filter(|edge_id| {
                brep_blend::fillet::scan_dihedral(solid, *edge_id).is_ok_and(|profile| {
                    let pi = std::f64::consts::PI;
                    profile.samples == brep_blend::fillet::DIHEDRAL_SCAN_STATIONS
                        && profile.min_angle >= pi - FLAT
                        && profile.max_angle <= pi + FLAT
                })
            })
            .collect())
    })
    .map_err(|error| KernelRefusal::internal(KernelStage::Collect, "smooth_face_edges", error))?;
    let mut names = Vec::new();
    let mut index = 0;
    while index < target.edge_ids.len() {
        if smooth.contains(&target.edge_ids[index]) {
            target.edge_ids.remove(index);
            target.edge_points.remove(index);
            names.push(target.edge_names.remove(index));
        } else {
            index += 1;
        }
    }
    Ok(names)
}

/// Append the tangent-chain edges of `target`'s edge picks (with
/// `faces_follow`, of every selected edge, a picked face's included) to it,
/// keeping its points, names and ids parallel; returns the added edges' names
/// and, with `faces_follow`, the names of walked edges left out because their
/// faces meet smoothly. An edge a picked face already gathered is not added
/// twice: the walk treats every selected edge as taken.
pub(super) fn follow_tangent_chains(target: &mut common::BlendTarget, faces_follow: bool) -> Result<(Vec<String>, Vec<String>), FeatureRefusal> {
    const FLAT: f64 = 1e-6;
    let seeds = if faces_follow { target.edge_ids.clone() } else { target.picked_edge_ids.clone() };
    let (expansion, smooth) = crate::with_registered_solid_str(target.handle, |solid| {
        let expansion = common::tangent_chain_expansion(solid, &seeds, &target.edge_ids)?;
        // With face seeds, a walked edge whose faces meet smoothly (the
        // same test as a picked face's own smooth edges) is not a corner.
        let smooth: Vec<u64> = if faces_follow {
            expansion
                .iter()
                .map(|(id, _, _)| *id)
                .filter(|id| {
                    brep_blend::fillet::scan_dihedral(solid, *id).is_ok_and(|profile| {
                        let pi = std::f64::consts::PI;
                        profile.samples == brep_blend::fillet::DIHEDRAL_SCAN_STATIONS
                            && profile.min_angle >= pi - FLAT
                            && profile.max_angle <= pi + FLAT
                    })
                })
                .collect()
        } else {
            Vec::new()
        };
        Ok((expansion, smooth))
    })
    .map_err(|error| KernelRefusal::internal(KernelStage::Collect, "tangent_chain", error))?;
    let mut added = Vec::with_capacity(expansion.len());
    let mut skipped = Vec::new();
    for (id, point, name) in expansion {
        if smooth.contains(&id) {
            skipped.push(name);
            continue;
        }
        target.edge_ids.push(id);
        target.edge_points.push(point);
        target.edge_names.push(name.clone());
        added.push(name);
    }
    Ok((added, skipped))
}

/// The fallback for a selection that refused while ending inside a tangent
/// chain: the same blend with the chain's unselected edges added
/// (`common::open_tangent_chain_extension`). `None` when no selected edge
/// runs on into one, or when the rerun refuses too; otherwise the body and
/// the added edges' names.
fn along_tangent_chain(
    ctx: &FeatureContext,
    target: &common::BlendTarget,
    radius: f64,
    blend_base: &str,
) -> Option<(crate::BrepSolid, Vec<String>)> {
    crate::with_registered_solid_typed(target.handle, |solid| {
        let extension = common::open_tangent_chain_extension(solid, &target.edge_ids)
            .map_err(|error| KernelRefusal::internal(KernelStage::Collect, "tangent_chain", error))?;
        if extension.is_empty() {
            return Err(KernelRefusal::internal(KernelStage::Collect, "tangent_chain", "no tangent continuation"));
        }
        let mut points = target.edge_points.clone();
        let mut names: Vec<String> = target.edge_names.iter().map(|name| common::blend_face_name(&ctx.id, name)).collect();
        let mut extended = Vec::with_capacity(extension.len());
        for (_, point, name) in extension {
            points.push(point);
            names.push(common::blend_face_name(&ctx.id, &name));
            extended.push(name);
        }
        crate::fillet_edges(solid, &points, Some(&names), radius, false, Some(blend_base)).map(|body| (body, extended))
    })
    .ok()
}

/// The refusal for a blend selection none of whose references resolve on
/// the model, shared with the chamfer feature: an invalid input, class
/// `unresolved_reference`, typed at the feature boundary.
pub(super) fn unresolved_refusal(feature: &str, scene: &crate::feature_pipeline::SceneMap, unresolved: &[String]) -> KernelRefusal {
    let names: Vec<String> = unresolved
        .iter()
        .map(|name| match crate::feature_pipeline::candidates_of_today(scene, name) {
            Some(today) => format!("`{name}`: {today}"),
            None => format!("`{name}`"),
        })
        .collect();
    KernelRefusal::input(
        KernelStage::Collect,
        "unresolved_reference",
        format!(
            "{feature}: none of the {} selected reference{} resolves on this model ({}); a blend \
             of nothing is not a result, so the selection is refused; pick {} again",
            unresolved.len(),
            if unresolved.len() == 1 { "" } else { "s" },
            names.join(", "),
            if unresolved.len() == 1 { "the edge" } else { "the edges" },
        ),
    )
}

/// Context-bar applicability ([`crate::feature_pipeline::context_offer`]):
/// selected faces/edges drive `edges`.
pub fn context_applicable(probe: &crate::feature_pipeline::SelectionProbe) -> bool {
    probe.faces > 0 || probe.edges > 0
}

pub fn schema() -> serde_json::Value {
    serde_json::json!({
    "type": "F",
    "shortName": "F",
    "longName": "Fillet",
    "ribbonPath": "Home/Blend/Fillet",
    "commandSize": "Compact",
    "displayBuilder": false,
    "inputParamsSchema": {
        "id": {
            "type": "string",
            "default_value": null,
            "hint": "unique identifier for the fillet feature"
        },
        "edges": {
            "type": "reference_selection",
            "selectionFilter": [
                "FACE",
                "EDGE"
            ],
            "timestampDependency": "parentSolid",
            "multiple": true,
            "default_value": null,
            "hint": "Select faces (or an edge) to fillet along shared edges"
        },
        "radius": {
            "type": "number",
            "step": 0.1,
            "default_value": 1,
            "hint": "Fillet radius"
        },
        "radiusEnd": {
            "type": "number",
            "step": 0.1,
            "default_value": 0,
            "hint": "Optional end radius for a VARIABLE (tapered) fillet. 0 = constant radius. When > 0 and different from radius, each selected edge tapers from radius at its start to this value at its end (kernel-exact path; corners are not rounded in variable mode)."
        },
        "followTangent": {
            "type": "boolean",
            "default_value": true,
            "label": "Follow tangent",
            "hint": "Grow each selected edge, and each edge of a selected face, to its whole tangent (G1) chain: pick one edge of a rounded rectangle and the fillet runs around the whole loop. An edge along which the faces meet smoothly is not added. A chain stops at a sharp corner and at a vertex where more than one edge continues it tangentially. The added edges are listed on the feature. New fillets start with it on; a fillet saved before the option existed reads as off, and in one saved before December 2026 a selected face's edges are not grown."
        },
        "adaptiveRadius": {
            "type": "boolean",
            "default_value": true,
            "label": "Adaptive radius (never fail)",
            "hint": "Where the fillet cannot be built at its radius, build it anyway: the edges (joined runs of edges) that cannot take the radius are rounded at a smaller one, or left sharp where no smaller radius builds, and the feature lists each reduction; where no edge takes any radius, the feature fails. A fillet that builds at its radius is unchanged. Constant radius only; a variable (tapered) fillet still fails. Off: the fillet fails where its radius does not fit."
        },
        "faceTangentChains": {
            "type": "boolean",
            "default_value": true,
            "hint": "Marker, never drawn: a fillet made since it exists lets Follow tangent grow a picked face's boundary edges to their tangent chains as well. A fillet saved before reads as off, so its face picks keep meaning their own edges."
        },
        "wrapCorners": {
            "type": "boolean",
            "appliesWhen": { "field": "cornerStyle", "isNot": ["MITRE"] },
            "default_value": false,
            "label": "Wrap sharp corners",
            "hint": "Where two selected inside (concave) fillets meet over an unselected sharp outside edge on a curved face (a round boss standing across a block's edge), roll the fillet round that edge instead of meeting in a sharp seam: the corner is closed by the surface the rolling ball sweeps while it stays on the curved face and pivots on the sharp edge. Off by default, which keeps the sharp seam. When a corner cannot be wrapped the fillet is built without the option and a note says so."
        },
        "cornerStyle": {
            "type": "options",
            "options": [
                "ROLLED",
                "MITRE"
            ],
            "default_value": "ROLLED",
            "label": "Corners",
            "hint": "How two selected fillets close where they meet over an unselected sharp edge of the other kind: the foot of a boss with corners, the rim of a pocket with corners. ROLLED (the default) rolls the ball round that edge, a smooth corner tangent to both fillets (on a curved face only with Wrap sharp corners on). MITRE runs the two fillets on until they meet in a sharp seam down to the edge, as most CAD systems do; it overrides Wrap sharp corners, and a corner that cannot be mitred fails the fillet rather than being rolled (with Adaptive radius on, the fillet is then built at a smaller radius). The two differ only inside the corner."
        },
        "rim": {
            "type": "options",
            "options": [
                "CLIP",
                "RIDE"
            ],
            "default_value": "RIDE",
            "label": "Rim",
            "hint": "An inside (concave) fillet whose ball cannot reach the floor it would rest on, because the floor ends at an outside edge nearer the wall than the fillet's contact (a wall standing back from a ledge's front edge by less than the radius; a boss on a disc whose ledge is narrower than the fillet). CLIP rolls the ball on the floor's extension and cuts the fill at that edge's face, as some CAD systems do; it leaves a band of that face standing above the ledge. RIDE (the default for a new fillet) rests the ball on the wall and on that edge, so the fill meets the edge itself. A fillet saved before the option reads as CLIP. RIDE is built where the floor's edge runs parallel to the fillet (or round the same axis); elsewhere the fillet is built as with CLIP."
        }
    }
})
}

