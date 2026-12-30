//! IMPORT3D — Import 3D Model (STEP). Ported from the retired `Import3dModelFeature`.
//!
//! Three headless sources, tried in order:
//! 0. **`inputParams.nativeBrep`** — a native [`crate::snapshot_solids`] payload
//!    (`io/snapshot.rs`): the exact solids of an earlier import, already carrying their final
//!    IMPORT3D names. Tried FIRST and EXCLUSIVE — a feature carrying it must not also carry
//!    `stepText`/`igesText`/`xtText`/`xtBinary`/`opencascadeBrepText` (an error, not a precedence
//!    puzzle). The solids register VERBATIM under their stored names: re-deriving them would break
//!    every scene-metadata record and every constraint keyed to a face name. This is the lane a
//!    STEP-assembly part document rides on, and the reason the snapshot container is a DURABLE
//!    format, not a cache (§6 there, and the `io/snapshot.rs` module doc).
//! 1. **`inputParams.stepText`** — the raw ISO-10303-21 document, baked in by the
//!    toolbar Import lane ([`crate`]'s host: `EngineState::import_step_feature`).
//!    Runs the exact Rust STEP importer
//!    ([`crate::import_step_with_appearance`] — the colour-carrying form).
//! 2. **`persistentData.importCache`** (`kind == "step-brep"`) — SUPERSEDED by
//!    `nativeBrep`. The JS-era persisted EXACT BREP records of a previous import
//!    (`serializeBrepSolid` was the serde `BrepSolid` JSON, so records deserialize
//!    directly) — verbose and unversioned. NOTHING in the Rust tree writes it; the
//!    reader stays only so a JS-era saved model still opens. New payloads go in
//!    `nativeBrep`.
//!
//! Name fidelity (contract rule 2, byte-matching `Import3dModelFeature`):
//! - Body names (`importedSolidNames`): a single body keeps the feature name;
//!   several get `{feature}_SOLID_{N}` with N 1-based, zero-padded to
//!   `max(2, digits(count))`.
//! - Faces (`importedBodyFaceNames` / the single-body fallback): a MULTI-body
//!   import names EVERY face `{bodyName}_Face_{f}` positionally (shell/face
//!   order) so faces stay unique across bodies; a SINGLE body prepends the
//!   (unique) feature name — `{feature}_{stepName}`, or `{feature}_Face_{f}` where
//!   the STEP file left the face unnamed — so two separate imports never share a
//!   face name (the cross-solid name-uniqueness guard's collision class). Edge
//!   names re-derive from the face names, so the derived edges are namespaced too.
//!
//! COLOUR rides the same names. What a STEP file's presentation entities assign
//! (`io/step_import/styles.rs`) is stamped here as a `{"color": "#RRGGBB"}`
//! scene-metadata record on the FINAL body/face names — see `io/appearance.rs`
//! for the convention, [`stamp_appearance`] for the write, and
//! [`native_import_payload_with_appearance`] for the lane that seals it into a
//! part payload. The stamp is a NON-overwriting merge, so a colour edited in the
//! caller's info panel survives a history replay.
//!
//! ONE convention, ONE implementation: [`stamp_imported_names`] holds it, and
//! every lane that names imported bodies goes through it — the live import lanes
//! (via [`add_named_bodies`]) and the payload encoder [`native_import_payload`].
//! Names are stamped ONCE, at import, and then frozen in the payload; a later
//! change here does NOT retro-rename already-imported parts, which is the point
//! (a constraint keyed to a face name survives reload).
//!
//! The failed-import base64 retry lane (`persistentData.failedImportFile`) is
//! not yet migrated — it errors loudly rather than silently skipping.

use crate::feature_pipeline::features::common;
use crate::feature_pipeline::{
    scene_metadata, FeatureContext, FeatureRefusal, FeatureResult,
};
use crate::{
    import_step_bodies, restore_solids, BodyAppearance, BrepSolid, ImportedColor,
    StepBodyError, COLOR_METADATA_KEY,
};

pub fn execute(ctx: &FeatureContext) -> FeatureResult {
    match build(ctx) {
        Ok(result) => result,
        Err(refusal) => ctx.fail(refusal),
    }
}

/// `FeatureRefusal`, not `String`: the STEP lane's shell-closure gate refuses a
/// body TYPED (`RefusalClass::UnsoundResult { defect: VectorArea }`,
/// `io/step_import/builder/closure.rs`), and the class has to reach
/// `FeatureResult::refusal` for the app to show it as more than text. Every
/// other failure here is still text, and `?` accepts both.
fn build(ctx: &FeatureContext) -> Result<FeatureResult, FeatureRefusal> {
    let feature_name = if ctx.id.is_empty() {
        "IMPORT3D".to_string()
    } else {
        ctx.id.clone()
    };

    // 0. Native payload — the exact solids of an earlier import, names frozen in.
    //    EXCLUSIVE by design (see the module doc): a document carrying both this
    //    and a text source is malformed, and answering it with a precedence rule
    //    would silently drop one of the two. Keyed on PRESENCE, not on a
    //    successful `as_str`, so a non-string `nativeBrep` errors here instead of
    //    falling through to a different source.
    if let Some(native) = ctx.param("nativeBrep").filter(|value| !value.is_null()) {
        if ["stepText", "igesText", "xtText", "xtBinary", "opencascadeBrepText"].iter().any(|key| ctx.param(key).is_some()) {
            return Err(
                "import3d: `nativeBrep` is exclusive — a feature carrying it must not also carry `stepText`/`igesText`/`xtText`/`xtBinary`/`opencascadeBrepText`"
                    .into(),
            );
        }
        let payload = native
            .as_str()
            .ok_or("import3d: param `nativeBrep` must be a base64 snapshot string")?;
        return Ok(restore_native_bodies(ctx, payload)?);
    }

    // 1. Fresh STEP text (baked into `stepText` by the toolbar Import lane).
    if let Some(step_text) = ctx.param("stepText").and_then(|v| v.as_str()) {
        if step_text.contains("ISO-10303-21") {
            // The ball faces as they were chosen when the import was made.
            let read = match ctx.param(crate::BALL_HOLDS_PARAM).filter(|holds| !holds.is_null()) {
                Some(holds) => crate::import_step_bodies_as_chosen(step_text, holds),
                None => import_step_bodies(step_text),
            };
            let imported = read.map_err(|error| match error {
                StepBodyError::Text(text) => {
                    FeatureRefusal::Text(format!("import3d: STEP import failed: {text}"))
                }
                StepBodyError::Refused(refusal) => FeatureRefusal::Typed(
                    refusal.with_message(|message| format!("import3d: STEP import refused: {message}")),
                ),
            })?;
            if imported.solids.is_empty() {
                return Err("import3d: STEP file contained no importable solids".into());
            }
            let mut result = add_named_bodies_with(
                ctx, imported.solids, &imported.appearances, imported.approximations, &feature_name,
            );
            result.notes.extend(imported.edge_replacement_notice);
            result.notes.extend(imported.missing_body_notice);
            result.notes.extend(imported.placement_notice);
            return Ok(result);
        }
        return Err(
            "import3d: only STEP (ISO-10303-21) files are supported (STL/3MF mesh import was removed)"
                .into(),
        );
    }

    // 1b. Fresh IGES text (baked into `igesText` by the toolbar Import lane).
    if let Some(iges_text) = ctx.param("igesText").and_then(|v| v.as_str()) {
        // The file's colours (314 or the directory colour number) are stamped
        // as the STEP branch stamps its styled colours.
        // The feature has no channel for diagnostics: the lean build.
        let report = crate::import_iges_bodies(iges_text)
            .map_err(|error| format!("import3d: IGES import failed: {error}"))?;
        if report.solids.is_empty() {
            return Err("import3d: IGES file contained no importable solids".into());
        }
        return Ok(add_named_bodies_with(ctx, report.solids, &report.appearances, report.approximations, &feature_name));
    }

    // 1c. Fresh Parasolid text (baked into `xtText` by the toolbar Import lane).
    if let Some(xt_text) = ctx.param("xtText").and_then(|v| v.as_str()) {
        let report = crate::parasolid::import_parasolid_bodies(xt_text)
            .map_err(|error| format!("import3d: Parasolid import failed: {error}"))?;
        if report.solids.is_empty() {
            return Err("import3d: Parasolid file contained no importable solids".into());
        }
        return Ok(add_named_bodies_with(ctx, report.solids, &report.appearances, report.approximations, &feature_name));
    }

    // 1d. Fresh binary Parasolid (`.x_b`, or the body partition a SolidWorks
    //     part embeds), as base64 in `xtBinary`.
    if let Some(encoded) = ctx.param("xtBinary").filter(|value| !value.is_null()) {
        let encoded = encoded.as_str().ok_or("import3d: param `xtBinary` must be a base64 string")?;
        let bytes = crate::snapshot::base64_decode(encoded)
            .map_err(|error| format!("import3d: param `xtBinary` is not base64: {}", error.trim_start_matches("snapshot: ")))?;
        let report = crate::parasolid::import_parasolid_bytes_bodies(&bytes)
            .map_err(|error| format!("import3d: Parasolid import failed: {error}"))?;
        if report.solids.is_empty() {
            return Err("import3d: Parasolid file contained no importable solids".into());
        }
        return Ok(add_named_bodies_with(ctx, report.solids, &report.appearances, report.approximations, &feature_name));
    }

    // 1e. Fresh OpenCASCADE BRep text (`.brep`, `.brp`). The format carries no
    //     names or colours, so the bodies take the feature's.
    if let Some(text) = ctx.param("opencascadeBrepText").and_then(|v| v.as_str()) {
        let report = crate::opencascade_brep::import_opencascade_brep_report(text)
            .map_err(|error| format!("import3d: OpenCASCADE BRep import failed: {error}"))?;
        return Ok(add_named_bodies_with(ctx, report.solids, &[], report.approximations, &feature_name));
    }

    // 2. Persisted exact-BREP records from a previous import.
    let cache = ctx.persistent.get("importCache");
    if let Some(cache) = cache {
        let kind = cache.get("kind").and_then(|v| v.as_str()).unwrap_or("");
        if kind == "step-brep" {
            let records = cache
                .get("kernelSolidRecords")
                .and_then(|v| v.as_array())
                .ok_or("import3d: importCache has no kernelSolidRecords")?;
            let mut solids = Vec::with_capacity(records.len());
            for (index, record) in records.iter().enumerate() {
                let solid: BrepSolid = serde_json::from_value(record.clone()).map_err(|error| {
                    format!("import3d: kernel record {index} failed to deserialize: {error}")
                })?;
                solids.push(solid);
            }
            if solids.is_empty() {
                return Err("import3d: importCache is empty".into());
            }
            return Ok(add_named_bodies(ctx, solids, &[], &feature_name));
        }
        return Err(format!(
            "import3d: unsupported importCache kind '{kind}' (only 'step-brep')"
        )
        .into());
    }

    // A failed-import retry payload without a cache is a not-yet-migrated lane.
    if ctx.persistent.get("failedImportFile").is_some() {
        return Err(
            "import3d: the failed-import base64 retry lane is not yet migrated to the Rust pipeline"
                .into(),
        );
    }

    Err(
        "import3d: no model data (no `nativeBrep`/`stepText` param and no `importCache`)".into(),
    )
}

/// Restore a native payload and publish its solids as every feature does
/// ([`common::register_added`]) — the `nativeBrep` lane. The payload's face
/// names stay: its metadata records and the constraints on its faces are keyed
/// to them. Its edges are named by their faces, whatever it called them.
///
/// The payload's captured metadata records are merged back into the scene store
/// UN-namespaced, exactly as they were captured: an IMPORT3D feature is not a
/// component boundary, so there is no instance prefix to apply. The ACOMP lane
/// namespaces on insert if this document is later used as a part.
fn restore_native_bodies(ctx: &FeatureContext, payload: &str) -> Result<FeatureResult, String> {
    let restored = restore_solids(payload)
        .map_err(|error| format!("import3d: native payload did not decode: {error}"))?;
    if restored.solids.is_empty() {
        return Err("import3d: native payload contained no solids".into());
    }
    let mut result = FeatureResult::empty(ctx.id.clone(), ctx.feature_type.clone());
    for solid in restored.solids {
        let mut body = solid.solid;
        // Exactly analytic faces in a foreign parametrisation take the
        // kernel's canonical one (`analytic_surface/canonical.rs`).
        let report = crate::canonicalise_carriers(&mut body);
        if crate::profile::profile_enabled() && !report.rewritten.is_empty() {
            profile_line!("import3d.canonical_carriers solid={} rewritten={:?}", solid.name, report.rewritten);
        }
        // A payload encoded straight from `snapshot_solids` (not through
        // `native_import_payload`) can carry faces the import never named;
        // those get the import's positional convention under the stored body
        // name, deterministically from the frozen payload, so picks and CAM
        // targets resolve and stay the same across save and reopen. Every
        // face name the payload does carry stays.
        name_unnamed_native_faces(&mut body, &solid.name);
        result.added.push(common::register_added(body, &solid.name));
    }
    // Overwriting: the payload's records ARE the part's metadata. The pipeline's
    // own `sourceFeatureId` seed runs after this feature returns and is
    // NON-overwriting, so a face keeps the producing-feature id it was imported
    // with rather than picking up this feature's.
    for (name, record) in restored.metadata {
        scene_metadata::merge_record(&name, &record, true);
    }
    Ok(result)
}

/// Name every face of a restored native body that arrived unnamed
/// `{body}_Face_{f}` (shell / face order, the import's positional fallback). A
/// name another face came with stays that face's: the unnamed one takes the
/// first free `{body}_Face_{f}_{n}`.
fn name_unnamed_native_faces(solid: &mut BrepSolid, body_name: &str) {
    let named = |name: &Option<String>| name.as_deref().is_some_and(|name| !name.trim().is_empty());
    let faces = || solid.shells.iter().flat_map(|shell| &shell.faces);
    let mut taken: std::collections::HashSet<String> = faces().filter(|face| named(&face.name)).filter_map(|face| face.name.clone()).collect();
    for (index, face) in solid.shells.iter_mut().flat_map(|shell| &mut shell.faces).enumerate() {
        if named(&face.name) {
            continue;
        }
        let base = format!("{body_name}_Face_{index}");
        let numbered = (1..).map(|n| format!("{base}_{n}"));
        let name = std::iter::once(base.clone()).chain(numbered).find(|name| !taken.contains(name)).expect("a free name");
        taken.insert(name.clone());
        face.name = Some(name);
    }
}

/// [`add_named_bodies`] with the reader's approximations, which ride on the
/// feature TYPED, re-keyed from the file index to the scene name the body was
/// just given, so the app and the case runner can name the body.
fn add_named_bodies_with(
    ctx: &FeatureContext,
    solids: Vec<BrepSolid>,
    appearances: &[BodyAppearance],
    approximations: Vec<(usize, crate::Approximation)>,
    feature_name: &str,
) -> FeatureResult {
    let mut result = add_named_bodies(ctx, solids, appearances, feature_name);
    for (index, mut approximation) in approximations {
        if let Some(added) = result.added.get(index) {
            approximation.body = added.name.clone();
            approximation.message = format!("{}: {}", added.name, approximation.message);
        }
        result.approximations.push(approximation);
    }
    result
}

/// Stamp the established naming convention onto the imported bodies, register
/// them, and stamp whatever COLOUR the file carried onto those same names.
///
/// `appearances` is parallel to `solids` (see [`crate::BodyAppearance`]); pass
/// `&[]` from a lane whose format has no colour, which stamps nothing.
fn add_named_bodies(
    ctx: &FeatureContext,
    mut solids: Vec<BrepSolid>,
    appearances: &[BodyAppearance],
    feature_name: &str,
) -> FeatureResult {
    let body_names = stamp_imported_names(&mut solids, feature_name);
    let mut result = FeatureResult::empty(ctx.id.clone(), ctx.feature_type.clone());
    for (index, (solid, body_name)) in solids.into_iter().zip(body_names).enumerate() {
        // Colour is stamped AFTER `register_added`, which is where the names
        // become final (it dedupes face names before deriving the edge names).
        let added = common::register_added(solid, &body_name);
        if let Some(appearance) = appearances.get(index) {
            stamp_appearance(&added.name, &added.face_names, appearance);
        }
        result.added.push(added);
    }
    result
}

/// Write an imported body's colours into the scene-metadata store, keyed by the
/// FINAL names — the one place the `{"color": "#RRGGBB"}` convention of
/// `io/appearance.rs` is written.
///
/// `face_names` is `(face_id, name)` in shell/face order
/// ([`common::collect_face_names`]), the same order `appearance.faces` is
/// indexed by. A length disagreement means the two walks have drifted, so
/// nothing per-face is stamped rather than colouring the wrong faces — the body
/// colour, which is not positional, still lands.
///
/// Merged NON-overwriting: a history replay re-runs this feature, and a colour
/// the user has since edited in the info panel must survive it.
fn stamp_appearance(body_name: &str, face_names: &[(u64, String)], appearance: &BodyAppearance) {
    if let Some(color) = appearance.body {
        stamp_color(body_name, color);
    }
    if appearance.faces.is_empty() || appearance.faces.len() != face_names.len() {
        return;
    }
    for ((_, face_name), color) in face_names.iter().zip(&appearance.faces) {
        if let Some(color) = color {
            stamp_color(face_name, *color);
        }
    }
}

fn stamp_color(name: &str, color: ImportedColor) {
    let mut record = serde_json::Map::new();
    record.insert(
        COLOR_METADATA_KEY.to_string(),
        serde_json::Value::String(color.to_hex()),
    );
    scene_metadata::merge_record(name, &record, false);
}

/// The naming half of [`add_named_bodies`]: stamp body + face names onto `solids`
/// IN PLACE and return the body name chosen for each, WITHOUT registering
/// anything. Shared by the live import lanes and the payload encoder
/// [`native_import_payload`], so an imported part is named identically however it
/// arrived.
fn stamp_imported_names(solids: &mut [BrepSolid], feature_name: &str) -> Vec<String> {
    let body_names = imported_solid_names(solids.len(), feature_name);
    stamp_names(solids, body_names, feature_name)
}

/// [`stamp_imported_names`] with the body names given.
fn stamp_names(solids: &mut [BrepSolid], body_names: Vec<String>, feature_name: &str) -> Vec<String> {
    let multi_body = solids.len() > 1;
    let mut chosen = Vec::with_capacity(solids.len());
    for (index, solid) in solids.iter_mut().enumerate() {
        let body_name = body_names
            .get(index)
            .cloned()
            .unwrap_or_else(|| feature_name.to_string());
        let mut face_index = 0usize;
        for shell in &mut solid.shells {
            for face in &mut shell.faces {
                if multi_body {
                    // Multi-body: EVERY face namespaced under its body.
                    face.name = Some(format!("{body_name}_Face_{face_index}"));
                } else {
                    // Single body: prepend the (unique) feature name so faces never
                    // collide with ANOTHER import's faces — two single-body imports
                    // both stamped bare `Face_N` before, which the cross-solid
                    // name-uniqueness guard flags. Keep any STEP-authored name as the
                    // stem, else the positional `Face_N` fallback. (`body_name` IS the
                    // feature name here — see `imported_solid_names`.) Edge names are
                    // re-derived from these face names downstream, so namespacing the
                    // faces namespaces the derived edges too.
                    let stem = face
                        .name
                        .as_deref()
                        .map(str::trim)
                        .filter(|name| !name.is_empty())
                        .map(str::to_string)
                        .unwrap_or_else(|| format!("Face_{face_index}"));
                    face.name = Some(format!("{body_name}_{stem}"));
                }
                face_index += 1;
            }
        }
        // A face whose only loop is two edges on one curve bounds no area:
        // the file carries a face nothing can measure, and export_step would
        // refuse the body. It is folded as at a boolean's end (the face goes,
        // its two edges become one), AFTER the names: a face is named by its
        // place, so folding first would hand the names after it to their
        // neighbours and move every saved reference to them.
        let folded = brep_boolean::boolean::fold_zero_area_faces(solid);
        if folded > 0 && brep_geometry::env_read::var("BREP_DEBUG_ZERO_AREA_FACE").is_ok() {
            eprintln!("import3d: folded {folded} faces with no area in {body_name}");
        }
        chosen.push(body_name);
    }
    chosen
}

/// `importedSolidNames` port: 1 body keeps the feature name; several get a
/// stable, zero-padded `{feature}_SOLID_0N` suffix.
pub fn imported_solid_names(count: usize, feature_name: &str) -> Vec<String> {
    if count == 0 {
        return Vec::new();
    }
    if count == 1 {
        return vec![feature_name.to_string()];
    }
    let digits = count.to_string().len().max(2);
    (1..=count)
        .map(|index| format!("{feature_name}_SOLID_{index:0width$}", width = digits))
        .collect()
}

/// The final names of one body this feature makes.
pub(crate) struct ImportedNames {
    pub(crate) name: String,
    /// The ids of the faces as they were read, in order: a face with no area is
    /// folded and has no name.
    pub(crate) face_order: Vec<u64>,
    pub(crate) faces: Vec<(u64, String)>,
    pub(crate) edges: Vec<(u64, String)>,
}

/// What this feature, called `feature_name`, names the bodies `solids`, their
/// faces and their edges, edges in the body's order.
pub(crate) fn imported_names(solids: &[BrepSolid], feature_name: &str) -> Vec<ImportedNames> {
    let ids = |solid: &BrepSolid| solid.shells.iter().flat_map(|shell| &shell.faces).map(|face| face.id).collect();
    let orders: Vec<Vec<u64>> = solids.iter().map(ids).collect();
    let mut solids = solids.to_vec();
    let names = stamp_imported_names(&mut solids, feature_name);
    solids.iter_mut().zip(names).zip(orders).map(|((solid, name), face_order)| {
        common::ensure_unique_face_names(solid);
        common::stamp_derived_edge_names(solid);
        ImportedNames { name, face_order, faces: common::collect_face_names(solid), edges: common::collect_edge_names(solid) }
    }).collect()
}

/// Encode `solids` as a native IMPORT3D payload: stamp the names this feature
/// would stamp under `feature_name`, then seal them into the `io/snapshot`
/// container. The result is exactly what the `nativeBrep` source above reads
/// back, so a part is named identically however it arrived — imported live from
/// a text source, or restored from a payload built here.
///
/// GENERIC, not STEP-specific: any producer of finished `BrepSolid`s that wants
/// them to become an IMPORT3D part document uses this (the STEP-assembly import
/// lane is the first caller).
///
/// The two passes after the stamping are `register_added`'s name-FINALIZING half
/// (`common::ensure_unique_face_names` + `common::stamp_derived_edge_names`),
/// applied here as well: the payload's metadata records are captured under the
/// names it is sealed with, so those are already the names the restore gives.
///
/// The payload is byte-deterministic for identical input (`snapshot_solids`), so
/// two encodings of the same part collapse to ONE parts-library entry.
pub fn native_import_payload(feature_name: &str, solids: &[BrepSolid]) -> Result<String, String> {
    native_import_payload_with_appearance(feature_name, solids, &[])
}

/// [`native_import_payload`] carrying the import's COLOURS into the payload.
///
/// `appearances` is parallel to `solids` (see [`crate::BodyAppearance`]); `&[]`
/// is the colourless case and makes this identical to [`native_import_payload`].
///
/// The colours are stamped into the AMBIENT scene-metadata store just before
/// `snapshot_solids`, which is exactly how they get INTO the payload — the
/// snapshot captures each stamped name's own record alongside the geometry. So a
/// caller that runs this inside a `crate::IsolatedSceneMetadata` bracket (the
/// STEP-assembly part-document lane does, and must) gets the colours sealed into
/// the part and discarded from the live document, which is the whole point of
/// that bracket: the part carries its own metadata, the open document is not
/// touched.
pub fn native_import_payload_with_appearance(
    feature_name: &str,
    solids: &[BrepSolid],
    appearances: &[BodyAppearance],
) -> Result<String, String> {
    if solids.is_empty() {
        return Err("import3d: native payload needs at least one solid".into());
    }
    let mut bodies = solids.to_vec();
    let body_names = stamp_imported_names(&mut bodies, feature_name);
    seal(bodies, &body_names, appearances)
}

/// [`native_import_payload`] for bodies the file names: each is
/// `{feature}_{its name}`, numbered from the second of a name on, so that it
/// stays the feature's own and apart from every other import. What separates
/// the parts of an entity name becomes `_`.
pub fn native_import_payload_named(feature_name: &str, bodies: &[(String, BrepSolid)]) -> Result<String, String> {
    if bodies.is_empty() {
        return Err("import3d: native payload needs at least one solid".into());
    }
    let mut taken = std::collections::HashSet::new();
    let names = bodies.iter().map(|(name, _)| {
        let clean: String = name.trim().chars().map(|c| if c.is_control() || ":|#,".contains(c) { '_' } else { c }).collect();
        let base = format!("{feature_name}_{clean}");
        let mut name = base.clone();
        let mut number = 1;
        while !taken.insert(name.clone()) {
            number += 1;
            name = format!("{base}_{number}");
        }
        name
    }).collect();
    let mut solids: Vec<BrepSolid> = bodies.iter().map(|(_, solid)| solid.clone()).collect();
    let names = stamp_names(&mut solids, names, feature_name);
    seal(solids, &names, &[])
}

/// The payload of bodies whose names are chosen.
fn seal(mut bodies: Vec<BrepSolid>, body_names: &[String], appearances: &[BodyAppearance]) -> Result<String, String> {
    for solid in &mut bodies {
        common::ensure_unique_face_names(solid);
        common::stamp_derived_edge_names(solid);
    }
    // Names are FINAL from here, so this is where colour can be keyed to them.
    for (index, (solid, body_name)) in bodies.iter().zip(body_names).enumerate() {
        if let Some(appearance) = appearances.get(index) {
            stamp_appearance(body_name, &common::collect_face_names(solid), appearance);
        }
    }
    let named: Vec<(&str, &BrepSolid)> = body_names
        .iter()
        .map(String::as_str)
        .zip(bodies.iter())
        .collect();
    crate::snapshot_solids(&named)
}


/// Context-bar applicability ([`crate::feature_pipeline::context_offer`]):
/// never offered from a selection (no reference inputs).
pub fn context_applicable(_probe: &crate::feature_pipeline::SelectionProbe) -> bool {
    false
}

///
/// Only `id` is exposed: an IMPORT3D feature is created by an import lane that
/// bakes its payload in — the toolbar Import lane
/// ([`EngineState::import_step_feature`] / `import_iges_feature` /
/// `import_xt_feature`) writes the raw document text into
/// `inputParams.stepText` / `igesText` / `xtText` (a binary Parasolid file,
/// base64, into `xtBinary`; OpenCASCADE BRep text into `opencascadeBrepText`),
/// and the native lane
/// ([`native_import_payload`], the STEP-assembly part document) writes
/// `inputParams.nativeBrep`. None of them is form-editable, so none is
/// exposed. (The former `fileToImport` "file" param was a JS-era vestige: nothing
/// produced or consumed it and no form builder rendered it.)
pub fn schema() -> serde_json::Value {
    serde_json::json!({
    "type": "IMPORT3D",
    "shortName": "IMPORT3D",
    "longName": "Import 3D Model",
    "ribbonPath": "Home/Modeling/Import 3D Model",
    "commandSize": "Compact",
    "displayBuilder": false,
    "inputParamsSchema": {
        "id": {
            "type": "string",
            "default_value": null,
            "hint": "unique identifier for the import feature"
        }
    }
})
}

