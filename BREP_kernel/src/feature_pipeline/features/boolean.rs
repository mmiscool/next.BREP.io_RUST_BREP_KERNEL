//! B — Boolean. The standalone Boolean feature (no base primitive of its own):
//! it resolves already-resident operands BY NAME from the scene-map and applies a
//! boolean between a `targetSolid` and a set of tool solids.
//!
//! Semantics:
//!
//! - `inputParams.targetSolid` — a `reference_selection` (a solid NAME, or a
//!   one-element array of names).
//! - `inputParams.boolean = { operation, targets, mergeCoplanarFaces }` — the
//!   operation and the OTHER solids (tools) to combine with the target.
//!
//! Dispatch:
//! - `operation == NONE` or no tools → no-op.
//! - **UNION / INTERSECT**: base = target, fold each tool in against the target;
//!   `removed = [target, ...tools]`. The result's name depends on
//!   `inputParams.resultName`, read RAW (absent is not its default):
//!   - `"targetSolid"`: the TARGET's name. The schema default, so every Boolean
//!     made since the field existed (form, MCP `feature_add`, scripts) has it.
//!   - absent, or `"firstTool"`: the FIRST TOOL's name, exactly as before the
//!     field existed. A document saved earlier replays bit for bit: no alias,
//!     no migration, and the field is never drawn, so editing an old Boolean
//!     does not add it (`hidden_params`).
//! - **SUBTRACT**: pre-union the tools (a single tool is used directly), then
//!   subtract that union from the target. The result takes the TARGET's name (the
//!   target is the sole boolean target); `removed = [...tools,
//!   target]` (the tool-union is a non-scene intermediate, dropped).
//!
//! Name fidelity (contract rule 2): FACE names propagate through
//! `boolean_operation` automatically (`operand_face_names`) and stand. The
//! derived EDGE names are re-stamped from the RESULT's own adjacency by
//! `common::register_added`, exactly as every other feature registers its
//! output.
//!
//! They have to be. `boolean_operation` names each new intersection edge after
//! the two faces that SUPPORTED it at imprint time, which is not the pair it
//! ends up between: a tool cap coplanar with a target face names the cut's rim
//! after a face the result does not contain (`Box_NY|Pin_B`), and a target face
//! the cut SPLIT lends its pre-split name to both fragments' edges at once
//! (`Box_PX|Pin_S` twice, so the scene map keeps one and a pick of the other
//! silently resolves to it). Neither name survives the next feature either —
//! anything that runs after this one re-stamps the same edges — so leaving them
//! made an edge's identity depend on where the timeline was cut.
//!
//! Empty operands (`inputParams.emptyOperands`, never drawn): by default a
//! target or tool an earlier feature left empty is refused by name
//! (`emptied_reference`). With `"empty-set"` (written by the OpenSCAD import)
//! it is the empty set: an emptied tool drops out of a UNION or SUBTRACT; an
//! emptied operand of an INTERSECT, or an emptied SUBTRACT target, leaves
//! nothing (the live operands are consumed); a UNION with an emptied target
//! is the union of its live tools, under the target's name.
//!
//! The result solid name is the established convention above; the loop reuses a
//! removed operand's name for the result (`SceneMap::apply` removes-then-adds).

use std::collections::HashSet;

use crate::feature_pipeline::features::common;
use crate::feature_pipeline::{FeatureContext, FeatureRefusal, FeatureResult};
use crate::{BooleanOperation, BooleanOptions, BrepSolid};

pub fn execute(ctx: &FeatureContext) -> FeatureResult {
    match build(ctx) {
        Ok(result) => result,
        Err(error) => ctx.fail(error),
    }
}

/// The `boolean` param (`{ operation, targets, mergeCoplanarFaces }`), parsed the
/// same way `common::read_boolean_param` parses it for the primitive fold.
struct BooleanParam {
    operation: String,
    targets: Vec<String>,
    merge_coplanar_faces: bool,
}


/// `inputParams.targetSolid` → the primary target name (array → first entry).
fn read_target_name(ctx: &FeatureContext) -> Option<String> {
    match ctx.param("targetSolid")? {
        serde_json::Value::Array(items) => items.iter().find_map(common::reference_name),
        other => common::reference_name(other),
    }
}

/// `resultName == "targetSolid"`, read from the stored params themselves: a
/// Boolean saved before the field existed has no key and keeps the first
/// tool's name (its schema default must not stand in for it).
fn names_result_after_target(ctx: &FeatureContext) -> bool {
    ctx.param("resultName").and_then(serde_json::Value::as_str) == Some(RESULT_NAME_TARGET)
}

const RESULT_NAME_TARGET: &str = "targetSolid";

/// Whether a Boolean whose result has no faces adds no solid
/// (`BREP_BOOLEAN_EMPTY_ADDS_NONE`, on unless `=0`). Off, the face-less result
/// is registered under the result name like any other, and every reading of
/// it (volume, area, display) is a reading of an empty body: the volume read
/// refuses ("non-positive volume"). On, the operands are removed and nothing
/// is added, so the scene holds no solid where there is no material, and a
/// later reference to the result name is unresolved, as for any removed
/// solid. The primitives' own `boolean` parameter reads the same switch
/// (`common::finalize_solid_grouped`, `common::finalize_solids`). It changes
/// what a history leaves, so it waits for promotion.
pub(crate) fn empty_result_adds_no_solid() -> bool {
    crate::switch!("BREP_BOOLEAN_EMPTY_ADDS_NONE", true)
}

/// The form-visibility hook ([`crate::feature_pipeline::feature_hidden_params`]):
/// `resultName` is a marker, never drawn, so a form editing a Boolean saved
/// without it does not write it.
pub fn hidden_params(_values: &serde_json::Value) -> Vec<&'static str> {
    vec!["resultName", "emptyOperands"]
}

fn read_boolean_param(ctx: &FeatureContext) -> BooleanParam {
    let boolean = ctx.param("boolean");
    let operation = boolean
        .and_then(|value| value.get("operation"))
        .and_then(|value| value.as_str())
        .unwrap_or("NONE")
        .to_uppercase();
    let targets = boolean
        .and_then(|value| value.get("targets"))
        .and_then(|value| value.as_array())
        .map(|array| array.iter().filter_map(common::reference_name).collect())
        .unwrap_or_default();
    let merge_coplanar_faces = boolean
        .and_then(|value| value.get("mergeCoplanarFaces"))
        .and_then(|value| value.as_bool())
        .unwrap_or(true);
    BooleanParam {
        operation,
        targets,
        merge_coplanar_faces,
    }
}

/// Fold the boolean over resolved targets: start from `base`
/// and, for each `(name, handle)`, run `result = op(target, result)` — the array
/// entry is the FIRST operand, the running result the SECOND (`x.op(y)` =
/// `boolean_operation(x, y, op)`). Registers only the running-result operand for the
/// two-solid borrow and frees it each step — no leaked intermediates.
fn fold_boolean(
    base: BrepSolid,
    targets: &[(String, u32)],
    operation: BooleanOperation,
    options: &BooleanOptions,
) -> Result<BrepSolid, FeatureRefusal> {
    let _sign_fold = crate::reading_memo::SignFoldScope::begin();
    let mut current = base;
    for (index, (name, handle)) in targets.iter().enumerate() {
        let sign_before = crate::reading_memo::sign_new();
        let registration = crate::boolean::profile::Scope::new("feature.intermediate_register");
        let operand = crate::register_solid_value(current);
        drop(registration);
        let folded = crate::with_two_registered_solids(*handle, operand, |target, running| {
            crate::boolean_operation(target, running, operation, options)
        });
        if crate::profile::profile_enabled() {
            profile_line!("mass.sign_fold boolean={} target={} genuinely_new={}", index + 1, name, crate::reading_memo::sign_new()-sign_before);
        }
        let freeing = crate::boolean::profile::Scope::new("feature.intermediate_free");
        crate::free_registered_solid(operand);
        drop(freeing);
        // The boolean's class rides through the feature's wrap: a degeneracy
        // refused by the kernel is a degeneracy at the feature boundary.
        current = folded.map_err(|error: crate::KernelRefusal| {
            error.with_message(|error| format!("boolean {operation:?} on '{name}' failed: {error}"))
        })?;
    }
    Ok(current)
}

/// Union many tools into one: seed = clone(tools[0]);
/// then `result = boolean_operation(result, tools[i], Union)` for i ≥ 1 (running
/// result FIRST, next tool SECOND — the opposite operand order from
/// [`fold_boolean`]). The tool-union ALWAYS merges coplanar faces: the user's
/// `mergeCoplanarFaces` flag does not reach this union (it passes only
/// `{featureID, owningFeatureID}`), so [`BooleanOptions::default`]
/// (merge = true) is used here. Only called with ≥ 2 tools.
fn union_tools(tools: &[(String, u32)]) -> Result<BrepSolid, FeatureRefusal> {
    let _sign_fold = crate::reading_memo::SignFoldScope::begin();
    let options = BooleanOptions::default();
    let mut current = crate::with_registered_solid_str(tools[0].1, |solid| Ok(solid.clone()))?;
    for (name, handle) in &tools[1..] {
        let running = crate::register_solid_value(current);
        let folded = crate::with_two_registered_solids(running, *handle, |accumulated, tool| {
            crate::boolean_operation(accumulated, tool, BooleanOperation::Union, &options)
        });
        crate::free_registered_solid(running);
        current = folded.map_err(|error: crate::KernelRefusal| {
            error.with_message(|error| format!("tool union at '{name}' failed: {error}"))
        })?;
    }
    Ok(current)
}

fn build(ctx: &FeatureContext) -> Result<FeatureResult, FeatureRefusal> {
    let mut result = FeatureResult::empty(ctx.id.clone(), ctx.feature_type.clone());

    let boolean = read_boolean_param(ctx);
    // No-op: NONE / no tools leaves the scene unchanged.
    if boolean.operation == "NONE" || boolean.targets.is_empty() {
        return Ok(result);
    }
    let operation = common::parse_boolean_operation(&boolean.operation)?;

    // Resolve target + every tool BY NAME against the live scene-map, accumulating
    // ALL misses into `unresolved` (contract rule 1: a miss is a structured entry
    // the caller repairs + re-dispatches, never a panic). One pass gives the caller the complete
    // repair list before we decide whether the op can run.
    let target = match read_target_name(ctx) {
        Some(name) => match ctx.scene.resolve_solid(&name) {
            Some(handle) => Some((name, handle)),
            None => {
                result.unresolved.push(name);
                None
            }
        },
        None => None,
    };

    // Order-preserving dedup of tool names via a `seen` set.
    let mut tools: Vec<(String, u32)> = Vec::new();
    let mut seen: HashSet<String> = HashSet::new();
    for name in &boolean.targets {
        if !seen.insert(name.clone()) {
            continue;
        }
        if crate::feature_pipeline::feature_ref_id(name).is_some() {
            // A live feature reference: every solid that feature makes now.
            match ctx.scene.resolve_feature_ref(name) {
                Some(outputs) => {
                    for (output, handle) in outputs {
                        if seen.insert(output.clone()) {
                            tools.push((output, handle));
                        }
                    }
                }
                None => result.unresolved.push(name.clone()),
            }
            continue;
        }
        match ctx.scene.resolve_solid(name) {
            Some(handle) => tools.push((name.clone(), handle)),
            None => result.unresolved.push(name.clone()),
        }
    }

    let requested: Vec<String> = read_target_name(ctx).into_iter().chain(boolean.targets.iter().cloned()).collect();

    // `emptyOperands: "empty-set"`: an operand an earlier feature left empty
    // is the empty set (module note).
    if common::empty_operands_as_empty_set(ctx)? && common::drop_emptied(ctx, &mut result.unresolved) {
        let target_empty = target.is_none() && read_target_name(ctx).is_some_and(|name| ctx.scene.emptied.contains_key(&name));
        let live: Vec<String> = target.iter().map(|(name, _)| name.clone()).chain(tools.iter().map(|(name, _)| name.clone())).collect();
        // What is missing beside the empty set is said on every way out.
        if live.is_empty() {
            result.note_did_nothing(&requested);
        } else {
            result.note_partial_resolution(&requested);
        }
        match operation {
            // Nothing from nothing: every live operand is consumed.
            BooleanOperation::Intersect => {
                result.removed = live;
                return Ok(result);
            }
            BooleanOperation::Subtract if target_empty => {
                result.removed = live;
                return Ok(result);
            }
            // The union of the live tools, under the target's name.
            BooleanOperation::Union if target_empty => {
                let Some(((first_name, first), rest)) = tools.split_first() else { return Ok(result) };
                let base = crate::with_registered_solid_str(*first, |solid| Ok(solid.clone()))?;
                let options = BooleanOptions { merge_coplanar_faces: boolean.merge_coplanar_faces, ..BooleanOptions::default() };
                let solid = fold_boolean(base, rest, operation, &options)?;
                let name = read_target_name(ctx).unwrap_or_else(|| first_name.clone());
                result.added.push(common::register_added(solid, &name));
                result.removed = live;
                return Ok(result);
            }
            // An emptied tool changes nothing in a union or a cut: the rest
            // runs as usual, and with no live tool it is a no-op.
            _ => {}
        }
    }

    // Need a resolved target AND at least one resolved tool to proceed; otherwise
    // no-op with `unresolved` populated (the caller repairs + re-dispatches).
    // Either way the feature says which picks are gone.
    let Some((target_name, target_handle)) = target.filter(|_| !tools.is_empty()) else {
        result.note_did_nothing(&requested);
        return Ok(result);
    };
    result.note_partial_resolution(&requested);

    // Only the final subtract / fold honors the user's mergeCoplanarFaces.
    let options = BooleanOptions {
        merge_coplanar_faces: boolean.merge_coplanar_faces,
        seam_reseat_later_references: ctx.later_inputs.map(<[String]>::to_vec),
        seam_rejoin_later_references: ctx.rejoin_references.map(<[String]>::to_vec),
        ..BooleanOptions::default()
    };

    let (solid, result_name, removed): (BrepSolid, String, Vec<String>) = match operation {
        BooleanOperation::Subtract => {
            // Subtract the (unioned) tools from the target: `target - toolUnion` =
            // `boolean_operation(target, toolUnion, Subtract)`.
            let solid = if tools.len() == 1 {
                // Single tool: subtract it directly.
                crate::with_two_registered_solids(target_handle, tools[0].1, |target, tool| {
                    crate::boolean_operation(target, tool, BooleanOperation::Subtract, &options)
                })
                .map_err(|error: crate::KernelRefusal| {
                    error.with_message(|error| format!("boolean SUBTRACT failed: {error}"))
                })?
            } else {
                let union = union_tools(&tools)?;
                let union_handle = crate::register_solid_value(union);
                let folded = crate::with_two_registered_solids(target_handle, union_handle, |target, tool_union| {
                    crate::boolean_operation(target, tool_union, BooleanOperation::Subtract, &options)
                });
                crate::free_registered_solid(union_handle);
                folded.map_err(|error: crate::KernelRefusal| {
                    error.with_message(|error| format!("boolean SUBTRACT failed: {error}"))
                })?
            };
            // The target is the sole boolean target → result takes the target's name;
            // removed = [...tools, target] (the tool-union
            // is a non-scene intermediate, dropped — removal is by scene name).
            let mut removed: Vec<String> = tools.iter().map(|(name, _)| name.clone()).collect();
            removed.push(target_name.clone());
            (solid, target_name, removed)
        }
        _ => {
            // UNION / INTERSECT: base = target, fold each tool in.
            let base = crate::with_registered_solid_str(target_handle, |solid| Ok(solid.clone()))?;
            // A flush UNION with merging off names each imprint after the face
            // that made it, as the features with a `boolean` input do
            // (`common::name_imprints`). Here the target and the tools are
            // alike, so the planar faces of every operand are candidates.
            let imprints = if boolean.merge_coplanar_faces || !matches!(operation, BooleanOperation::Union) {
                Vec::new()
            } else {
                let mut faces = common::imprint_faces(&base);
                for (_, handle) in &tools {
                    faces.extend(crate::with_registered_solid_str(*handle, |solid| Ok(common::imprint_faces(solid)))?);
                }
                faces
            };
            let mut solid = fold_boolean(base, &tools, operation, &options)?;
            common::name_imprints(&mut solid, &imprints);
            // removed = [target, ...tools] (the duplicate target is a removal
            // no-op); the result is named per `resultName` (module note).
            let result_name = if names_result_after_target(ctx) { target_name.clone() } else { tools[0].0.clone() };
            let mut removed = vec![target_name];
            removed.extend(tools.iter().map(|(name, _)| name.clone()));
            (solid, result_name, removed)
        }
    };

    // A result with no faces (an intersection of operands that only touch, or a
    // cut that leaves nothing) is no solid: the operands go, nothing is added.
    if empty_result_adds_no_solid() && solid.shells.iter().all(|shell| shell.faces.is_empty()) {
        result.removed = removed;
        return Ok(result);
    }

    // Face names propagated by `boolean_operation` stand; the derived EDGE names
    // are re-stamped from the RESULT's adjacency like every other feature's
    // (`common::register_added`) — see the module note on name fidelity.
    let registration = crate::boolean::profile::Scope::new("feature.final_register");
    result.added.push(common::register_added(solid, &result_name));
    drop(registration);
    result.removed = removed;
    Ok(result)
}


/// Context-bar applicability ([`crate::feature_pipeline::context_offer`]):
/// a selected solid drives `targetSolid`.
pub fn context_applicable(probe: &crate::feature_pipeline::SelectionProbe) -> bool {
    probe.solids > 0
}

pub fn schema() -> serde_json::Value {
    serde_json::json!({
    "type": "B",
    "shortName": "B",
    "longName": "Boolean",
    "ribbonPath": "Home/Modeling/Boolean",
    "commandSize": "Compact",
    "displayBuilder": false,
    "inputParamsSchema": {
        "id": {
            "type": "string",
            "default_value": null,
            "hint": "unique identifier for the boolean feature"
        },
        "targetSolid": {
            "type": "reference_selection",
            "selectionFilter": [
                "SOLID"
            ],
            "multiple": false,
            "default_value": null,
            "hint": "Primary target solid"
        },
        "boolean": {
            "type": "boolean_operation",
            "default_value": {
                "targets": [],
                "operation": "UNION",
                "mergeCoplanarFaces": true
            },
            "hint": "Operation + other solids (as tools)"
        },
        "resultName": {
            "type": "options",
            "label": "Result name",
            "options": [
                "targetSolid",
                "firstTool"
            ],
            "default_value": "targetSolid",
            "hint": "Which solid names a UNION or INTERSECT result: the target (every new Boolean), or the first tool (a Boolean saved before this field existed has no value and reads as firstTool). Never drawn; SUBTRACT always keeps the target's name."
        },
        "emptyOperands": common::empty_operands_schema()
    }
})
}

