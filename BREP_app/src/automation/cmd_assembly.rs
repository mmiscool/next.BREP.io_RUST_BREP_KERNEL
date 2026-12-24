//! The ASSEMBLY workbench: components, mate constraints, the BOM's attribute
//! columns, and the interference check.
//!
//! One command per operation the Assembly panels perform, calling the SAME
//! engine methods they do (`panels::assembly_components`,
//! `panels::assembly_constraints`, `panels::bom`, `panels::interference`), so
//! an agent and a person edit one assembly through one seam. Nothing here
//! enumerates constraint kinds: `assembly_constraint_catalogue` hands back the
//! kernel's own schema catalogue, which is what `assembly_add_constraint`
//! validates against.
use crate::automation::command::{app_command, engine_call, parse_args, schema_of, CommandSpec, Ctx, NoArgs, Outcome};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AddConstraintArgs {
    /// The constraint type id from `assembly_constraint_catalogue`, e.g. `coincident`.
    #[serde(rename = "type")]
    pub constraint_type: String,
    /// The constraint's `inputParams`; keys come from the catalogue entry's schema.
    #[serde(default)]
    pub params: Value,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct UpdateConstraintArgs {
    pub id: String,
    /// The constraint's complete new `inputParams`.
    pub params: Value,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ConstraintIdArgs {
    pub id: String,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ConstraintEnabledArgs {
    pub id: String,
    pub enabled: bool,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ConstraintMoveArgs {
    pub id: String,
    /// The constraint's new position in the list.
    pub index: usize,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ComponentInsertArgs {
    /// A parts-library entry name (`assembly_parts_library` lists them).
    pub part_name: String,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ReplaceComponentArgs {
    /// The ACOMP feature id of the occurrence to replace, or a NESTED
    /// occurrence path (`ACOMP3:ACOMP1`) for a part inside a sub-assembly, or a
    /// Pattern Component instance (`APAT1.ACOMP2.i3`): its seed is replaced, and
    /// with it every instance (the report says so).
    pub id: String,
    /// Replace every occurrence that shows the same part (one undo step);
    /// for a nested path, every placement of it in that sub-assembly.
    #[serde(default, rename = "allInstances")]
    pub all_instances: bool,
    /// The replacement as a stored part document (its store name, as
    /// `component_insert`'s file flow names it). Give this or `partName`.
    #[serde(default)]
    pub source: Option<String>,
    /// The replacement as a parts-library entry the assembly already carries.
    #[serde(default, rename = "partName")]
    pub part_name: Option<String>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ReplaceRepair {
    /// The constraint id.
    pub id: String,
    /// The unresolved reference (as the report lists it).
    pub from: String,
    /// The entity to use instead (a namespaced ref; equal to `from` confirms
    /// the same-name match).
    pub to: String,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ReplaceRepairArgs {
    pub repairs: Vec<ReplaceRepair>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ReplaceAcceptArgs {
    /// Constraint ids whose pre-ticked suggestions to accept (omit for all).
    #[serde(default)]
    pub ids: Vec<String>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ComponentFixedArgs {
    /// The owning ACOMP feature id.
    pub id: String,
    pub fixed: bool,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ComponentIdArgs {
    /// The owning ACOMP feature id.
    pub id: String,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ComponentSelectArgs {
    /// ACOMP feature ids; the selection becomes exactly these components.
    pub ids: Vec<String>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PartAttributeArgs {
    /// A parts-library entry name.
    pub part_name: String,
    pub key: String,
    /// The value; `null` or `""` removes the key.
    pub value: Value,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PartNameArgs {
    pub part_name: String,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct OccurrenceAttributeArgs {
    /// The ACOMP feature ids to write; several ids is ONE undo step (the packed
    /// BOM row's fan-out).
    pub ids: Vec<String>,
    pub key: String,
    /// The value; `null` or `""` removes the key.
    pub value: Value,
}

/// The Auto Constraints knobs — every field optional, so `{}` runs every rule
/// at the kernel's default tolerances.
#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct InferConstraintsArgs {
    /// Which constraint types to infer (omit for every type the kernel offers —
    /// `assembly_inferable_types` lists them).
    #[serde(default)]
    pub types: Option<Vec<String>>,
    /// Gap tolerance in mm for "coplanar" / "collinear" / "same point"
    /// (default 0.001).
    #[serde(default)]
    pub tolerance: Option<f64>,
    /// Angular tolerance in degrees for "parallel" (default 0.1).
    #[serde(default, rename = "angleToleranceDeg")]
    pub angle_tolerance_deg: Option<f64>,
}

impl InferConstraintsArgs {
    /// The kernel's `InferOptions` body, with unset fields left to its defaults.
    fn options(&self) -> String {
        let mut body = serde_json::Map::new();
        if let Some(types) = &self.types {
            body.insert("types".into(), json!(types));
        }
        if let Some(tolerance) = self.tolerance {
            body.insert("tolerance".into(), json!(tolerance));
        }
        if let Some(angle) = self.angle_tolerance_deg {
            body.insert("angleToleranceDeg".into(), json!(angle));
        }
        Value::Object(body).to_string()
    }
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct UpdateComponentsArgs {
    /// Refresh the outdated entries (the button). False only counts them.
    #[serde(default)]
    pub run: bool,
}

#[derive(Serialize, schemars::JsonSchema)]
pub struct ConstraintAdded {
    /// The id the kernel minted for the new constraint.
    pub id: String,
}

#[derive(Serialize, schemars::JsonSchema)]
pub struct ComponentAdded {
    /// The ACOMP feature id the insert appended.
    pub id: String,
}

/// Refuse before the kernel is asked, when the document has no assembly
/// session at all.
///
/// The kernel's assembly exports report their errors as a `JsValue`, which a
/// NATIVE build cannot construct: an `Err` out of one of them aborts the
/// process rather than returning. The panels never reach that path because
/// they only offer ids the list already holds — a command takes whatever it is
/// handed, so it has to do the same check itself. Every mutating command below
/// goes through this and [`require_constraint`].
fn require_assembly(ctx: &mut Ctx<'_>) -> Result<(), String> {
    if !ctx.app.docs.engine().history_has_assembly() {
        return Err("this document has no assembly: insert a component first (`component_insert`)".into());
    }
    Ok(())
}

/// Refuse an id the assembly does not hold, for the same reason.
fn require_constraint(ctx: &mut Ctx<'_>, id: &str) -> Result<(), String> {
    require_assembly(ctx)?;
    let state = ctx.app.docs.engine_mut().assembly_state_value();
    // A constraint entry carries its id at `inputParams.id` — that is what
    // `ConstraintEntry::id()` reads and the only place the serialized block has
    // one. Looking for a TOP-LEVEL `id` here matched nothing, so every command
    // behind this guard (remove / update / enable / move) refused every id it
    // was given. Verified against a build predating the runner-reply change, so
    // it is not a regression of it.
    let known = state["constraints"]
        .as_array()
        .into_iter()
        .flatten()
        .any(|c| c["inputParams"]["id"].as_str() == Some(id));
    if !known {
        return Err(format!("no assembly constraint `{id}` (see assembly_state)"));
    }
    Ok(())
}

fn assembly_state(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    let engine = ctx.app.docs.engine_mut();
    Ok(Outcome::Done(json!({
        "hasAssembly": engine.history_has_assembly(),
        "modelRevision": engine.applied_generation(),
        "evaluationStatus": if engine.run_pending() { "pending" } else { "evaluated" },
        "state": engine.assembly_state_value(),
        "statuses": engine.assembly_statuses_value(),
        "dof": engine.assembly_dof_value(),
    })))
}

fn assembly_constraint_catalogue(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    let _ = ctx;
    Ok(Outcome::Done(json!({ "constraints": brep_render::brep_kernel::constraint_schema_catalogue() })))
}

fn assembly_add_constraint(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: AddConstraintArgs = parse_args(args)?;
    require_assembly(ctx)?;
    let params = serde_json::to_string(&a.params).map_err(|e| e.to_string())?;
    let id = ctx.app.docs.engine_mut().assembly_add_constraint(&a.constraint_type, &params)?;
    serde_json::to_value(ConstraintAdded { id }).map(Outcome::Done).map_err(|e| e.to_string())
}

fn assembly_update_constraint(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: UpdateConstraintArgs = parse_args(args)?;
    require_constraint(ctx, &a.id)?;
    let params = serde_json::to_string(&a.params).map_err(|e| e.to_string())?;
    ctx.app.docs.engine_mut().assembly_update_constraint(&a.id, &params)?;
    Ok(Outcome::Done(json!({})))
}

fn assembly_remove_constraint(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: ConstraintIdArgs = parse_args(args)?;
    require_constraint(ctx, &a.id)?;
    ctx.app.docs.engine_mut().assembly_remove_constraint(&a.id)?;
    Ok(Outcome::Done(json!({})))
}

fn assembly_set_constraint_enabled(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: ConstraintEnabledArgs = parse_args(args)?;
    require_constraint(ctx, &a.id)?;
    ctx.app.docs.engine_mut().assembly_set_constraint_enabled(&a.id, a.enabled)?;
    Ok(Outcome::Done(json!({})))
}

fn assembly_move_constraint(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: ConstraintMoveArgs = parse_args(args)?;
    require_constraint(ctx, &a.id)?;
    ctx.app.docs.engine_mut().assembly_move_constraint(&a.id, a.index)?;
    Ok(Outcome::Done(json!({})))
}

fn assembly_solve(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    require_assembly(ctx)?;
    ctx.app.docs.engine_mut().assembly_run_solve()?;
    let engine = ctx.app.docs.engine_mut();
    Ok(Outcome::Done(json!({ "statuses": engine.assembly_statuses_value(), "dof": engine.assembly_dof_value() })))
}

fn assembly_parts_library(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    Ok(Outcome::Done(json!({ "parts": ctx.app.docs.engine_mut().parts_library_names() })))
}

fn component_insert(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: ComponentInsertArgs = parse_args(args)?;
    let id = ctx
        .app
        .docs
        .engine_mut()
        .insert_component(brep_render::engine_state::ComponentInsert::Existing { part_name: &a.part_name })?;
    serde_json::to_value(ComponentAdded { id }).map(Outcome::Done).map_err(|e| e.to_string())
}

fn assembly_replace_component(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: ReplaceComponentArgs = parse_args(args)?;
    let source = match (a.source, a.part_name) {
        (Some(source), None) => crate::panels::replace_component::ReplaceSource::Stored(source),
        (None, Some(part)) => crate::panels::replace_component::ReplaceSource::Library(part),
        _ => return Err("give exactly one of `source` (a stored part) or `partName` (a library entry)".into()),
    };
    // Reject a missing entry before finishing a hosted Work part. The TAB
    // owns the assembly library while its Work part has a different engine.
    if let crate::panels::replace_component::ReplaceSource::Library(part) = &source {
        if !ctx.app.docs.tab_engine().history.parts_library()[part].is_object() {
            return Err(format!("part '{part}' is not in the parts library"));
        }
    }
    // A valid replacement finishes the Work part first, as the menu does.
    let (_, docs, _) = ctx.app.file_docs_store();
    crate::panels::replace_component::finish_work_part_for_replace(docs)?;
    require_assembly(ctx)?;
    let (_, docs, store) = ctx.app.file_docs_store();
    let engine = docs.engine_mut();
    if a.id.contains(':') {
        // A part inside a sub-assembly, by its occurrence path.
        let part = crate::panels::replace_component::replace_nested(engine, store, &a.id, &source, a.all_instances)?;
        return Ok(Outcome::Done(json!({ "partName": part, "components": [a.id], "report": engine.replace_report() })));
    }
    // A Pattern Component instance stands for its seed (the engine replaces
    // the seed and notes why): every instance of the SEED's part.
    let ids = if a.all_instances {
        let seed = brep_render::brep_kernel::pattern_component_instance(&a.id).map_or(a.id.clone(), |(_, seed, _)| seed);
        let mut ids = crate::panels::replace_component::instances_of(engine, &seed);
        if seed != a.id {
            ids.insert(0, a.id.clone());
        }
        ids
    } else {
        vec![a.id.clone()]
    };
    let part = crate::panels::replace_component::replace(engine, store, &ids, &source)?;
    Ok(Outcome::Done(json!({ "partName": part, "components": ids, "report": engine.replace_report() })))
}

fn assembly_replace_report(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    let engine = ctx.app.docs.engine_mut();
    Ok(Outcome::Done(json!({
        "report": engine.replace_report(),
        "unresolved": crate::panels::replace_component::held_mates(engine),
    })))
}

fn assembly_replace_repair(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: ReplaceRepairArgs = parse_args(args)?;
    require_assembly(ctx)?;
    let repairs: Vec<(String, String, String)> = a.repairs.into_iter().map(|r| (r.id, r.from, r.to)).collect();
    let engine = ctx.app.docs.engine_mut();
    crate::panels::replace_component::repair(engine, &repairs)?;
    Ok(Outcome::Done(json!({ "unresolved": crate::panels::replace_component::held_mates(engine) })))
}

fn assembly_replace_accept(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: ReplaceAcceptArgs = parse_args(args)?;
    require_assembly(ctx)?;
    let engine = ctx.app.docs.engine_mut();
    let accepted = crate::panels::replace_component::accept_suggestions(engine, &a.ids)?;
    Ok(Outcome::Done(json!({ "accepted": accepted, "unresolved": crate::panels::replace_component::held_mates(engine) })))
}

fn assembly_replace_delete(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: ConstraintIdArgs = parse_args(args)?;
    require_assembly(ctx)?;
    let engine = ctx.app.docs.engine_mut();
    crate::panels::replace_component::delete_held(engine, &a.id)?;
    Ok(Outcome::Done(json!({ "unresolved": crate::panels::replace_component::held_mates(engine) })))
}

fn component_info(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: ComponentIdArgs = parse_args(args)?;
    let info = ctx
        .app
        .docs
        .engine()
        .component_info(&a.id)
        .ok_or_else(|| format!("no component feature '{}'", a.id))?;
    let engine = ctx.app.docs.engine();
    let snapshot = (!engine.run_pending()).then(|| engine.assembly_components().iter().find(|c| c.id == a.id)).flatten();
    let pose = snapshot.map(|c| brep_render::brep_kernel::transform_to_pose_params(&c.affine()));
    let report: Value = serde_json::from_str(&engine.history_report_json()).unwrap_or_default();
    let authored = engine.history.index_of(&a.id).and_then(|i| engine.history.feature_params(i)).map(|p| p["transform"].clone());
    Ok(Outcome::Done(json!({
        "id": info.id,
        "partName": info.part_name,
        "translate": pose.as_ref().map(|p| &p["translate"]),
        "rotateEulerDeg": pose.as_ref().map(|p| &p["rotateEulerDeg"]),
        "placement": {
            "status": if engine.run_pending() { "pending" } else if snapshot.is_some() { "evaluated" } else { "not_evaluated" },
            "modelRevision":engine.applied_generation(),
            "authored": snapshot.map(|c| c.authored_transform.clone()).or(authored),
            "requestedMatrix": snapshot.and_then(|c| c.requested_transform),
            "evaluatedMatrix": snapshot.map(|c| c.transform),
            "solverAdjusted": snapshot.and_then(|c| c.requested_transform.map(|r| r.iter().zip(c.transform).any(|(a,b)| (a-b).abs() > 1e-10))),
            "frame": "assembly", "lengthUnit": "mm", "angleUnit": "degree", "matrixLayout": "row_major",
            "errors": report["featureErrors"].as_array().into_iter().flatten().filter(|e| e.as_str().is_some_and(|e| e.starts_with(&format!("{}:", a.id)))).collect::<Vec<_>>(),
        },
        "fixed": info.fixed,
        "members": info.members,
        "attributes": engine.occurrence_attributes(&a.id),
        "displayName": engine.occurrence_attributes(&a.id).get("Name").cloned().unwrap_or(json!(info.part_name)),
    })))
}

fn component_set_fixed(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    engine_call(ctx, args, |e, a: ComponentFixedArgs| e.set_component_fixed(&a.id, a.fixed))
}

fn component_select(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: ComponentSelectArgs = parse_args(args)?;
    ctx.app.docs.engine_mut().select_components(&a.ids);
    Ok(Outcome::Done(json!({ "selected": a.ids })))
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct InterferenceArgs {
    pub components: Option<Vec<String>>,
    /// Maximum component pairs per page, from 1 to 4096 (default 4096).
    pub budget: Option<usize>,
    pub continuation_token: Option<String>,
    /// Near-miss threshold in mm (default 0 = off): non-interfering pairs
    /// within it report `minDistance` (display tessellation) and `nearMiss`.
    pub clearance_mm: Option<f64>,
}

fn interference_check(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: InterferenceArgs = parse_args(args)?;
    ctx.app.docs.engine_mut().interference_page(a.components, a.budget.unwrap_or(4096), a.continuation_token, a.clearance_mm).map(Outcome::Done)
}

fn assembly_inferable_types(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    Ok(Outcome::Done(json!({
        "types": ctx.app.docs.engine().assembly_inferable_types(),
    })))
}

/// An inference reply, or the session-pending refusal it carries as a value
/// (the queue runs a pending command again once the session has landed).
fn inference_outcome(reply: Value) -> Result<Outcome, String> {
    if reply["pending"] == true {
        return Err(reply["error"].as_str().unwrap_or(brep_render::engine_state::ASSEMBLY_SESSION_PENDING).to_string());
    }
    Ok(Outcome::Done(reply))
}

fn assembly_infer_constraints(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: InferConstraintsArgs = parse_args(args)?;
    inference_outcome(ctx.app.docs.engine_mut().assembly_infer_constraints(&a.options()))
}

fn assembly_apply_inferred_constraints(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: InferConstraintsArgs = parse_args(args)?;
    inference_outcome(ctx.app.docs.engine_mut().assembly_apply_inferred_constraints(&a.options()))
}

fn component_update(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: UpdateComponentsArgs = parse_args(args)?;
    let (outdated, missing, refreshed) = ctx.app.update_components(a.run)?;
    Ok(Outcome::Done(json!({ "outdated": outdated, "missing": missing, "refreshed": refreshed })))
}

/// A part's attributes with its mass reading, or `None` while a measurement
/// is still in flight (the command then polls until it lands).
fn part_mass_reply(engine: &mut brep_render::engine_state::EngineState, part: &str) -> Option<Value> {
    let report = engine.part_mass(part);
    if report.status == brep_render::engine_state::part_mass::MassStatus::Pending {
        return None;
    }
    Some(json!({
        "attributes": engine.part_attributes(part),
        "record": engine.part_bom_record_cached(part).0,
        "massProperties": report.to_json(),
    }))
}

fn bom_part_attributes(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: PartNameArgs = parse_args(args)?;
    if let Some(reply) = part_mass_reply(ctx.app.docs.engine_mut(), &a.part_name) {
        return Ok(Outcome::Done(reply));
    }
    let handle = ctx.app.docs.active().handle().to_string();
    Ok(Outcome::Poll(Box::new(move |ctx: &mut Ctx<'_>| {
        let Some(engine) = ctx.app.docs.engine_of_handle_mut(&handle) else {
            return Some(Err("document_unknown: the document closed while it was being measured".into()));
        };
        part_mass_reply(engine, &a.part_name).map(|reply| Ok(Outcome::Done(reply)))
    })))
}

fn bom_set_part_attribute(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    engine_call(ctx, args, |e, a: PartAttributeArgs| e.set_part_attribute(&a.part_name, &a.key, a.value))
}

fn bom_occurrence_attributes(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: ComponentIdArgs = parse_args(args)?;
    Ok(Outcome::Done(json!({ "attributes": ctx.app.docs.engine().occurrence_attributes(&a.id) })))
}

fn bom_set_occurrence_attribute(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    engine_call(ctx, args, |e, a: OccurrenceAttributeArgs| e.set_occurrence_attribute(&a.ids, &a.key, a.value))
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LinkArgs {
    /// BODY (default), FACE, CURVE, SKETCH, DATUM or POINT.
    pub kind: Option<String>,
    /// Resolve the source after this feature id, ignoring later features.
    pub at_feature: Option<String>,
    /// Additional local names for a single connected CURVE path.
    pub join_curves: Option<Vec<String>>,
    /// Entity name, e.g. ACOMP2:Cutout or @assembly:Layout:G1.
    pub source: String,
    /// Receiving occurrence id.
    pub target: String,
    /// IN ASSEMBLY POSITION (default) or AT SOURCE ORIGIN.
    pub placement: Option<String>,
    /// Default true. False takes a one-time copy.
    pub associative: Option<bool>,
    /// Optional receiving body to subtract the linked tool from.
    pub subtract: Option<String>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CutoutArgs {
    /// Source occurrence with a CUT OUT set.
    pub source: String,
    /// Receiving occurrence.
    pub target: String,
    /// Product body in the receiving occurrence.
    pub body: String,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SetBodyArgs {
    pub body: String,
    pub set: String,
    /// SUBTRACT or UNION for CUT OUT, SHOW for other sets, REMOVE to unassign.
    pub operation: String,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SetVisibleArgs {
    pub component: String,
    pub set: String,
    pub visible: bool,
}

#[derive(Serialize, schemars::JsonSchema)]
pub struct LinkIds {
    pub ids: Vec<String>,
}

#[derive(Deserialize,schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LinkedPartArgs {
    pub name: String,
    pub sources: Vec<crate::panels::links::Source>,
}

#[derive(Serialize,schemars::JsonSchema)]
pub struct LinkedPartAdded {
    pub id: String,
    pub ids: Vec<String>,
}

fn create_members(ctx:&mut Ctx<'_>,args:Value) -> Result<Outcome,String> {
    let ids = crate::panels::links::create_members(&mut ctx.app.docs,parse_args(args)?)?;
    Ok(Outcome::Done(json!({"ids":ids})))
}

fn preview_compound_cope(ctx:&mut Ctx<'_>,args:Value) -> Result<Outcome,String> {
    let review = crate::panels::links::preview_members(&ctx.app.docs,parse_args(args)?)?;
    Ok(Outcome::Done(json!(review)))
}

fn create_linked_part(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome,String> {
    let a: LinkedPartArgs = parse_args(args)?;
    let (id,ids) = crate::panels::links::linked_part(&mut ctx.app.docs,&a.name,&a.sources)?;
    Ok(Outcome::Done(json!({"id":id,"ids":ids})))
}

fn link_geometry(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome,String> {
    let a: LinkArgs = parse_args(args)?;
    require_assembly(ctx)?;
    let ids = crate::panels::links::create(&mut ctx.app.docs, &a.source, &a.target,
        a.placement.as_deref().unwrap_or(brep_render::brep_kernel::feature_pipeline::links::ASSEMBLY),
        a.associative.unwrap_or(true), a.subtract.as_deref(), false,
        brep_render::brep_kernel::feature_pipeline::links::Selection {
            kind:a.kind.as_deref().unwrap_or("BODY"), at_feature:a.at_feature.as_deref(),
            join:a.join_curves.as_deref().unwrap_or_default(),
        })?;
    Ok(Outcome::Done(json!({"ids":ids})))
}

fn cutout(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome,String> {
    let a: CutoutArgs = parse_args(args)?;
    require_assembly(ctx)?;
    let ids = crate::panels::links::create(&mut ctx.app.docs, &a.source, &a.target,
        brep_render::brep_kernel::feature_pipeline::links::ASSEMBLY,true,Some(&a.body),true,Default::default())?;
    Ok(Outcome::Done(json!({"ids":ids})))
}

fn link_list(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome,String> {
    let _: NoArgs = parse_args(args)?;
    let rows = ctx.app.docs.engine().link_rows()?;
    Ok(Outcome::Done(json!({"links":rows})))
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct ReviewPreparationArgs {
    /// Occurrence-qualified member body such as ACOMP1:Plate.
    member: String,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields, rename_all="camelCase")]
struct CreatePreparationArgs {
    name: String,
    member: String,
    /// Selected weld ids from the current preparation review.
    welds: Vec<String>,
    preview_key: String,
}

#[derive(Serialize, schemars::JsonSchema)]
struct PreparedPartCreated { part: String }

#[derive(Serialize, schemars::JsonSchema)]
struct PreparedPartOpened { index: usize }

fn review_preparation(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: ReviewPreparationArgs = parse_args(args)?;
    Ok(Outcome::Done(ctx.app.docs.engine().review_prepared_variant(&a.member)?))
}

fn create_preparation(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: CreatePreparationArgs = parse_args(args)?;
    crate::panels::links::prepared_part(&mut ctx.app.docs, &a.name, &a.member, &a.welds, &a.preview_key)?;
    Ok(Outcome::Done(json!({"part":a.name})))
}

fn open_preparation(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: PartNameArgs = parse_args(args)?;
    let index = ctx.app.docs.open_prepared_part(&a.part_name)?;
    Ok(Outcome::Done(json!({"index":index})))
}

fn link_update(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome,String> {
    let _: NoArgs = parse_args(args)?;
    if ctx.app.docs.engine().prepared_parts().is_empty() { require_assembly(ctx)?; }
    crate::panels::links::manage(ctx.app.docs.engine_mut(),"","",
        brep_render::brep_kernel::feature_pipeline::links::Action::UpdateAll)?;
    Ok(Outcome::Done(json!({})))
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct DelayArgs {
    pub enabled: bool,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ManageArgs {
    /// Receiving library entry from link_list. Omit for a standalone part.
    pub part: Option<String>,
    /// Link feature id in that part.
    pub id: String,
    /// UPDATE, FREEZE, RESUME, BREAK or REPLACE.
    pub action: String,
    /// New occurrence-qualified source for REPLACE.
    pub source: Option<String>,
}

fn link_delay(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome,String> {
    let a: DelayArgs = parse_args(args)?;
    crate::panels::links::delay(ctx.app.docs.engine_mut(),a.enabled)?;
    Ok(Outcome::Done(json!({})))
}

fn link_manage(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome,String> {
    use brep_render::brep_kernel::feature_pipeline::links::Action;
    let a: ManageArgs = parse_args(args)?;
    let action = match a.action.as_str() {
        "UPDATE" => Action::Update,
        "FREEZE" => Action::Freeze,
        "RESUME" => Action::Resume,
        "BREAK" => Action::Break,
        "REPLACE" => Action::Replace(a.source.as_deref().ok_or("REPLACE requires a source")?),
        _ => return Err("Expected UPDATE, FREEZE, RESUME, BREAK or REPLACE".into()),
    };
    crate::panels::links::manage(ctx.app.docs.engine_mut(),a.part.as_deref().unwrap_or(""),&a.id,action)?;
    Ok(Outcome::Done(json!({})))
}

fn set_body(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome,String> {
    let a: SetBodyArgs = parse_args(args)?;
    crate::panels::links::membership(ctx.app.docs.engine_mut(),&a.body,&a.set,&a.operation)?;
    Ok(Outcome::Done(json!({})))
}

fn show_set(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome,String> {
    let a: SetVisibleArgs = parse_args(args)?;
    crate::panels::links::visibility(ctx.app.docs.engine_mut(),&a.component,&a.set,a.visible)?;
    Ok(Outcome::Done(json!({})))
}

pub static COMMANDS: &[CommandSpec] = &[
    app_command!("assembly", "assembly_create_members", "Create linked FRAME parts from assembly sketch lines. An optional COMPOUND COPE corner needs the preview key and two ordered neighbour lines. Returns layout id followed by occurrence ids. Save for separate part files.", crate::panels::links::Members, create_members, Mutate, MUTATE, schema_of::<LinkIds>),
    app_command!("assembly", "assembly_preview_compound_cope", "Solve both exact end cuts of a proposed linked FRAME group without editing the assembly. Pass the preview key and the same frame parameters to create_members.", crate::panels::links::Members, preview_compound_cope, Read, READ, super::assembly_output_schema::compound_cope_review),
    app_command!("assembly", "assembly_create_linked_part", "Create a part and occurrence from linked geometry in assembly position. Use @assembly:Layout:G1 for an assembly source. Save for its own file. Returns the occurrence id and link ids.", LinkedPartArgs, create_linked_part, Mutate, MUTATE, schema_of::<LinkedPartAdded>),
    app_command!("assembly", "assembly_review_prepared_variant", "Review exact groove cuts for one nominal assembly member. Returns a preview key, dimensions and named refusals. The review also works for linked FRAME members.", ReviewPreparationArgs, review_preparation, Read, READ, super::assembly_output_schema::preparation_review),
    app_command!("assembly", "assembly_create_prepared_variant", "Create an owned linked manufacturing part from checked grooves in the current review. The nominal assembly gains no extra occurrence. Save the assembly to write the prepared part. Query or refresh its stock and cutter links in the Link manager.", CreatePreparationArgs, create_preparation, Mutate, MUTATE, schema_of::<PreparedPartCreated>),
    app_command!("assembly", "assembly_open_prepared_variant", "Open an assembly-owned prepared part alone in a linked document tab, for drawing or downstream work. Returns the active tab index.", PartNameArgs, open_preparation, Mutate, MUTATE, schema_of::<PreparedPartOpened>),
    app_command!("assembly", "assembly_link_geometry", "Link a body, face, curve chain, sketch, datum or point into another part in assembly position or at its origin. Returns the LINK id in ids. Save the assembly to write the receiving part.", LinkArgs, link_geometry, Mutate, MUTATE, schema_of::<LinkIds>),
    app_command!("assembly", "assembly_link_list", "List linked entities, source, target, status and position warnings. A standalone part uses its cache.", NoArgs, link_list, Read, READ, super::assembly_output_schema::links),
    app_command!("assembly", "assembly_link_delay", "Turn delayed link updates on or off for this assembly. New links still get a cache. Update one with link_manage or all with link_update.", DelayArgs, link_delay, Mutate, MUTATE, super::assembly_output_schema::mutation_empty),
    app_command!("assembly", "assembly_link_manage", "Update, freeze, resume, break into a copy or replace one link in its receiving part. Use the part and id from link_list.", ManageArgs, link_manage, Mutate, MUTATE, super::assembly_output_schema::mutation_empty),
    app_command!("assembly", "assembly_link_update", "Refresh links at the current assembly poses. Wait for idle before reading link_list.", NoArgs, link_update, Mutate, MUTATE, super::assembly_output_schema::mutation_empty),
    app_command!("assembly", "assembly_cutout", "Apply the source component's CUT OUT reference set to a receiving body. Links and unions mounting material before subtracting clearance in one edit.", CutoutArgs, cutout, Mutate, MUTATE, schema_of::<LinkIds>),
    app_command!("assembly", "assembly_reference_set_body", "Assign a construction body in the open part to a named reference set or remove its membership. Set members are hidden in assemblies by default.", SetBodyArgs, set_body, Mutate, MUTATE, super::assembly_output_schema::mutation_empty),
    app_command!("assembly", "assembly_reference_set_visible", "Show or hide a reference set on one occurrence. Its bodies remain excluded from product mass, interference and exports.", SetVisibleArgs, show_set, Mutate, MUTATE, super::assembly_output_schema::mutation_empty),
    app_command!("assembly", "assembly_state", "The assembly: component instances, constraints, per-constraint solve statuses and the remaining degrees of freedom. `hasAssembly` is false for a document with no components.", NoArgs, assembly_state, Read, READ, super::assembly_output_schema::state),
    app_command!("assembly", "assembly_constraint_catalogue", "Every mate constraint the kernel offers, with its parameter schema — the types `assembly_add_constraint` takes.", NoArgs, assembly_constraint_catalogue, Read, READ, super::assembly_output_schema::catalogue),
    app_command!("assembly", "assembly_add_constraint", "Add a mate constraint and (when auto-solve is on) re-solve. Returns the minted constraint id. There is no `fixed` constraint: a part is fixed by its own setting (`component_set_fixed`), and `type: fixed` is refused naming it.", AddConstraintArgs, assembly_add_constraint, Mutate, MUTATE, schema_of::<ConstraintAdded>),
    app_command!("assembly", "assembly_update_constraint", "Replace a constraint's inputParams and re-solve.", UpdateConstraintArgs, assembly_update_constraint, Mutate, MUTATE),
    app_command!("assembly", "assembly_remove_constraint", "Delete a constraint and re-solve.", ConstraintIdArgs, assembly_remove_constraint, Mutate, DESTRUCTIVE, super::assembly_output_schema::mutation_empty),
    app_command!("assembly", "assembly_set_constraint_enabled", "Disable or re-enable one constraint and re-solve.", ConstraintEnabledArgs, assembly_set_constraint_enabled, Mutate, MUTATE, super::assembly_output_schema::mutation_empty),
    app_command!("assembly", "assembly_move_constraint", "Move a constraint to a new position in the list and re-solve (solve order is list order).", ConstraintMoveArgs, assembly_move_constraint, Mutate, MUTATE, super::assembly_output_schema::mutation_empty),
    app_command!("assembly", "assembly_solve", "Run the constraint solver now (the manual Solve the panel offers when auto-solve is off) and return the statuses and remaining DOF.", NoArgs, assembly_solve, Mutate, MUTATE, super::assembly_output_schema::solve),
    app_command!("assembly", "assembly_parts_library", "The document's parts-library entry names — what `component_insert` places.", NoArgs, assembly_parts_library, Read, READ, super::assembly_output_schema::parts),
    app_command!("assembly", "component_insert", "Place another instance of a parts-library entry: appends an ACOMP feature with an identity transform and runs it. The document's FIRST component is grounded. Returns the feature id; move it with `feature_set_params` on its `transform`.", ComponentInsertArgs, component_insert, Mutate, MUTATE, schema_of::<ComponentAdded>),
    app_command!("assembly", "assembly_replace_component", "Replace the part an occurrence shows (or, with `allInstances`, every occurrence of that part) with a stored part (`source`) or a library entry (`partName`), keeping the occurrence's id, pose and attributes. One undo step. Mates are re-resolved by face name only when the parts share lineage (same family, or one saved from the other); otherwise, or when a name is missing or changed type, the mate is kept DISABLED with a `replace` marker and a suggestion. `report` is null until the run lands: read it with `assembly_replace_report`.", ReplaceComponentArgs, assembly_replace_component, Mutate, MUTATE, super::assembly_output_schema::replace_component),
    app_command!("assembly", "assembly_replace_report", "The last replace's report (`{components, from, to, lineage, kept, unresolved, notes}`) and every mate still carrying a replace marker at ANY depth (`unresolved`; a sub-assembly's mate is listed as `<occurrence path>:<id>` with namespaced refs; markers survive save/reopen).", NoArgs, assembly_replace_report, Read, READ, super::assembly_output_schema::replace_report),
    app_command!("assembly", "assembly_replace_repair", "Point held mate references at picked entities, one undo step, at any depth (ids and refs as `assembly_replace_report` lists them; a sub-assembly's mate takes a ref inside that sub-assembly). A mate with nothing left held is re-enabled (if it was enabled before the replace) and loses its marker. Delete one with `assembly_replace_delete`.", ReplaceRepairArgs, assembly_replace_repair, Mutate, MUTATE, super::assembly_output_schema::replace_unresolved),
    app_command!("assembly", "assembly_replace_delete", "Delete a mate a replace is holding, at any depth: a top-level id (`CONC1`) or a sub-assembly's mate by its occurrence path (`ACOMP1:CONC1`, which edits that sub-assembly's definition). One undo step.", ConstraintIdArgs, assembly_replace_delete, Mutate, MUTATE, super::assembly_output_schema::replace_unresolved),
    app_command!("assembly", "assembly_replace_accept", "Accept the PRE-TICKED suggestions (the entity whose geometry is the old one's) of the given held mates, or of every held mate at every depth, as one undo step.", ReplaceAcceptArgs, assembly_replace_accept, Mutate, MUTATE, super::assembly_output_schema::replace_accept),
    app_command!("assembly", "component_info", "One component instance with authored expressions, requested and solver-adjusted evaluated placement matrices, frame/units, evaluation status, attributes and member names. Numeric legacy fields describe evaluated geometry; failed or pending placement is null.", ComponentIdArgs, component_info, Read, READ, super::assembly_output_schema::component),
    app_command!("assembly", "component_set_fixed", "Fix or unfix a component: its ONE fixed setting (the ACOMP `isFixed`; for a part inside a flexible sub-assembly, `ACOMP1:ACOMP2`, the instance's `flexibleFixed`), one undo step, and re-run. The components list, the BOM row menu and the context bar's Fix/Unfix all make this same change.", ComponentFixedArgs, component_set_fixed, Mutate, MUTATE),
    app_command!("assembly", "component_select", "Select exactly these component instances (their member solids) — the selection a constraint's reference pick reads.", ComponentSelectArgs, component_select, Mutate, MUTATE_NOWAIT, super::assembly_output_schema::selected),
    app_command!("assembly", "interference_check", "Check component pairs with an explicit pair budget and revision-bound continuation; clearance_mm adds a near-miss gap check (nearMisses, minDistance). Only allClear=true establishes complete clearance; zero-volume contact candidates remain unverified without a distance witness.", InterferenceArgs, interference_check, Read, READ, super::assembly_output_schema::interference),
    app_command!("assembly", "assembly_inferable_types", "The constraint types automatic inference can produce, each with what placement it reads as that constraint — the rows the Auto Constraints dialog lists.", NoArgs, assembly_inferable_types, Read, READ, super::assembly_output_schema::inferable_types),
    app_command!("assembly", "assembly_infer_constraints", "Read the components' current placement as constraints WITHOUT creating any: the candidates (type, elements, the measurement each was read from) plus what was skipped. The look-before-you-leap half of Auto Constraints — an imported STEP assembly is fully posed and completely unconstrained, and this says what would hold it there.", InferConstraintsArgs, assembly_infer_constraints, Read, READ, super::assembly_output_schema::scan),
    app_command!("assembly", "assembly_apply_inferred_constraints", "Create every constraint `assembly_infer_constraints` accepts and solve the batch as ONE undo step. Pairs that already carry a constraint are left alone, so running it twice creates nothing the second time.", InferConstraintsArgs, assembly_apply_inferred_constraints, Mutate, MUTATE, super::assembly_output_schema::apply),
    app_command!("assembly", "component_update", "Check the parts library against the saved source documents: how many entries are outdated and which have no source. `run: true` refreshes the outdated ones and re-runs (the Constraints header's Update components button); entries with no source are skipped, never fatal.", UpdateComponentsArgs, component_update, Mutate, MUTATE, super::assembly_output_schema::updated),
    app_command!("assembly", "bom_part_attributes", "One parts-library entry's BOM attributes (the `part.` columns): `attributes` as stored, `record` as the BOM shows it (with Mass in kg and Volume in mm³ computed from the part's geometry and its Density in g/cm³ — typed, or the Material's built-in one), and `massProperties`, the reading behind it with `massStatus` and a `massNote` when there is no number. Waits for the measurement.", PartNameArgs, bom_part_attributes, Read, READ, super::assembly_output_schema::part_attributes),
    app_command!("assembly", "bom_set_part_attribute", "Write one BOM attribute on a PART — shared by every occurrence of it. `null` removes the key. Material and Density (g/cm³) drive the part's computed mass; Volume is never written, and Mass only for a part with no geometry.", PartAttributeArgs, bom_set_part_attribute, Mutate, MUTATE),
    app_command!("assembly", "bom_occurrence_attributes", "One component occurrence's BOM attributes (the `occurrence.` columns).", ComponentIdArgs, bom_occurrence_attributes, Read, READ, super::assembly_output_schema::attributes),
    app_command!("assembly", "bom_set_occurrence_attribute", "Write one BOM attribute across component OCCURRENCES — one undo step however many ids. `null` removes the key. Mass, Material, Density and Volume describe the PART and are refused here.", OccurrenceAttributeArgs, bom_set_occurrence_attribute, Mutate, MUTATE),
];
