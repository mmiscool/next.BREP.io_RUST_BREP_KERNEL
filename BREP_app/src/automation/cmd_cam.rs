//! The CAM workbench: setups, tools, operations and NC programs in the
//! document's `cam` block (`document::cam`, on the shared `brep_cam::model`),
//! and the pane's selection. These commands are the operations `panels::cam`
//! performs, on the same helpers, so an agent authors the same document a
//! person does.
use crate::automation::command::{app_command, parse_args, schema_of, CommandSpec, Ctx, NoArgs, Outcome};
use crate::automation::cmd_document::parse;
use crate::panels::cam;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct NamedArgs {
    /// The record's name; a default (`Setup N` / `Tool N`) is minted when absent.
    #[serde(default)]
    pub name: Option<String>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AddOperationArgs {
    /// The setup the operation goes into (`cam_state` lists them).
    pub setup: String,
    /// The tool it uses (`cam_state` lists them).
    pub tool: String,
    /// The strategy kind (`cam_state` lists them under `strategies`:
    /// `parallel`, `contour3D`, `pocket2D`, `drill`, …); every parameter
    /// starts at its default, which the operation dialog edits.
    pub strategy: String,
    /// The operation's name; `<strategy> N` when absent.
    #[serde(default)]
    pub name: Option<String>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AddProgramArgs {
    /// The program's name; `Program N` when absent.
    #[serde(default)]
    pub name: Option<String>,
    /// The post-processor's id (a built-in name or a plugin script id);
    /// empty takes the default post of the first operation's setup machine.
    #[serde(default)]
    pub post: String,
    /// The operations to post, in order; each must exist.
    #[serde(default)]
    pub operations: Vec<String>,
    /// Post property values by name (a built-in post's names and enum
    /// values are checked); absent ones take the post's defaults.
    #[serde(default)]
    pub properties: std::collections::BTreeMap<String, Value>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct UpdateProgramArgs {
    /// The NC program (`NCn`).
    pub id: String,
    /// Post properties to set; a `null` value clears one back to the post's default.
    #[serde(default)]
    pub properties: std::collections::BTreeMap<String, Value>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct OpenArgs {
    /// The setup whose dialog to open; absent closes the open one.
    #[serde(default)]
    pub id: Option<String>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct UpdateSetupArgs {
    pub id: String,
    /// A patch of the setup form's keys (`name`, `wcsNumber`, `zRef` | `zDir` (a direction: `+X`, `-Y`, ... or
    /// `x,y,z`, for a tilted setup), `flipZ`, `xRef`, `originRef`,
    /// `stockKind` + `stockX`/`stockY`/`stockTop`/`stockBottom` | `stockMin`/`stockMax` |
    /// `stockBase`/`stockAxis`/`stockRadius`/`stockHeight` | `stockSolid` | `stockSetup` (`fromRest`: an earlier
    /// setup's simulated stock), `clearance`,
    /// `retract`, `feed`, `targets`, `protected`, `positionerFixtures`, `turningStickOut` (positive length or null)); absent keys are unchanged.
    pub patch: Value,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct UpdateOperationArgs {
    pub id: String,
    /// A patch of the operation form's keys, nested as the form has them (deep-merged; absent keys
    /// unchanged): `name`, `enabled`, `tool`, `liveTool` (true/false/null),
    /// `liveToolMode` (live/off/auto), `feedsOverride` + `feeds.{spindleRpm,cuttingFeed,plungeFeed}`,
    /// `targets.{targetSolids,driveFaces,avoidFaces,protectedSolids}` (entity names), `heightsOverride` +
    /// `heights.{clearance,retract,feed}`, `tolerance`, `stockToLeave.{radial,axial}`, `strategy.*` (the
    /// strategy's own parameters, by the model's field names) and `linking.*`.
    pub patch: Value,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SetRefArgs {
    /// The setup or the operation.
    pub id: String,
    /// A setup's reference field (`zRef`, `xRef`, `originRef`, `stockSolid`, `targets`, `protected`, `positionerFixtures`) or an
    /// operation's (`targetSolids`, `driveFaces`, `avoidFaces`, `protectedSolids`, `chainEdges`, `chainProfile`, `boundaryProfile`).
    pub field: String,
    /// The entity names to pick (a face `Box_PZ`, an edge, a vertex `Box@8,0,0`, a solid);
    /// a single-valued field takes the first. Empty clears the field.
    #[serde(default)]
    pub names: Vec<String>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AddMachineArgs {
    /// The machine to copy: a built-in id (`vmc-3axis`, ...; see `cam_state.machines`) or a document machine's id.
    pub base: String,
    /// The copy's name; absent = `<base name> (custom)`.
    #[serde(default)]
    pub name: Option<String>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct UpdateMachineArgs {
    pub id: String,
    /// A nested patch of the machine editor's keys (`name`, `kind`, `post`, `toolChangeSeconds`,
    /// `spindle.minRpm`/`maxRpm`, `feed.maxCutting`/`rapid`/`acceleration`, `accelerationSet`,
    /// `travelSet`, `travel.min`/`max`, `kinematics`, `yAxis`, `axes.<i>.name`/`direction`/
    /// `origin`/`limitsSet`/`limitsMin`/`limitsMax`); absent keys are unchanged.
    /// For `kind: weldArm` or `weldGantry`, supply `weldModel` (version, profile,
    /// toolInFlange, positioner, positionerSpeedDegSec, clearanceMm) and `weldCollision` (named link solids)
    /// as complete calibration values.
    pub patch: Value,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct UpdateToolArgs {
    pub id: String,
    /// A patch of the tool form's keys (`name`, `number`, `kind`, `description`, `material`,
    /// `diameter`, `cuttingLength`, `shaftDiameter`, `shaftLength`, `overallLength`, `cornerRadius`,
    /// `includedAngleDeg`, `ballDiameter`, `tipDiameter`, `threadPitch`, `fluteCount`, `leftHand`,
    /// `holderFamily`/`holderBore`/`holderHeight`, `spindleRpm`, `spindleDirection`, `cuttingFeed`,
    /// `plungeFeed`, `coolant`, `turningGeometry` (tagged insert/blade geometry or null)); absent keys are unchanged.
    pub patch: Value,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FeedsArgs {
    pub id: String,
    /// The work material (`aluminium`, `mild-steel`, `alloy-steel`, `stainless-steel`, `cast-iron`,
    /// `brass`, `titanium`, `plastics`, `wood`, `mdf`).
    pub material: String,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LibraryArgs {
    /// `list` (the user library's tools), `save` (document tool `id` into the user library),
    /// `add` (user-library tool `id` into the document), `remove` (from the user library),
    /// `import` (`name` + `text` of a Fusion 360 / CSV / library file into the document),
    /// `export` (the document's tools, or the user library with `id: "user"`, as library text).
    pub action: String,
    #[serde(default)]
    pub id: Option<String>,
    #[serde(default)]
    pub name: Option<String>,
    #[serde(default)]
    pub text: Option<String>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GenerateArgs {
    /// The operations to generate; absent = every enabled operation.
    #[serde(default)]
    pub ids: Option<Vec<String>>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct VisibleArgs {
    /// The operation id.
    pub id: String,
    /// Whether its toolpath is drawn in the viewport.
    pub visible: bool,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct HoldArgs {
    /// Keep finished generation replies back (true) or deliver them (false).
    pub hold: bool,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ScrubArgs {
    /// The preview's scrub position on the selected operation, 0..1 along its segments; absent clears it.
    #[serde(default)]
    pub fraction: Option<f64>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct IdArgs {
    pub id: String,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SelectArgs {
    /// The row to select; absent clears the selection.
    #[serde(default)]
    pub id: Option<String>,
}

#[derive(Serialize, schemars::JsonSchema)]
pub struct Added {
    /// The id the block minted (`SETUP1`, `T2`, `OP3`).
    pub id: String,
}

#[derive(Deserialize,schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct WeldReviewArgs {
    setup: String,
    path: crate::document::cam::WeldPath,
}

fn cam_weld_review(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome,String> {
    let a: WeldReviewArgs = parse_args(args)?;
    let state = ctx.app.docs.engine();
    let doc = cam::cam_document(state)?;
    let (review,_) = cam::review_weld(state,&doc,&a.setup,&a.path)?;
    let mut result = review.summary();
    result["text"] = Value::String(review.text()?);
    Ok(Outcome::Done(result))
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct WeldJobReviewArgs {
    setup: String,
    settings: Option<cam::JobSettings>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct WeldJobEstimateArgs {
    /// Saved multi-setup job ID or the setup ID for a saved single-setup job.
    job: String,
}

fn cam_weld_job_estimate(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: WeldJobEstimateArgs = parse_args(args)?;
    let estimate = cam::weld_job_estimate(ctx.app.docs.engine(), &args.job)?;
    serde_json::to_value(estimate).map(Outcome::Done).map_err(|err| err.to_string())
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct WeldQualityArgs {
    job: cam::quality::JobRef,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct WeldChecklistArgs {
    job: cam::quality::JobRef,
    token: String,
    /// Every weld requires fit-up and visual inspection. Map selected welds to
    /// their additional required nondestructive inspection method.
    #[serde(default)]
    ndt: std::collections::BTreeMap<String, String>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct WeldCheckpointArgs {
    job: cam::quality::JobRef,
    token: String,
    inspection: cam::quality::Inspection,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct WeldReleaseArgs {
    job: cam::quality::JobRef,
    token: String,
    signature: cam::quality::Signature,
    #[serde(default)]
    waivers: Vec<cam::quality::WaiverInput>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct MachineCheckArgs {
    job: cam::quality::JobRef,
    settings: cam::weld_machine::Settings,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct ApplyTravelProposalArgs {
    request: cam::weld_machine::TravelPlanRequest,
    token: String,
}

fn weld_machine_travel_plan(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let request = parse_args(args)?;
    let proposal = cam::weld_machine::travel_proposal(ctx.app.docs.engine(), &request)?;
    serde_json::to_value(proposal).map(Outcome::Done).map_err(|error| error.to_string())
}

fn weld_machine_apply_travel_plan(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: ApplyTravelProposalArgs = parse_args(args)?;
    let settings = cam::weld_machine::apply_travel_proposal(ctx.app.docs.engine(), a.request, &a.token)?;
    serde_json::to_value(settings).map(Outcome::Done).map_err(|error| error.to_string())
}

#[derive(Deserialize, Serialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct MachineCheckId {
    id: u64,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct MachineCheckSaveArgs {
    id: u64,
    token: String,
}

fn weld_machine_start(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: MachineCheckArgs = parse_args(args)?;
    let id = ctx.app.cam.machine_check.start(ctx.app.docs.engine_mut(), a.job, a.settings)?;
    Ok(Outcome::Done(json!(MachineCheckId { id })))
}

fn weld_machine_state(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: MachineCheckId = parse_args(args)?;
    let state = ctx.app.cam.machine_check.state(ctx.app.docs.engine(), a.id)?;
    serde_json::to_value(state).map(Outcome::Done).map_err(|e| e.to_string())
}

fn weld_machine_cancel(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: MachineCheckId = parse_args(args)?;
    ctx.app.cam.machine_check.cancel(a.id)?;
    Ok(Outcome::Done(json!({})))
}

fn weld_machine_save(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: MachineCheckSaveArgs = parse_args(args)?;
    let report = ctx.app.cam.machine_check.save(ctx.app.docs.engine_mut(), a.id, &a.token)?;
    serde_json::to_value(report).map(Outcome::Done).map_err(|e| e.to_string())
}

fn weld_machine_saved(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: WeldQualityArgs = parse_args(args)?;
    let report = cam::weld_machine::saved(ctx.app.docs.engine(), &a.job)?;
    serde_json::to_value(report).map(Outcome::Done).map_err(|e| e.to_string())
}

fn weld_quality_outcome(report: Result<cam::quality::Report, String>) -> Result<Outcome, String> {
    serde_json::to_value(report?).map(Outcome::Done).map_err(|error| error.to_string())
}

fn weld_job_quality(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: WeldQualityArgs = parse_args(args)?;
    weld_quality_outcome(cam::quality::read(ctx.app.docs.engine(), &a.job))
}

fn weld_job_checklist(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: WeldChecklistArgs = parse_args(args)?;
    weld_quality_outcome(cam::quality::configure(ctx.app.docs.engine_mut(), &a.job, &a.token, a.ndt))
}

fn weld_job_checkpoint(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: WeldCheckpointArgs = parse_args(args)?;
    weld_quality_outcome(cam::quality::append(ctx.app.docs.engine_mut(), &a.job, &a.token, a.inspection))
}

fn weld_job_release(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: WeldReleaseArgs = parse_args(args)?;
    weld_quality_outcome(cam::quality::release(ctx.app.docs.engine_mut(), &a.job, &a.token, a.signature, a.waivers))
}

fn cam_weld_job_review(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: WeldJobReviewArgs = parse_args(args)?;
    let packet = cam::review_job(ctx.app.docs.engine(), &args.setup, args.settings)?;
    serde_json::to_value(packet).map(Outcome::Done).map_err(|err| err.to_string())
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct WeldJobSaveArgs {
    setup: String,
    settings: cam::JobSettings,
    preview_fingerprint: String,
}

fn cam_weld_job_save(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: WeldJobSaveArgs = parse_args(args)?;
    let packet = cam::save_job(ctx.app.docs.engine_mut(), &args.setup, args.settings, &args.preview_fingerprint)?;
    serde_json::to_value(packet).map(Outcome::Done).map_err(|err| err.to_string())
}

#[derive(serde::Serialize, schemars::JsonSchema)]
struct MultiSetupWeldJobs {
    jobs: Vec<cam::MultiJobChoice>,
}

fn cam_multi_setup_weld_jobs(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    let doc = cam::cam_document(ctx.app.docs.engine())?;
    serde_json::to_value(MultiSetupWeldJobs { jobs: cam::multi_jobs(&doc) })
        .map(Outcome::Done).map_err(|err| err.to_string())
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct MultiSetupWeldJobReviewArgs {
    /// A saved job ID. Omit it to start a new job.
    job: Option<String>,
    /// Supply settings for a draft, or omit them to check the saved job.
    settings: Option<cam::MultiJobSettings>,
}

fn cam_multi_setup_weld_job_review(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: MultiSetupWeldJobReviewArgs = parse_args(args)?;
    let packet = cam::review_multi_job(ctx.app.docs.engine(), args.job.as_deref(), args.settings)?;
    serde_json::to_value(packet).map(Outcome::Done).map_err(|err| err.to_string())
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct MultiSetupWeldJobSaveArgs {
    /// A saved job ID. Omit it when saving a new job.
    job: Option<String>,
    settings: cam::MultiJobSettings,
    preview_fingerprint: String,
}

fn cam_multi_setup_weld_job_save(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: MultiSetupWeldJobSaveArgs = parse_args(args)?;
    let packet = cam::save_multi_job(
        ctx.app.docs.engine_mut(), args.job.as_deref(), args.settings, &args.preview_fingerprint,
    )?;
    serde_json::to_value(packet).map(Outcome::Done).map_err(|err| err.to_string())
}

fn cam_spot_weld_jobs(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    let doc = cam::cam_document(ctx.app.docs.engine())?;
    serde_json::to_value(MultiSetupWeldJobs { jobs: cam::spot_job::jobs(&doc) })
        .map(Outcome::Done).map_err(|err| err.to_string())
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct SpotJobReviewArgs {
    /// Saved spot station job ID. Omit when previewing a new job.
    job: Option<String>,
    /// Provide draft settings or omit to read the saved job's observed evidence.
    settings: Option<cam::spot_job::Settings>,
}

fn cam_spot_weld_job_review(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: SpotJobReviewArgs = parse_args(args)?;
    let packet = cam::spot_job::read(ctx.app.docs.engine(), args.job.as_deref(), args.settings)?;
    serde_json::to_value(packet).map(Outcome::Done).map_err(|err| err.to_string())
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct SpotJobSaveArgs {
    /// Saved job ID to replace. Omit when creating a job.
    job: Option<String>,
    settings: cam::spot_job::Settings,
    preview_fingerprint: String,
}

fn cam_spot_weld_job_save(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: SpotJobSaveArgs = parse_args(args)?;
    let packet = cam::spot_job::save(
        ctx.app.docs.engine_mut(), args.job.as_deref(), args.settings, &args.preview_fingerprint,
    )?;
    serde_json::to_value(packet).map(Outcome::Done).map_err(|err| err.to_string())
}

fn weld_review_schema() -> Value {
    let vector = json!({"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3});
    let gravity_station = json!({
        "travelDeg":{"type":"integer","enum":[0,90,180,270]},
        "torchToGravityDeg":{"type":"number","minimum":0,"maximum":180}
    });
    let mut motion_station = gravity_station.clone();
    motion_station["workpieceDeg"] = json!({"type":"number"});
    let rotation = json!({"type":"object","properties":{
        "centre":vector,"axis":vector,"indexDeg":{"type":"number"},
        "sweepDeg":{"enum":[-360,360]},"rateDegSec":{"type":"number"}
    },"required":["centre","axis","indexDeg","sweepDeg","rateDegSec"],"additionalProperties":false});
    json!({"type":"object","properties":{"text":{"type":"string"},"events":{"type":"integer"},"arc":{"type":"boolean"},
        "sourceFingerprint":{"type":"string"},"runIds":{"type":"array","items":{"type":"string"}},
        "tipMm":{"type":"number"},"depositedMm":{"type":"number"},"airMm":{"type":"number"},
        "pipeLayers":{"type":"object","properties":{
            "motion":{"enum":["fixedPipe","rotatedPipe"]},
            "rootRadiusMm":{"type":"number"},"outsideRadiusMm":{"type":"number"},"gravityDirection":vector,
            "passes":{"type":"array","minItems":2,"maxItems":128,"items":{"type":"object","properties":{
                "run":{"type":"string"},"radiusMm":{"type":"number"},"heightMm":{"type":"number"},"lengthMm":{"type":"number"},
                "rotation":rotation,
                "stations":{"type":"array","minItems":4,"maxItems":4,"items":{"type":"object",
                    "properties":motion_station,"required":["travelDeg","torchToGravityDeg"],"additionalProperties":false}}
            },"required":["run","radiusMm","heightMm","lengthMm","stations"],"additionalProperties":false}}
        },"required":["motion","rootRadiusMm","outsideRadiusMm","gravityDirection","passes"],"additionalProperties":false,
            "if":{"properties":{"motion":{"const":"rotatedPipe"}}},
            "then":{"properties":{"passes":{"items":{"required":["rotation"],
                "properties":{"stations":{"items":{"required":["workpieceDeg"]}}}}}}}},
        "workpiece":{"type":"object","properties":{
            "motion":{"enum":["fixedPipe","rotatedPipe"]},
            "gravityDirection":vector,
            "rotation":rotation,
            "stations":{"type":"array","minItems":4,"maxItems":4,"items":{"type":"object","properties":motion_station,
                "required":["travelDeg","torchToGravityDeg"],"additionalProperties":false}}
        },"required":["motion","gravityDirection","stations"],"additionalProperties":false,
            "if":{"properties":{"motion":{"const":"rotatedPipe"}}},
            "then":{"required":["rotation"],"properties":{"stations":{"items":{"required":["workpieceDeg"]}}}}}},
        "required":["text","events","arc"],"additionalProperties":false})
}

fn cam_state(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    ctx.app.cam.refresh_geometry(ctx.app.docs.engine());
    Ok(Outcome::Done(parse(&cam::cam_state_json(ctx.app.docs.engine(), &ctx.app.cam))))
}

fn added(id: String) -> Result<Outcome, String> {
    serde_json::to_value(Added { id }).map(Outcome::Done).map_err(|e| e.to_string())
}

fn cam_add_setup(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: NamedArgs = parse_args(args)?;
    let id = cam::add_setup(ctx.app.docs.engine_mut(), a.name.as_deref())?;
    ctx.app.cam.select(Some(id.clone()));
    added(id)
}

fn cam_add_tool(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: NamedArgs = parse_args(args)?;
    let id = cam::add_tool(ctx.app.docs.engine_mut(), a.name.as_deref())?;
    ctx.app.cam.select(Some(id.clone()));
    added(id)
}

fn cam_add_machine(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: AddMachineArgs = parse_args(args)?;
    let id = cam::add_machine(ctx.app.docs.engine_mut(), &a.base, a.name.as_deref())?;
    ctx.app.cam.select(Some(id.clone()));
    added(id)
}

fn cam_update_machine(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: UpdateMachineArgs = parse_args(args)?;
    cam::update_machine(ctx.app.docs.engine_mut(), &a.id, &a.patch, None)?;
    Ok(Outcome::Done(json!({})))
}

fn cam_add_operation(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: AddOperationArgs = parse_args(args)?;
    let id = cam::add_operation(ctx.app.docs.engine_mut(), &a.setup, &a.tool, &a.strategy, a.name.as_deref())?;
    ctx.app.cam.select(Some(id.clone()));
    added(id)
}

fn cam_add_program(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: AddProgramArgs = parse_args(args)?;
    let id = cam::add_program_with(ctx.app.docs.engine_mut(), a.name.as_deref(), &a.post, &a.operations, &a.properties)?;
    ctx.app.cam.select(Some(id.clone()));
    added(id)
}

fn cam_update_program(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: UpdateProgramArgs = parse_args(args)?;
    cam::set_program_properties(ctx.app.docs.engine_mut(), &a.id, &a.properties)?;
    Ok(Outcome::Done(json!({})))
}

fn cam_open(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: OpenArgs = parse_args(args)?;
    if let Some(id) = &a.id {
        let doc = cam::cam_document(ctx.app.docs.engine())?;
        if doc.setup(id).is_none() && doc.tool(id).is_none() && doc.operation(id).is_none() && !doc.machines.iter().any(|m| m.id.as_str() == id) {
            return Err(format!("no setup, tool, operation or document machine `{id}` (see cam_state)"));
        }
        ctx.app.cam.select(Some(id.clone()));
    } else if ctx.app.docs.engine().ref_select_active() {
        ctx.app.docs.engine_mut().finish_ref_select();
    }
    ctx.app.cam.set_open(a.id);
    ctx.app.show_pane(crate::panels::dock::PaneKind::Cam);
    Ok(Outcome::Done(json!({ "open": ctx.app.cam.open_setup() })))
}

fn cam_update_setup(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: UpdateSetupArgs = parse_args(args)?;
    cam::update_setup(ctx.app.docs.engine_mut(), &a.id, &a.patch, None)?;
    Ok(Outcome::Done(json!({})))
}

fn cam_set_ref(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: SetRefArgs = parse_args(args)?;
    let engine = ctx.app.docs.engine_mut();
    let is_operation = cam::cam_document(engine)?.operation(&a.id).is_some();
    if is_operation {
        cam::begin_operation_pick(engine, &a.id, &a.field)?;
    } else {
        cam::begin_setup_pick(engine, &a.id, &a.field)?;
    }
    // The seed is the field's current names; the call's names REPLACE them.
    while !engine.ref_select_names().is_empty() {
        engine.ref_select_remove(0);
    }
    for name in &a.names {
        engine.ref_select_add_name(name.clone());
    }
    engine.finish_ref_select();
    let frame_error = if is_operation {
        cam::sync_operation_faces(engine, &a.id)?;
        None
    } else {
        cam::sync_setup_frame(engine, &a.id)
    };
    ctx.app.cam.refresh_geometry(ctx.app.docs.engine());
    Ok(Outcome::Done(json!({ "frameError": frame_error })))
}

fn cam_update_operation(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: UpdateOperationArgs = parse_args(args)?;
    cam::update_operation(ctx.app.docs.engine_mut(), &a.id, &a.patch, None)?;
    Ok(Outcome::Done(json!({})))
}

fn cam_update_tool(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: UpdateToolArgs = parse_args(args)?;
    cam::update_tool(ctx.app.docs.engine_mut(), &a.id, &a.patch, None)?;
    Ok(Outcome::Done(json!({})))
}

fn cam_duplicate_tool(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: IdArgs = parse_args(args)?;
    let id = cam::duplicate_tool(ctx.app.docs.engine_mut(), &a.id)?;
    ctx.app.cam.select(Some(id.clone()));
    added(id)
}

fn cam_calculate_feeds(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: FeedsArgs = parse_args(args)?;
    let adjustments = cam::calculate_tool_feeds(ctx.app.docs.engine_mut(), &a.id, &a.material)?;
    let doc = cam::cam_document(ctx.app.docs.engine())?;
    let feeds = doc.tool(&a.id).map(|t| serde_json::to_value(&t.feeds).unwrap_or(Value::Null)).unwrap_or(Value::Null);
    Ok(Outcome::Done(json!({ "feeds": feeds, "adjustments": adjustments })))
}

fn cam_library(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    use crate::panels::cam_library;
    let a: LibraryArgs = parse_args(args)?;
    let store = ctx.app.model_store.as_ref();
    let need_id = || a.id.clone().ok_or_else(|| format!("`{}` needs `id`", a.action));
    match a.action.as_str() {
        "list" => {
            let library = cam_library::load(store)?;
            Ok(Outcome::Done(json!({ "name": library.library.name, "tools": library.library.tools })))
        }
        "save" => {
            let id = need_id()?;
            let doc = cam::cam_document(ctx.app.docs.engine())?;
            let tool = doc.tool(&id).ok_or_else(|| format!("no tool `{id}`"))?;
            cam_library::save_tool(store, tool)?;
            ctx.app.cam.refresh_user_library(store);
            Ok(Outcome::Done(json!({})))
        }
        "add" => {
            let id = need_id()?;
            let new_id = cam::add_tool_from_library(ctx.app.docs.engine_mut(), store, &id)?;
            ctx.app.cam.select(Some(new_id.clone()));
            added(new_id)
        }
        "remove" => {
            cam_library::remove_tool(store, &need_id()?)?;
            ctx.app.cam.refresh_user_library(store);
            Ok(Outcome::Done(json!({})))
        }
        "import" => {
            let name = a.name.clone().unwrap_or_else(|| "tools.json".to_string());
            let text = a.text.clone().ok_or_else(|| "`import` needs `text`".to_string())?;
            let (ids, issues) = cam::import_tools(ctx.app.docs.engine_mut(), &name, &text)?;
            Ok(Outcome::Done(json!({ "ids": ids, "skipped": issues })))
        }
        "export" => {
            let text = if a.id.as_deref() == Some("user") { cam_library::export_text(store)? } else { cam::export_document_tools(ctx.app.docs.engine())? };
            Ok(Outcome::Done(json!({ "text": text })))
        }
        other => Err(format!("no library action `{other}` (list, save, add, remove, import, export)")),
    }
}

fn cam_remove(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: IdArgs = parse_args(args)?;
    cam::remove_record(ctx.app.docs.engine_mut(), &a.id)?;
    if ctx.app.cam.selected() == Some(a.id.as_str()) {
        ctx.app.cam.select(None);
    }
    Ok(Outcome::Done(json!({})))
}

fn cam_select(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: SelectArgs = parse_args(args)?;
    if let Some(id) = &a.id {
        if !cam::cam_document(ctx.app.docs.engine())?.has(id) {
            return Err(format!("no CAM record `{id}` (see cam_state)"));
        }
    }
    ctx.app.cam.select(a.id);
    Ok(Outcome::Done(json!({ "selected": ctx.app.cam.selected() })))
}

fn cam_generate(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: GenerateArgs = parse_args(args)?;
    let doc = cam::cam_document(ctx.app.docs.engine())?;
    if doc.operations.is_empty() {
        return Err("nothing to generate: add an operation first".to_string());
    }
    let (queued, refused) = cam::generate(ctx.app.docs.engine_mut(), a.ids.as_deref())?;
    // Read before any frame runs: a fast job can land on the very next frame,
    // so this is the one moment the job in flight is certain.
    let engine = ctx.app.docs.engine();
    // The chord each queued job's part mesh is tessellated at (a quarter of
    // its operation's tolerance, half for scallop), for a reader to check.
    let chords: serde_json::Map<String, Value> = queued
        .iter()
        .filter_map(|id| doc.operation(id).and_then(|op| crate::panels::cam_generate::job_chord(id, op).ok()).map(|c| (id.clone(), json!(c))))
        .collect();
    Ok(Outcome::Done(json!({
        "queued": queued,
        "chords": chords,
        "refused": refused.iter().map(|(id, why)| json!({ "id": id, "reason": why })).collect::<Vec<_>>(),
        "inFlight": engine.cam.in_flight(),
        "queue": engine.cam.queued(),
    })))
}

fn cam_hold_replies(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: HoldArgs = parse_args(args)?;
    ctx.app.docs.engine_mut().cam_hold_replies(a.hold);
    Ok(Outcome::Done(json!({ "hold": a.hold })))
}

fn cam_cancel(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    let dropped = ctx.app.docs.engine_mut().cam_cancel();
    Ok(Outcome::Done(json!({ "dropped": dropped })))
}

fn cam_toolpath(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: IdArgs = parse_args(args)?;
    crate::panels::cam_generate::toolpath_json(ctx.app.docs.engine(), &a.id)
        .map(Outcome::Done)
        .ok_or_else(|| format!("no generated toolpath for `{}` (see cam_state statuses)", a.id))
}

fn cam_toolpath_visible(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: VisibleArgs = parse_args(args)?;
    let doc = cam::cam_document(ctx.app.docs.engine())?;
    if doc.operation(&a.id).is_none() {
        return Err(format!("no operation `{}`", a.id));
    }
    ctx.app.cam.set_toolpath_visible(&a.id, a.visible);
    Ok(Outcome::Done(json!({ "id": a.id, "visible": a.visible, "hidden": ctx.app.cam.hidden_toolpaths().iter().collect::<Vec<_>>() })))
}

fn cam_scrub(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: ScrubArgs = parse_args(args)?;
    ctx.app.cam.set_scrub(a.fraction);
    let doc = cam::cam_document(ctx.app.docs.engine())?;
    let point = ctx.app.cam.selected().and_then(|op| {
        crate::panels::cam_generate::scrub_world(ctx.app.docs.engine(), &doc, op, a.fraction?).map(|(p, index)| json!({ "point": [p.x, p.y, p.z], "segment": index }))
    });
    Ok(Outcome::Done(json!({ "scrub": a.fraction, "at": point })))
}

// Small CAM control replies share a stable envelope. The larger CAM state,
// library and toolpath models are separate contracts.
fn cam_result_object(properties: Value) -> Value {
    let required: Vec<_> = properties.as_object().unwrap().keys().cloned().collect();
    json!({"type":"object","properties":properties,"required":required})
}
fn cam_open_result_schema() -> Value {
    cam_result_object(json!({"open":{"type":["string","null"]}}))
}
fn cam_select_result_schema() -> Value {
    cam_result_object(json!({"selected":{"type":["string","null"]}}))
}
fn cam_set_ref_result_schema() -> Value {
    cam_result_object(json!({"frameError":{"type":["string","null"]}}))
}
fn cam_generate_result_schema() -> Value {
    let strings = json!({"type":"array","items":{"type":"string"}});
    cam_result_object(json!({
        "queued":strings,"chords":{"type":"object","additionalProperties":{"type":"number"}},
        "refused":{"type":"array","items":cam_result_object(json!({"id":{"type":"string"},"reason":{"type":"string"}}))},
        "inFlight":{"type":["string","null"]},"queue":strings
    }))
}
fn cam_cancel_result_schema() -> Value {
    cam_result_object(json!({"dropped":{"type":"integer","minimum":0}}))
}
fn cam_hold_replies_result_schema() -> Value {
    cam_result_object(json!({"hold":{"type":"boolean"}}))
}
fn cam_toolpath_visible_result_schema() -> Value {
    cam_result_object(json!({"id":{"type":"string"},"visible":{"type":"boolean"},"hidden":{"type":"array","items":{"type":"string"}}}))
}
fn cam_scrub_result_schema() -> Value {
    cam_result_object(json!({"scrub":{"type":["number","null"]},"at":{"anyOf":[
        {"type":"null"},cam_result_object(json!({
            "point":{"type":"array","items":{"type":["number","null"]},"minItems":3,"maxItems":3},
            "segment":{"type":"integer","minimum":0}
        }))
    ]}}))
}

pub static COMMANDS: &[CommandSpec] = &[
    app_command!("cam", "cam_autoprogram", "Preview automatic programming from a setup, including additional fixed-axis setups for certified side features and named refusals for unreachable features. Document tools are preferred; builtin fallback tools are labelled. Select or untick setups (selectSetup) and features, then create setups, carried-stock links, tools and ordered operations in one undo step. State reports busy/stale; model edits re-recognise bound features at generation, or refuse missing features by name.", crate::panels::cam_autoprogram::CommandArgs, crate::panels::cam_autoprogram::command, Mutate, MUTATE_NOWAIT, super::cam_autoprogram_output_schema::result),
    app_command!("cam", "cam_weld_review", "Offline review of fitted fillet chains, intermittent stretches, flush groove layers and circumferential V stringers, in setup coordinates. For a double groove, choose path.grooveOpening. For a circumferential pass, path.pipeMotion selects fixedPipe or rotatedPipe. The rotated review indexes the pipe to the crown and reports signed workpiece rotation and torch-to-gravity angles. For either pipe motion, path.technique.layers from 2 to 128 gives root-to-cap circular passes with per-layer radii, lengths and gravity stations in pipeLayers. In rotated mode each layer has its own signed rate and carries the accumulated pipe angle into the next layer. Angles in degrees, distances in mm and speed in mm/s. Returns non-executable text with unverified clearance and reach.", WeldReviewArgs, cam_weld_review, Read, READ, weld_review_schema),
    app_command!("cam", "cam_weld_job_review", "Read the saved assembly weld job or preview supplied settings. Map modeled tacks to final fillets with settings.tackFor. Tack rows precede deposition in fabrication order, show their exact stations in mm, and require separate approved procedure revisions. Reports pinned and observed procedure revisions, named weld refusals, qualification position checks, and between-joint tip-clearance warnings. Pipe rows report workpiece gravity stations and both solved wall thicknesses. A pipe with 2 to 128 layers in its torch technique reports the root-to-cap passes in pipeLayers. List circumferential welds in settings.rotatedPipes to plan stationary crown poses. Consecutive connected coaxial V seams can share a setup. A row with a crown clock change reports parkedReindex and requires a checked parked turn. Use settings.rotarySeamOrder to assign a complete ordered list of rotating seam IDs to each overridden setup. Omit an entry to use fabrication order. Inclined positions include measured travel and torch-entry angles and the nearest geometric category. Offline review in mm and seconds.", WeldJobReviewArgs, cam_weld_job_review, Read, READ, schema_of::<cam::ReviewPacket>),
    app_command!("cam", "cam_weld_job_estimate", "Read the estimate for a saved assembly weld job, per weld in saved order and in total. Tack-first jobs also report tack and deposition subtotals. Arc time uses planned run lengths and reviewed travel rates. Transfer time covers process-off tip travel at the job's transfer rate. Deposited volume is measured from modeled beads. Mass uses procedure filler density or the common known base density. Wire and gas usage cover arc-on time. Efficiency is the ratio of deposited mass to fed wire mass, with an advisory outside 0.5 to 1.0. Incomplete quantities are null and carry named findings. Stale jobs retain their saved row identity and have no current quantities. The SDK and CSV carry full precision. The pane and drawing display six significant digits.", WeldJobEstimateArgs, cam_weld_job_estimate, Read, READ, schema_of::<cam::WeldJobEstimate>),
    app_command!("cam", "cam_weld_job_save", "Save a complete assembly weld job after a fresh matching preview. Pins the effective seam order, approved procedure revision and solved motion source for each joint in one undo step.", WeldJobSaveArgs, cam_weld_job_save, Mutate, MUTATE, schema_of::<cam::ReviewPacket>),
    app_command!("cam", "cam_weld_machine_travel_plan", "Propose unwrapped travel for a rotating setup in a current saved weld job. Supply normal machine placement settings and list receiving weld IDs in flexible to allow alternate turns at their authored park postures. Other turns and the seam order stay fixed. Reports the selected passes, or the first pass that every permitted angular sequence fails to reach. Checks rotary travel and rate. A proposed plan still needs the machine motion and clearance review.", cam::weld_machine::TravelPlanRequest, weld_machine_travel_plan, Read, READ, schema_of::<cam::weld_machine::TravelProposal>),
    app_command!("cam", "cam_weld_machine_apply_travel_plan", "Apply a current rotary travel proposal to a copy of the supplied placement settings. Supply the current travel-plan request and returned token. The result is the settings object for cam_weld_machine_start. Applying never saves a job or a machine report.", ApplyTravelProposalArgs, weld_machine_apply_travel_plan, Read, READ, schema_of::<cam::weld_machine::Settings>),
    app_command!("cam", "cam_weld_machine_start", "Begin the background offline check for a current saved single- or multi-setup weld job. Assign each setup a welding profile and supply its base registration, start and end axes, entry and exit times and positioner index where fitted. For a rotating pipe, indexDeg is the unwrapped starting machine coordinate and the profile supplies positionerSpeedDegSec. For a parked reindex or unwind between adjacent rotating seams, supply settings.setups[setupId].unwinds with fromWeld, toWeld, turns (-1, 0 or 1 extra turns), parkAxes and seconds. The default clock change is the shortest signed move, positive at a half turn. Matching clocks need an extra whole turn. Axis coordinates are mm or degrees and times are seconds. Returns the transient check ID.", MachineCheckArgs, weld_machine_start, Mutate, MUTATE_NOWAIT, schema_of::<MachineCheckId>),
    app_command!("cam", "cam_weld_machine_state", "Read progress or the offline report with named pose, axis, timing and clearance findings. Fixed and held-index stock clearance uses exact modeled solids with conservative motion bounds. fixedClearance reports the declared coverage and exact query counts. A fixed clearance breach reports the named link and obstacle, the gap or overlap and a located contact when available. A pair whose separation cannot be proven has a named Unverified finding. Earlier modelled beads become obstacles at process-off. depositedBeads records the source pass, its estimated model-axis envelope in mm, and any geometry limit. The wire and arc intentionally meet the joint. Clearance uses the declared solids, with no separate wire or arc geometry. A pass returning over its own unfinished deposit is Unverified. Fixed-stock phases include motionTimeline rows for entry, moves and exit with the source, process state, elapsed times and verdict. A row retains checked poses and a findingPose when the checker measured one. Unreached rows are Unverified. Fully checked fixed phases also include resolved events. A rotating pass reports signed positioner motion, static crown reach, and clearance against declared stock and fixtures. The motion timeline includes the park legs and any timed reindex or unwind, with signed start and end angles and a named clearance witness. Static reach reports validated axis coordinates and TCP error, an arm condition number with its limit, and branch selection relative to the preceding crown. A refused or unresolved crown reports its reason. Use protected for fixed fixtures and positionerFixtures for carried fixtures. Fixture findings report exact solid gaps or overlaps when available, with angles and located witnesses. The processOff legs report held-index approach, retract, layer links, transfers between coaxial seams and timed setup entry and exit. A transfer between seams includes fromWeld in the leg, timeline and any associated finding source. Entry and exit interpolate the authored machine axes while the pipe holds its starting or ending index. The checker bounds the resulting TCP and link sweep and checks timed axis limits and clearance. Machine link coverage includes declared links against stock and fixtures and non-adjacent arm links against each other. Machine-link findings name the pair, pass and angle and report exact gaps or overlaps when available. The positioner motionTimeline orders the setup rows with elapsed times, verdicts, phase finding indexes and retained machine poses. A pose gives the motion fraction, signed positioner angle, axes and TCP. Positions are in the machine base, in mm.", MachineCheckId, weld_machine_state, Read, READ, schema_of::<cam::weld_machine::CheckState>),
    app_command!("cam", "cam_weld_machine_cancel", "Cancel an active machine check. Late results from its worker are discarded.", MachineCheckId, weld_machine_cancel, Mutate, MUTATE_NOWAIT),
    app_command!("cam", "cam_weld_machine_save", "Save a completed machine report with its current preview token. Pins the saved weld job, machine profile, setup registration, obstacle geometry and checker revision in one undo step.", MachineCheckSaveArgs, weld_machine_save, Mutate, MUTATE, schema_of::<cam::weld_machine::Report>),
    app_command!("cam", "cam_weld_machine_saved", "Read the saved offline machine report and whether its pinned inputs remain current. Stale reports retain their original findings and report the observed input bindings when available.", WeldQualityArgs, weld_machine_saved, Read, READ, schema_of::<cam::weld_machine::Saved>),
    app_command!("cam", "cam_weld_job_quality", "Read required checkpoints, inspection history, findings and release records for a saved singleSetup or multiSetup weld job. Returns the current review token for writes. Use the row weld IDs to start a clash review covering the job with scene.weld_clash_start.", WeldQualityArgs, weld_job_quality, Read, READ, schema_of::<cam::quality::Report>),
    app_command!("cam", "cam_weld_job_checklist", "Configure fit-up and visual inspection on every weld in a saved job, with an optional weld-to-NDT-method map. Supply a current token from cam_weld_job_quality. A changed checklist starts a new inspection revision in one undo step.", WeldChecklistArgs, weld_job_checklist, Mutate, MUTATE_NOWAIT, schema_of::<cam::quality::Report>),
    app_command!("cam", "cam_weld_job_checkpoint", "Record the reviewer's ACCEPTED, REJECTED, REWORK or HOLD decision for a fitUp, visual or ndt checkpoint on the current saved job. A later acceptance needs current earlier acceptances. Supply the current token, inspection method, reviewer, date and optional evidence reference.", WeldCheckpointArgs, weld_job_checkpoint, Mutate, MUTATE_NOWAIT, schema_of::<cam::quality::Report>),
    app_command!("cam", "cam_weld_job_release", "Record a release of the current saved weld job. Supply a fresh token after all required checkpoints are accepted and a completed current clash review covers every job weld. Each outside-scope qualification or overlap finding needs its own waiver by finding ID and reason. The reviewer, evidence, clash check and waivers are pinned in the release record.", WeldReleaseArgs, weld_job_release, Mutate, MUTATE_NOWAIT, schema_of::<cam::quality::Report>),
    app_command!("cam", "cam_spot_weld_jobs", "List the IDs and names of saved resistance spot station jobs.", NoArgs, cam_spot_weld_jobs, Read, READ, schema_of::<MultiSetupWeldJobs>),
    app_command!("cam", "cam_spot_weld_job_review", "Preview or read one authored spot weld in a CAM setup. The ordered station rows verify two opposed electrode contacts against the active stock and name blocking findings. Saved jobs report changes to their pinned procedure revision, setup frame, stage and contacts. Approach, gun clearance, transfers, weld schedules and controller output are outside this offline review.", SpotJobReviewArgs, cam_spot_weld_job_review, Read, READ, schema_of::<cam::spot_job::Review>),
    app_command!("cam", "cam_spot_weld_job_save", "Save an offline resistance spot station job from a fresh, complete preview. Pass the same settings and preview fingerprint, and the same job ID when replacing a saved job.", SpotJobSaveArgs, cam_spot_weld_job_save, Mutate, MUTATE, schema_of::<cam::spot_job::Review>),
    app_command!("cam", "cam_multi_setup_weld_jobs", "List the IDs and names of the document's saved multi-setup assembly weld jobs.", NoArgs, cam_multi_setup_weld_jobs, Read, READ, schema_of::<MultiSetupWeldJobs>),
    app_command!("cam", "cam_multi_setup_weld_job_review", "Review a saved multi-setup weld job or preview supplied weld-to-setup assignments in fabrication order. Assign both rows of a verified double groove to distinct setups using the returned row keys in joint.weld. The two openings inherit the parent weld's procedure and have a process-off refixture between them. Map modeled tacks to final fillets with settings.weldSettings.tackFor to place them in the tack phase. List rotating circumferential rows in settings.weldSettings.rotatedPipes. Consecutive connected coaxial V seams can share a setup. A row with a crown clock change reports parkedReindex and requires a checked parked turn. Use settings.weldSettings.rotarySeamOrder to set the complete sequence of rotating seams within a setup. Reordering preserves setup boundaries. Assign fixed welds to a separate setup. Adjacent welds in the same setup have process-off transfers or a parked reindex requirement. A setup change gives a refixture checkpoint and names the following welds with reviewed, upward or unverified approaches in the destination setup frame. The upward findings are advisory. Each weld reports the observed qualification positions, with measured angles and the nearest category for inclined runs. Pipe rows include workpiece gravity stations and both solved wall thicknesses. A pipe with 2 to 128 layers in its torch technique reports the root-to-cap passes and their workpiece motion in the joint's pipeLayers.", MultiSetupWeldJobReviewArgs, cam_multi_setup_weld_job_review, Read, READ, schema_of::<cam::MultiReviewPacket>),
    app_command!("cam", "cam_multi_setup_weld_job_save", "Save a complete multi-setup assembly weld job using the fresh preview fingerprint for its settings and target job. Pins the reviewed setup frames, effective seam order, procedure revisions, qualification bindings and transfer findings.", MultiSetupWeldJobSaveArgs, cam_multi_setup_weld_job_save, Mutate, MUTATE, schema_of::<cam::MultiReviewPacket>),
    app_command!("cam", "cam_state", "The document's CAM block in the shared model's form: every setup (with the ids of its operations), the tools, the operations (each naming its setup, tool and a `kind`-tagged strategy), the NC programs and the id counter; `strategies` lists the strategy kinds; plus the CAM pane's selected row, its last notice, and `error` when the block cannot be read (then every edit is refused); `generation` (busy, the operation in flight, the queue, progress, every result's summary) and `statuses` (per operation: idle / queued / running / ok / stale / error with its motion count or reason) describe the background generation, which never writes the document.", NoArgs, cam_state, Read, READ, super::cam_state_output_schema::state),
    app_command!("cam", "cam_add_setup", "Add a setup (the toolbar's New setup) and select it. Returns its id. The work coordinate system, stock and heights are edited in the setup dialog once it lands.", NamedArgs, cam_add_setup, Mutate, MUTATE, schema_of::<Added>),
    app_command!("cam", "cam_add_tool", "Add a tool to the document's library (the toolbar's New tool) with the next free tool number, and select it. Returns its id.", NamedArgs, cam_add_tool, Mutate, MUTATE, schema_of::<Added>),
    app_command!("cam", "cam_add_operation", "Add an operation of strategy kind `strategy` (every parameter at its default) to `setup` using `tool` and select it; refused, naming what is missing, when the setup, the tool or the kind does not exist. Returns its id.", AddOperationArgs, cam_add_operation, Mutate, MUTATE, schema_of::<Added>),
    app_command!("cam", "cam_add_program", "Add an NC program: an ordered group of existing operations posted through one post-processor to one file (the post lane assembles and writes it). Returns its id.", AddProgramArgs, cam_add_program, Mutate, MUTATE, schema_of::<Added>),
    app_command!("cam", "cam_update_program", "Set or clear (null) an NC program's post properties: a mill-turn lathe post's builder codes, a program number. A built-in post's names and enum values are checked against its own property list.", UpdateProgramArgs, cam_update_program, Mutate, MUTATE),
    app_command!("cam", "cam_add_machine", "Copy a machine into the document (the Machines section's New machine): `base` is a built-in id or a document machine's id; the copy gets a document id (`M5`), keeps the base's kinematics, limits, post and collision solids, and is selected. A setup names it through `cam_update_setup { patch: { machine } }`.", AddMachineArgs, cam_add_machine, Mutate, MUTATE, schema_of::<Added>),
    app_command!("cam", "cam_update_machine", "Apply a nested patch of the machine editor's keys to a DOCUMENT machine `id` (see the argument): one undo step; a refused value names its field (`spindle.maxRpm: ...`, `post: no post ...`, `machine: <the model's rule>`) with nothing applied; a new `kind` starts that kind's axis layout. A built-in is refused: copy it first with `cam_add_machine`.", UpdateMachineArgs, cam_update_machine, Mutate, MUTATE),
    app_command!("cam", "cam_update_tool", "Patch a tool through its form's keys (what typing in the tool dialog does): name, number, kind, description, material, the geometry, the holder (family, bore, height: designed through the holder library), spindle and feeds, coolant. Validated by the library's validate_tool; a refusal names the field with nothing applied.", UpdateToolArgs, cam_update_tool, Mutate, MUTATE),
    app_command!("cam", "cam_duplicate_tool", "Copy a tool under a fresh id and the next free tool number (`<name> (copy)`) and select it. Returns the new id.", IdArgs, cam_duplicate_tool, Mutate, MUTATE, schema_of::<Added>),
    app_command!("cam", "cam_calculate_feeds", "Feeds and speeds for a tool cutting `material` on a default 3-axis mill, through the feeds calculator, written into the tool. Returns the feeds and the calculator's adjustments.", FeedsArgs, cam_calculate_feeds, Mutate, MUTATE, super::cam_tool_output_schema::calculate_feeds),
    app_command!("cam", "cam_library", "The USER tool library (kept across documents in the model store): `list`; `save` a document tool into it; `add` one of its tools to the document (fresh id and number); `remove`; `import` a Fusion 360 (.json / .tools), CSV or library file's `text` into the document's tools; `export` the document's tools (or the user library with id `user`) as library text. The pane's Import… and Export buttons do the same through the file chooser and the save door.", LibraryArgs, cam_library, Mutate, MUTATE, super::cam_tool_output_schema::library),
    app_command!("cam", "cam_update_operation", "Patch an operation through its form's keys (what typing in the operation dialog does): name, enabled, tool, liveTool (true/false/null) or liveToolMode (live/off/auto), feed and height overrides, the bodies and faces by name, tolerance, stock to leave, and `strategy.*` — the strategy's own parameters by the model's field names, which the dialog walks generically — and `linking.*`. Read back as the model's types and validated; a refusal names the field or group with nothing applied.", UpdateOperationArgs, cam_update_operation, Mutate, MUTATE),
    app_command!("cam", "cam_open", "Open a setup's, a tool's or an operation's dialog in the CAM pane (a setup: its work coordinate system by picking, stock, heights and bodies, with the frame and stock drawn in the viewport; a tool: its kind, geometry, holder, feeds and coolant; an operation: Tool / Geometry / Heights / Passes / Linking over its strategy's parameters), or close the open one with no id.", OpenArgs, cam_open, Mutate, MUTATE_NOWAIT, cam_open_result_schema),
    app_command!("cam", "cam_update_setup", "Patch a setup through its form's keys (what typing in the setup dialog does): name, work offset number, the orientation references, the stock kind and its parameters, the heights, the bodies. A value the field refuses is refused here by field name with nothing applied; the frame the references resolve to is written back as `modelToMachine`. The Machine group: `machine` is `none`, a built-in id (3-axis VMC, 4th-axis A table, trunnions A/C and B/C, head-head, head-table, lathe, mill-turn C/Y) or `custom` (a copy under a document id with `machineBase`, `machineName`, `machinePost` and `rotary1Min/Max`, `rotary2Min/Max` editable, empty = continuous); generation, the simulation player and an empty-post NC program use it.", UpdateSetupArgs, cam_update_setup, Mutate, MUTATE),
    app_command!("cam", "cam_set_ref", "Pick a setup's or an operation's reference field by entity name, without a pointer: arms the picker on the field, takes the names, finishes. A setup's frame is re-resolved (`frameError` says why when a reference does not resolve); an operation's picked faces get their owning solid from the scene. `boundaryProfile` (a strategy with a containment) takes a sketch profile and samples its loops, in the setup's machine XY within a quarter of the operation's tolerance, into the containment boundary; anything but one sketch profile across the setup's Z is refused by name and leaves the boundary as it was.", SetRefArgs, cam_set_ref, Mutate, MUTATE, cam_set_ref_result_schema),
    app_command!("cam", "cam_remove", "Delete a setup (and its operations), an operation, a tool (refused while an operation uses it) or an NC program by id.", IdArgs, cam_remove, Mutate, DESTRUCTIVE),
    app_command!("cam", "cam_select", "Select a row of the CAM pane by id (a setup, operation, tool or program), or clear the selection with no id. The selection is what New operation reads: the setup it goes into and the tool it uses.", SelectArgs, cam_select, Mutate, MUTATE_NOWAIT, cam_select_result_schema),
    app_command!("cam", "cam_generate", "Queue the generation of every enabled operation (or `ids`) on the background runner, one operation per job: returns the ids queued (an id named twice, or already queued or in flight, is queued once), per operation that cannot be queued why (no targets, a missing tool, a body not on screen), the chord each queued job's part mesh is tessellated at (`chords`: a quarter of its operation's tolerance, half for scallop, which certifies the mesh sag itself), and the job in flight and the queue as they stand when the command returns — before any frame can land a fast job's reply. The results land over the following frames — `cam_state` `generation` (busy, in flight, queue, progress) and `statuses` (per operation: idle / queued / running / ok / stale / error) say when; `wait_state` on `/__brepCam/generation/busy` eq false waits for them. A toolpath is never stored in the document.", GenerateArgs, cam_generate, Mutate, MUTATE_NOWAIT, cam_generate_result_schema),
    app_command!("cam", "cam_cancel", "Cancel the generation: the queue is dropped at once; the operation in flight stops at its next work chunk where the runner can reach it (the native thread) and its reply is dropped either way; results already landed stay. Returns how many jobs were dropped.", NoArgs, cam_cancel, Mutate, MUTATE_NOWAIT, cam_cancel_result_schema),
    app_command!("cam", "cam_hold_replies", "TEST HOLD for scripts: while `hold` is true the runner's finished generation replies are kept back, so a job stays in flight on the app's side however fast it ran — a scripted `cam_cancel` then always meets it, and on release its reply is dropped as cancelled. `hold: false` delivers what was kept. Not a user feature; the browser worker ignores it.", HoldArgs, cam_hold_replies, Mutate, MUTATE_NOWAIT, cam_hold_replies_result_schema),
    app_command!("cam", "cam_toolpath", "One operation's generated toolpath: the typed motion stream (rapid / plunge / cut / arcs / retract / leads / links / cycles / spindle and coolant), the generator's report, the cutting length and `cutBounds` (the box around every cut's end point, machine coordinates; null without a cut). Refused while the operation has no result.", IdArgs, cam_toolpath, Read, READ, super::cam_path_output_schema::toolpath),
    app_command!("cam", "cam_toolpath_visible", "Show or hide one operation's generated toolpath in the viewport (the row menu's Hide / Show toolpath): pane state, not the document's; `cam_state` lists the hidden ids under `hiddenToolpaths`. Refused for an operation the document does not have.", VisibleArgs, cam_toolpath_visible, Mutate, MUTATE_NOWAIT, cam_toolpath_visible_result_schema),
    app_command!("cam", "cam_scrub", "Set the toolpath preview's scrub position on the SELECTED operation (0..1 along its segments): the viewport marks the tool position there; returns that world point and the segment index. Absent clears the marker.", ScrubArgs, cam_scrub, Mutate, MUTATE_NOWAIT, cam_scrub_result_schema),
];
