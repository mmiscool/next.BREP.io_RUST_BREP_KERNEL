//! History → scene: run a whole feature history through the kernel's native
//! `execute_history` (same process, same thread — the solid registry is
//! thread-local) and populate a [`RenderScene`] from the resident handles via
//! the kernel's native display payload accessor. No JSON, no typed-array
//! boundary — the R1 promise.

use crate::scene::{solid_display_from_payload, RenderScene, SolidDisplay};
use brep_kernel::{display_payloads_handles_native, execute_history, HistoryRequest};
use std::collections::HashMap;

/// Facts from the accepted weld result, before later features consume bodies.
#[derive(Debug,Clone,serde::Serialize,serde::Deserialize)]
pub struct WeldRecord {
    pub status: String,
    pub joints: Vec<String>,
    pub prepared: Vec<String>,
    pub deposited: Option<f64>,
    pub beads: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub custom_filler: Option<String>,
}

/// Non-fatal diagnostics from a scene build (mirrors the previous app's run-history
/// reporting: a failed feature halts the remaining features but the solids
/// built so far still display — seeing what a failing history DID build is the
/// point of the artifact).
#[derive(Debug, Default, Clone, serde::Serialize, serde::Deserialize)]
pub struct SceneBuildReport {
    /// Successful plugin callback state, committed with the accepted scene only.
    #[serde(default)]
    pub plugin_persistent_data: Vec<(String, serde_json::Value)>,
    /// The default pivot each Transform Face with a null `pivot` reported
    /// (`brep_kernel::feature_pipeline::features::transform_face::DEFAULT_PIVOT_KEY`):
    /// `(feature id, pivot, the faces it was computed for)`. The engine stores
    /// it into the feature's `pivot` when the run lands, so the app never
    /// replays the history on its own (cold-cache) thread to find it.
    /// Additive: `#[serde(default)]`, omitted when empty.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub face_transform_pivots: Vec<(String, [f64; 3], Vec<String>)>,
    /// Per-feature hard errors, as `"<feature id>: <message>"`.
    pub feature_errors: Vec<String>,
    /// Unresolved reference-selection names, as `"<feature id>: <name>"`.
    pub unresolved: Vec<String>,
    /// What the kernel REPAIRED while building a feature, as
    /// `"<feature id>: <what>"` — today, a self-crossing the soundness
    /// acceptance split and re-trimmed rather than refused. Not an error: the
    /// feature SUCCEEDED, with a result the kernel changed on its way out, and
    /// a change the user cannot see is the one thing a repair must never be.
    /// `#[serde(default)]` keeps reports serialized before this field crossing
    /// the worker boundary.
    #[serde(default)]
    pub feature_notes: Vec<String>,
    /// What a SUCCESSFUL feature did with what it was asked, when not everything
    /// (`brep_kernel::FeatureResult::fulfilment`): `(feature id, fulfilment)` in
    /// run order, only for the features that report one. A partial is a
    /// different answer from the one asked for, so the history tree shows it on
    /// the feature's row and the run report carries it typed. `#[serde(default)]`
    /// for reports serialized before this field.
    #[serde(default)]
    pub feature_fulfilment: Vec<(String, brep_kernel::Fulfilment)>,
    /// The kernel's typed refusal for each feature that failed with one
    /// (`brep_kernel::FeatureResult::refusal`): `(feature id, refusal, refused
    /// step)` in run order — the class, stage and text `feature_errors` flattens
    /// to a line, and the motion step that refused when the feature records one
    /// (`FeatureResult::refused_step`). Features whose refusal is text only do
    /// not appear. Additive: `#[serde(default)]` for reports serialized before
    /// it, and omitted when empty.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub feature_refusals: Vec<(String, brep_kernel::KernelRefusal, Option<String>)>,
    /// The MEASURED approximations each SUCCESSFUL feature carries
    /// (`brep_kernel::FeatureResult::approximations`): `(feature id,
    /// approximations)` in run order, only for the features that carry any.
    /// The result stands and this says by how much, and why, it is not exact —
    /// the third kind of report beside a refusal (the result does not stand)
    /// and a fulfilment (what was done of what was asked); today the STEP
    /// import's shell-closure gate (`import.shell_closure`) is the producer.
    /// Additive: `#[serde(default)]` for reports serialized before it, and
    /// omitted when empty.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub feature_approximations: Vec<(String, Vec<brep_kernel::Approximation>)>,
    /// The solid each no-target boolean ran into
    /// (`brep_kernel::FeatureResult::boolean_auto_target`): `(feature id, solid
    /// name)` in run order, only for the features whose boolean named no target
    /// and found the part's ONLY solid. The feature panel shows it on the
    /// boolean's target field as `Auto: <name>`. Additive: `#[serde(default)]`
    /// for reports serialized before it, and omitted when empty.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub feature_auto_targets: Vec<(String, String)>,
    /// The features that made nothing because a feature is SUPPRESSED
    /// (`brep_kernel::FeatureResult::suppressed_by`): `(feature id, first
    /// cause)` in run order; the cause is the feature itself when its own
    /// `suppress` field holds. The history tree greys those rows and says why.
    /// Additive: `#[serde(default)]`, omitted when empty.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub feature_suppressed: Vec<(String, String)>,
    /// Solids whose display payload (tessellation) failed, as
    /// `"<solid name>: <message>"` — the solid is skipped, not fatal.
    pub display_errors: Vec<String>,
    /// Per-feature wall-clock execution time `(feature id, milliseconds)` in run
    /// order, carried through from the kernel's [`brep_kernel::HistoryResult`]
    /// timings — the history tree's "N ms" readout.
    pub feature_timings: Vec<(String, f64)>,
    /// Per-feature output solid names `(feature id, [solid names])` in run order —
    /// the history tree's read-only "Outputs" node.
    pub feature_outputs: Vec<(String, Vec<String>)>,
    /// Per-feature solids a live feature reference (`@feature:<id>`) stands
    /// for: a NONE pattern's sources, then everything the feature added.
    #[serde(default)]
    pub feature_live_outputs: Vec<(String, Vec<String>)>,
    /// Named plane FRAMES this run resolved `(frame name, frame)`, in run order —
    /// every DATUM registers three (`{id}:XY|XZ|YZ`), every PLANE one (`{id}`), and
    /// a SKETCH its own plane (`{id}`). Surfaced here so the engine can DISPLAY the
    /// construction datum/plane frames (filtered to the D/P producing features) as
    /// first-class scene citizens — the resolved frames ride
    /// [`brep_kernel::FeatureResult::frames`] straight through, no kernel change.
    pub frames: Vec<(String, brep_kernel::Frame)>,
    /// Solved sketch PROFILES this run produced `(sketch id, profile)`, in run
    /// order — every SKETCH feature publishes one under its own id. Surfaced here
    /// (exactly like [`Self::frames`]) so the engine can display each committed
    /// sketch as a SHEET SOLID (planar face + named boundary edges + corner
    /// vertices) via `sketch_display_payload`, no kernel-contract change.
    pub profiles: Vec<(String, brep_kernel::SketchProfile)>,
    /// Named axis LINES this run produced `(axis name, line)`, in run order — a
    /// SKETCH publishes one per line geometry (construction included). Surfaced
    /// here (exactly like [`Self::frames`]/[`Self::profiles`]) so the engine can
    /// resolve a revolve/sweep `axis` reference to a world line at annotation-build
    /// time, fully headless. `#[serde(default)]` keeps older serialized reports
    /// (pre-`axes`) deserializing cleanly across the worker boundary.
    #[serde(default)]
    pub axes: Vec<(String, brep_kernel::Axis)>,
    /// The unrolled chart each SKETCH on a curved face is drawn on `(sketch id,
    /// chart)`: the editor draws the face's boundary in the chart and the live
    /// sketch on the face from it. `#[serde(default)]` keeps older serialized
    /// reports deserializing across the worker boundary.
    #[serde(default)]
    pub face_charts: Vec<(String, brep_kernel::feature_pipeline::FaceChart)>,
    /// Named PATH chains this run produced `(path name, curves)`, in run order — a
    /// SKETCH publishes its whole ordered chain under `{id}` and EACH model segment
    /// under `{id}:G{gid}`. Surfaced here (exactly like [`Self::profiles`]) so the
    /// engine can draw a committed sketch's OPEN geometry: an open chain closes no
    /// region, so it publishes no profile, and before this the sheet builder had
    /// nothing to draw it from — an open sketch was invisible in 3D. `#[serde(default)]`
    /// keeps older serialized reports (pre-`paths`) deserializing cleanly across the
    /// worker boundary.
    #[serde(default)]
    pub paths: Vec<(String, Vec<brep_kernel::NurbsCurve>)>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub member_cuts: Vec<brep_kernel::feature_pipeline::MemberCut>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub member_bends: Vec<brep_kernel::feature_pipeline::MemberBend>,
    /// Feature id, directed arc path, and the faces swept by that arc.
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub member_bend_faces: std::collections::BTreeMap<String, std::collections::BTreeMap<String, Vec<String>>>,
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub weld_records: std::collections::BTreeMap<String,WeldRecord>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub fillet_joints: Vec<brep_kernel::feature_pipeline::FilletJoint>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub fillet_runs: Vec<brep_kernel::feature_pipeline::FilletRun>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tack_runs: Vec<brep_kernel::feature_pipeline::FilletRun>,
    #[serde(default,skip_serializing_if="Vec::is_empty")]
    pub groove_fills: Vec<brep_kernel::feature_pipeline::GrooveFill>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub double_groove_fills: Vec<brep_kernel::feature_pipeline::DoubleGrooveFill>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub circumferential_grooves: Vec<brep_kernel::feature_pipeline::CircumferentialGroove>,
    #[serde(default,skip_serializing_if="std::collections::BTreeMap::is_empty")]
    pub weld_path_limits: std::collections::BTreeMap<String,String>,
    /// Named world POINTS this run produced `(point name, point)`, in run order —
    /// a SKETCH publishes every solved point under `{id}:P{pid}` with its
    /// construction flag. Surfaced here (exactly like [`Self::paths`]) so the
    /// engine can draw a committed sketch's STANDALONE points: a points-only
    /// sketch (a hole-placement sketch) has no segment and no profile, so before
    /// this the sheet builder had nothing to draw it from — it was invisible and
    /// unpickable in 3D. `#[serde(default)]` keeps older serialized reports
    /// (pre-`points`) deserializing cleanly across the worker boundary.
    #[serde(default)]
    pub points: Vec<(String, brep_kernel::ScenePoint)>,
    /// The wire-harness tail's routing report (endpoints, segments, one route
    /// per connection, bundles). Read RUNNER-SIDE like everything else here —
    /// the tail ran on the runner's thread — and shipped so the harness panel
    /// reads it off the applied run. `#[serde(default)]` keeps older serialized
    /// reports deserializing across the worker boundary.
    #[serde(default)]
    pub wire_harness: Option<brep_kernel::WireHarnessReport>,
    /// The PMI tail's resolution of every view's annotations (`None` when the
    /// document carries no `pmi` block).
    #[serde(default)]
    pub pmi: Option<brep_kernel::PmiReport>,
    /// The PORTS tail's resolution of the declared-ports block (`None` when the
    /// document declares none). Shipped for the same reason the two above are:
    /// the tail is not a feature, so its refused names and unresolved
    /// references reach no feature row — the Qualify panel reads them here.
    #[serde(default)]
    pub ports: Option<brep_kernel::PortsReport>,
}

/// Execute a serialized `HistoryRequest` (the `execute_history_json` request
/// shape — a saved part file parses as one) and build the display scene from
/// the final resident solids.
pub fn scene_from_history_json(
    request_json: &str,
) -> Result<(RenderScene, SceneBuildReport), String> {
    let request: HistoryRequest = serde_json::from_str(request_json)
        .map_err(|error| format!("history request parse: {error}"))?;
    scene_from_history(&request)
}

/// Typed-request variant of [`scene_from_history_json`].
pub fn scene_from_history(
    request: &HistoryRequest,
) -> Result<(RenderScene, SceneBuildReport), String> {
    let mut scene = RenderScene::new();
    let report = update_scene_from_history(&mut scene, request)?;
    Ok((scene, report))
}

/// Explicitly provision trusted packages for a one-shot headless scene build.
/// The document itself provides only exact pins; loading it never installs code.
pub fn scene_from_history_with_plugins(
    request: &HistoryRequest,
    runtime: &brep_plugins::Runtime,
) -> Result<(RenderScene, SceneBuildReport), String> {
    runtime.with_provider(|| scene_from_history(request))
}

/// The fold of a history run into an ordered scene layout: each entry is the
/// solid's final name, its resident handle, and whether the feature that
/// produced it REPLAYED from the incremental cache (R10 — a reused solid is the
/// same resident geometry, so its display can be kept verbatim and its GPU
/// buffers reused).
struct SceneLayout {
    order: Vec<String>,
    handles: std::collections::HashMap<String, u32>,
    reused: std::collections::HashSet<String>,
    /// `name -> creating-feature id` of the FINAL resident SOLIDS (last writer
    /// wins; a `removed` name drops its entry) — the eager provenance the runner
    /// ships so the main thread never has to re-run the history to answer
    /// "what feature produced this SOLID?". Matches the resident semantics of the
    /// old `resident_handles_and_creators`.
    creators: std::collections::HashMap<String, String>,
    /// `face/edge NAME -> ORIGINATING feature id` — the FIRST feature (timeline
    /// order) to emit each face/edge name, i.e. the entity's TRUE origin (the
    /// feature that gave it its name). Unlike `creators` this is FIRST-writer-wins
    /// and is NEVER pruned on `removed`: a boolean removes its target solid and
    /// re-adds the same solid name carrying mostly the same face names, so pruning
    /// then re-adding would reset those origins to the boolean feature — the same
    /// last-writer bug one level down. Accepted edge case: a fully-deleted solid
    /// whose name later recurs on unrelated geometry keeps its old origin — but
    /// under this app's DETERMINISTIC naming a recurring name is the same
    /// conceptual entity, and the whole map is rebuilt every run, so it can never
    /// point at a feature that was deleted from the history.
    entity_origin: std::collections::HashMap<String, String>,
}

/// Whether `request` is an ASSEMBLY document: any ACOMP-typed feature, or a
/// present `assembly` constraint block. Mirrors
/// `EngineState::history_has_assembly` — a componentless document ships no
/// [`AssemblySync`] and the main side clears its projection, exactly as the
/// main-side sync used to.
fn request_has_assembly(request: &HistoryRequest) -> bool {
    request.assembly.is_some()
        || request.features.iter().any(|feature| {
            feature.feature_type.eq_ignore_ascii_case("ACOMP")
                || feature.feature_type.eq_ignore_ascii_case("ASSEMBLY COMPONENT")
        })
}

/// A Transform Face result's reported default pivot and the faces it was
/// computed for (see [`SceneBuildReport::face_transform_pivots`]).
fn face_transform_default_pivot(data: &serde_json::Value) -> Option<([f64; 3], Vec<String>)> {
    let entry = data.get(brep_kernel::TRANSFORM_FACE_DEFAULT_PIVOT_KEY)?;
    let pivot = entry.get("pivot")?.as_array()?;
    let pivot: Vec<f64> = pivot.iter().filter_map(serde_json::Value::as_f64).collect();
    let pivot: [f64; 3] = pivot.try_into().ok()?;
    if !pivot.iter().all(|c| c.is_finite()) {
        return None;
    }
    Some((pivot, brep_kernel::reference_names(entry.get("faces"))))
}

fn fold_history(result: &brep_kernel::HistoryResult, report: &mut SceneBuildReport) -> SceneLayout {
    // Removals first (a boolean result reuses a removed target's name), then
    // additions, insertion-ordered — mirrors SceneMap::apply.
    let mut order: Vec<String> = Vec::new();
    let mut handles: std::collections::HashMap<String, u32> = std::collections::HashMap::new();
    let mut reused: std::collections::HashSet<String> = std::collections::HashSet::new();
    let mut creators: std::collections::HashMap<String, String> = std::collections::HashMap::new();
    let mut entity_origin: std::collections::HashMap<String, String> =
        std::collections::HashMap::new();
    for (index, feature) in result.results.iter().enumerate() {
        if let Some(data) = &feature.persistent_data {
            if crate::engine_state::is_face_transform_type(&feature.feature_type) {
                // Not document state: the run's default pivot, on success and on refusal.
                if let Some(pivot) = face_transform_default_pivot(data) {
                    report.face_transform_pivots.push((feature.id.clone(), pivot.0, pivot.1));
                }
            } else if feature.error.is_none() {
                report.plugin_persistent_data.push((feature.id.clone(), data.clone()));
            }
        }
        // A feature whose `inputParams` carry no `id` still has to be nameable in
        // the report, or its errors read as `": <message>"` and point at nothing.
        // Its POSITION is the only handle it has, and the one `feature_delete`
        // takes to remove it again.
        let label = if feature.id.is_empty() { format!("feature[{index}]") } else { feature.id.clone() };
        for removed in &feature.removed {
            if handles.remove(removed).is_some() {
                order.retain(|name| name != removed);
            }
            reused.remove(removed);
            creators.remove(removed);
            // A consumed stretch invalidates the whole set. Replanning just
            // the surviving bodies would silently change manual run numbers.
            for runs in [&mut report.fillet_runs, &mut report.tack_runs] {
                let invalid:std::collections::BTreeSet<_> = runs.iter()
                    .filter(|r| &r.bead==removed || r.joint.solids.contains(removed))
                    .map(|r|r.joint.id.clone()).collect();
                runs.retain(|r| !invalid.contains(&r.joint.id));
            }
            report.groove_fills.retain(|g| &g.id!=removed && !g.solids.contains(removed));
            report.double_groove_fills.retain(|g| {
                let consumed = &g.opening.id == removed || &g.opposite.id == removed || g.opening.solids.contains(removed);
                if consumed {
                    report.weld_path_limits.insert(g.opening.id.clone(), format!("Both double-groove deposits and their supports are required. {removed} was consumed"));
                }
                !consumed
            });
            report.circumferential_grooves.retain(|groove| {
                let preserved = feature.preserved_circumferential_supports.iter()
                    .any(|(pipe, weld)| pipe == removed && weld == &groove.id);
                let consumed = &groove.id == removed || groove.solids.contains(removed) && !preserved;
                if consumed {
                    report.weld_path_limits.insert(groove.id.clone(), format!(
                        "The circular pass needs the bead and both pipe supports. {removed} was consumed"
                    ));
                }
                !consumed
            });
            report.fillet_joints.retain(|j| &j.id != removed && !j.solids.contains(removed));
            // NOTE: `entity_origin` is deliberately NOT pruned here — see its doc on
            // `SceneLayout`. First-writer-with-no-pruning is the whole point.
        }
        for added in &feature.added {
            if handles.insert(added.name.clone(), added.handle).is_none() {
                order.push(added.name.clone());
            }
            creators.insert(added.name.clone(), feature.id.clone());
            // The FIRST feature to emit a given face/edge name IS its origin (this
            // loop is in timeline order). `entry(..).or_insert_with` keeps that
            // first writer — using `insert` here would be last-writer and silently
            // reproduce the exact bug this map exists to fix.
            for (_, name) in &added.face_names {
                entity_origin
                    .entry(name.clone())
                    .or_insert_with(|| feature.id.clone());
            }
            for (_, name) in &added.edge_names {
                entity_origin
                    .entry(name.clone())
                    .or_insert_with(|| feature.id.clone());
            }
            // A solid displays as reused only when its whole producing feature
            // replayed unchanged; a re-run feature re-tessellates.
            if feature.reused {
                reused.insert(added.name.clone());
            } else {
                reused.remove(&added.name);
            }
        }
        if let Some(error) = &feature.error {
            report.feature_errors.push(format!("{label}: {error}"));
        }
        for name in &feature.unresolved {
            report.unresolved.push(format!("{label}: {name}"));
        }
        for note in &feature.notes {
            report.feature_notes.push(format!("{label}: {note}"));
        }
        if let Some(fulfilment) = &feature.fulfilment {
            report
                .feature_fulfilment
                .push((feature.id.clone(), fulfilment.clone()));
        }
        if let Some(refusal) = &feature.refusal {
            report
                .feature_refusals
                .push((feature.id.clone(), refusal.clone(), feature.refused_step.clone()));
        }
        if !feature.approximations.is_empty() {
            report
                .feature_approximations
                .push((feature.id.clone(), feature.approximations.clone()));
        }
        if let Some(target) = &feature.boolean_auto_target {
            report
                .feature_auto_targets
                .push((feature.id.clone(), target.clone()));
        }
        if let Some(cause) = &feature.suppressed_by {
            report.feature_suppressed.push((feature.id.clone(), cause.clone()));
        }
        // The feature's output solid name(s) — the history tree's Outputs node.
        report.feature_outputs.push((
            feature.id.clone(),
            feature.added.iter().map(|a| a.name.clone()).collect(),
        ));
        report.feature_live_outputs.push((
            feature.id.clone(),
            feature.output_sources.iter().cloned().chain(feature.added.iter().map(|a| a.name.clone())).collect(),
        ));
        // The named plane frames this feature resolved (DATUM three / PLANE one /
        // SKETCH its own). Carried straight through so the engine can display the
        // construction datum/plane frames (it filters to the D/P producers).
        for (name, frame) in &feature.frames {
            report.frames.push((name.clone(), *frame));
        }
        // The solved sketch profile (SKETCH features publish one under `{id}`) —
        // carried straight through so the engine can synthesize its sheet solid.
        for (name, profile) in &feature.profiles {
            report.profiles.push((name.clone(), profile.clone()));
        }
        // The named axis lines this feature published (a SKETCH emits one per line
        // geometry) — carried through so the engine can resolve a revolve `axis`
        // reference to a world line for the angle gizmo.
        for (name, axis) in &feature.axes {
            report.axes.push((name.clone(), *axis));
        }
        for (name, chart) in &feature.face_charts {
            report.face_charts.push((name.clone(), chart.clone()));
        }
        // The named path chains this feature published (a SKETCH emits its whole
        // chain under `{id}` and every model segment under `{id}:G{gid}`) — carried
        // through so the engine can draw the segments no closed profile covers.
        if feature.error.is_none() {
            if feature.fulfilment.is_none() && feature.suppressed_by.is_none() {
                report.groove_fills.extend(feature.groove_fill.iter().cloned());
                report.double_groove_fills.extend(feature.double_groove_fill.iter().cloned());
                report.circumferential_grooves.extend(feature.circumferential_groove.iter().cloned());
                report.fillet_runs.extend(feature.fillet_runs.iter().cloned());
                report.tack_runs.extend(feature.tack_runs.iter().cloned());
            }
            report.fillet_joints.extend(feature.fillet_joint.iter().cloned());
        }
        report.member_cuts.extend(feature.member_cut.iter().cloned());
        if feature.error.is_none() && feature.suppressed_by.is_none() {
            report.member_bends.extend(feature.member_bend.iter().cloned());
            report.member_bends.extend(feature.member_bend_rows.iter().cloned());
            if !feature.member_bend_faces.is_empty() {
                report.member_bend_faces.insert(feature.id.clone(), feature.member_bend_faces.clone());
            }
        }
        if brep_kernel::is_weld_type(&feature.feature_type) {
            let reason = feature.weld_path_limit.as_deref().or_else(|| {
                if feature.fulfilment.is_some() { Some("Incomplete joint fit. Rebuild every bead against its supports.") }
                else if feature.feature_type=="WELD.GROOVE" && feature.groove_fill.is_none() && feature.circumferential_groove.is_none() {
                    Some("Select a verified flush groove with one opening and straight flanks")
                } else { None }
            });
            if let Some(reason) = reason {
                report.weld_path_limits.insert(feature.id.clone(),reason.to_string());
            }
            let beads = feature.added.iter().filter(|a|a.name==feature.id ||
                a.name.strip_prefix(&feature.id).is_some_and(|suffix| suffix.starts_with(":Bead"))).count();
            let status = if feature.suppressed_by.is_some() { "SUPPRESSED" }
                else if feature.error.is_some() || !feature.unresolved.is_empty() { "UNRESOLVED" }
                else if feature.weld_custom_filler.is_some() { "CUSTOM" }
                else if feature.fulfilment.is_some() { "PARTIAL" }
                else if beads>0 { "MODELED" }
                else if feature.points.iter().any(|(key,_)|key==&format!("{}:Callout",feature.id)) { "ANNOTATION" }
                else { "UNRESOLVED" };
            // Groove preparation republishes a cut part under the occurrence's own name.
            let prepared = feature.removed.iter().filter(|name|feature.added.iter().any(|a| &a.name==*name)).cloned().collect();
            report.weld_records.insert(feature.id.clone(),WeldRecord {
                status:status.to_string(),joints:feature.weld_joint_solids.clone(),prepared,
                deposited:feature.deposited_length,beads,custom_filler:feature.weld_custom_filler.clone(),
            });
        }
        for (name, curves) in &feature.paths {
            report.paths.push((name.clone(), curves.clone()));
        }
        // The named world points this feature published (a SKETCH emits every
        // solved point under `{id}:P{pid}`) — carried through so the engine can
        // draw a sketch's standalone points, which no segment covers.
        for (name, point) in &feature.points {
            report.points.push((name.clone(), *point));
        }
    }
    // Per-feature timing rides the kernel result straight through.
    report.feature_timings = result.timings.clone();
    // The wire-harness routing report rides through the same way; its bundle
    // solids arrived above as the appended `WireHarness` result's `added`.
    report.wire_harness = result.wire_harness.clone();
    report.pmi = result.pmi.clone();
    report.ports = result.ports.clone();
    SceneLayout { order, handles, reused, creators, entity_origin }
}

/// The notice for a solid whose mesh disagrees with the computed area of some faces (`drawn_area.rs`). Which of the two
/// is right it does not know. `face_name` answers by the face's place in the solid.
pub(crate) fn drawn_off_note<'a>(
    solid: &str,
    off: &[brep_kernel::FaceDrawnOff],
    face_name: impl Fn(usize) -> Option<&'a str>,
) -> Option<String> {
    let first = face_name(off.first()?.face).filter(|name| !name.is_empty()).unwrap_or("without a name");
    let faces = match off.len() - 1 {
        0 => format!("Face {first} of {solid}: the drawn mesh of this face and its"),
        more => format!("Face {first} of {solid} and {more} more: the drawn mesh of these faces and their"),
    };
    Some(format!("{faces} computed area disagree; the part was not changed by this."))
}

/// Executes history without accessing the render scene and emits display deltas.
/// Tracks resident handles so unchanged solids retain their meshes and GPU
/// buffers when the main thread applies the resulting [`RunOutput`].
pub struct SceneRunner {
    pub(crate) plugin_revision: Option<u64>,
    plugins: Option<brep_plugins::Runtime>,
    plugin_error: Option<String>,
    /// Last emitted handle per solid name. Handles are never recycled, so a
    /// matching handle identifies a cache replay whose display can be reused.
    last_sent: HashMap<String, u32>,
    /// What the last mesh of a solid was told not to show rightly, with the handle it was made from: a solid that is not
    /// meshed again keeps its notice.
    drawn_off: HashMap<String, (u32, String)>,
    /// Baseline tessellation LOD. A change clears `last_sent` so even unchanged
    /// handles receive meshes built with the new chord tolerance.
    last_lod: f64,
    /// Revision installed via `Command::SetPartsLibrary`. Runs with a different
    /// revision are refused; `reset` clears this alongside the kernel store.
    pub(crate) parts_library_revision: Option<u64>,
    /// Names in the last library install. A missing installed part triggers a
    /// library reload; a name never installed proceeds to the feature's normal
    /// unresolved-reference error, avoiding an endless reload loop.
    pub(crate) parts_library_names: std::collections::BTreeSet<String>,
    /// The run whose tail installed this thread's assembly session: its
    /// generation and the kernel's session serial right after it. A session
    /// anything else has replaced since (serial moved) is not that run's.
    pub(crate) session_of: Option<(u64, u64)>,
}

/// One placed component as the run left it — the engine's own projection of the
/// kernel's `ComponentRecord`, which is a `#[serde(skip)]` side-channel and
/// carries no serde derives of its own. Shipped in the reply so the main thread
/// has the post-solve component set without re-running the history.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ComponentSnapshot {
    /// The owning ACOMP feature id — also the namespace prefix segment.
    pub id: String,
    /// The display / parts-library part name.
    pub part_name: String,
    /// The rigid instance pose (part-local snapshot space -> assembly space)
    /// as the kernel's row-major 4x4; [`Self::affine`] wraps it back up.
    pub transform: [f64; 16],
    /// Evaluated pose before the constraint solver adjusts it.
    #[serde(default)]
    pub requested_transform: Option<[f64; 16]>,
    /// Authored expressions captured at the run boundary.
    #[serde(default)]
    pub authored_transform: serde_json::Value,
    /// Grounded flag (the feature's `isFixed`).
    pub fixed: bool,
    /// Opaque source metadata (`sourceKey` / `sourceSignature` / …).
    pub source: serde_json::Value,
    /// Member solid scene names, already namespaced (`{id}:{part solid name}`).
    pub solids: Vec<String>,
    /// The part's harness PORT ids, namespaced (`{id}:{part port id}`).
    pub ports: Vec<String>,
    /// A sub-assembly's SOLVED occurrence poses: path below this component
    /// (`ACOMP2`, `ACOMP2:ACOMP1`) → pose in this component's part-local
    /// frame, row-major 4x4. A nested occurrence sits at `transform` composed
    /// with this, NOT at the transform its document authors: the
    /// sub-assembly's own mates may have moved it. Empty for a part.
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub nested_poses: std::collections::BTreeMap<String, [f64; 16]>,
}

impl ComponentSnapshot {
    /// The pose as the kernel's transform type (for `transform_brep` and the
    /// structured STEP writer).
    pub fn affine(&self) -> brep_kernel::AffineTransform {
        brep_kernel::AffineTransform { elements: self.transform }
    }
}

/// Bake an ACOMP `transform` param (`{translate, rotateEulerDeg}`, degrees,
/// intrinsic `XYZ` — `R = Rx·Ry·Rz`) into the kernel's row-major 4x4. The
/// inverse of [`brep_kernel::transform_to_pose_params`], which is the encoder
/// the solver's write-back uses; a component's record pose and its
/// `inputParams.transform` are the same rigid placement in the two spellings,
/// and `component_snapshot_pose_matches_the_kernel_bake` pins this against the
/// kernel's own bake of the same params.
///
/// Needed because the per-feature `components` side-channel is captured when the
/// ACOMP EXECUTES, which is before the constraint tail solves; the solved pose
/// arrives separately as the write-back. Missing/garbage values fall back to the
/// identity placement, exactly like the feature's own reader.
pub(crate) fn pose_params_to_transform(pose: &serde_json::Value) -> [f64; 16] {
    let vec3 = |key: &str| -> [f64; 3] {
        let value = &pose[key];
        std::array::from_fn(|axis| value[axis].as_f64().unwrap_or(0.0))
    };
    let translate = vec3("translate");
    let [rx, ry, rz] = vec3("rotateEulerDeg").map(f64::to_radians);
    let (sx, cx) = rx.sin_cos();
    let (sy, cy) = ry.sin_cos();
    let (sz, cz) = rz.sin_cos();
    let x = [[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]];
    let y = [[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]];
    let z = [[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]];
    let mul = |a: [[f64; 3]; 3], b: [[f64; 3]; 3]| -> [[f64; 3]; 3] {
        std::array::from_fn(|i| {
            std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum())
        })
    };
    let r = mul(x, mul(y, z));
    [
        r[0][0], r[0][1], r[0][2], translate[0],
        r[1][0], r[1][1], r[1][2], translate[1],
        r[2][0], r[2][1], r[2][2], translate[2],
        0.0, 0.0, 0.0, 1.0,
    ]
}

impl From<&brep_kernel::ComponentRecord> for ComponentSnapshot {
    fn from(record: &brep_kernel::ComponentRecord) -> Self {
        Self {
            id: record.id.clone(),
            part_name: record.part_name.clone(),
            transform: record.transform.elements,
            requested_transform: Some(record.transform.elements),
            authored_transform: serde_json::Value::Null,
            fixed: record.fixed,
            source: record.source.clone(),
            solids: record.solids.clone(),
            ports: record.ports.clone(),
            nested_poses: record
                .nested_poses
                .iter()
                .map(|(path, pose)| (path.clone(), pose.elements))
                .collect(),
        }
    }
}

/// Everything the main thread needs from the run's ASSEMBLY tail, read on the
/// runner right after the run and shipped in the reply.
///
/// The kernel's assembly session — the post-solve constraint state, its
/// per-constraint statuses, the DOF summary and the overlay geometry — is
/// thread-local to whoever ran `execute_history`. Before this the main thread
/// obtained them by executing the whole history a SECOND time
/// (`sync_assembly`), which on a document with a wire harness swept every
/// bundle twice per edit. It reads them from here instead; the only main-side
/// replay left is the one a constraint MUTATION needs, because that solve runs
/// against resident geometry on the thread that asks (see
/// `EngineState::ensure_assembly_session`).
///
/// `None` for a componentless document: nothing here is read and the reads cost
/// nothing.
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct AssemblySync {
    /// The scene's component set in deterministic id order — the same fold
    /// (`removed` unmaps, `components` inserts) the scene build honours.
    pub components: Vec<ComponentSnapshot>,
    /// The post-solve `assembly` block (`{constraints, idCounter}`), which the
    /// applier folds back into the document — the pose-authority write-back's
    /// state half (the pose/`isFixed` half rides
    /// [`RunOutput::assembly_poses`]/[`RunOutput::assembly_fixed`]).
    pub state: serde_json::Value,
    /// Per-constraint status rows for the constraints panel.
    pub statuses: serde_json::Value,
    /// The solve's DOF / diagnostics summary.
    pub dof: serde_json::Value,
    /// Per-constraint overlay rows (world anchors/directions/status/value).
    pub overlay: serde_json::Value,
    /// The runner's parts-library store, shipped ONLY when the run itself moved
    /// it — the ACOMP self-heal and the orphan GC are library mutations and the
    /// main side has no other way to see them. Omitted (`None`) otherwise: it
    /// carries every embedded part payload, which for an imported STEP assembly
    /// is megabytes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parts_library: Option<brep_kernel::PartsLibraryMap>,
}

/// The delta a [`SceneRunner::run`] produces: the displayed KERNEL solids IN
/// ORDER plus the run's [`SceneBuildReport`]. The applier walks `snapshot` in
/// order, reusing or replacing each entry (see the field docs).
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct RunOutput {
    /// The displayed KERNEL solids IN ORDER. `display: Some` = freshly tessellated
    /// (new, or the handle changed since last emit); `None` = UNCHANGED — the
    /// applier keeps its existing [`SolidDisplay`] for this name, whose
    /// `source_handle` equals `handle`.
    pub snapshot: Vec<(String /* name */, u32 /* handle */, Option<SolidDisplay>)>,
    pub report: SceneBuildReport,
    /// Eager PROVENANCE: `name -> creating-feature id` for the run's FINAL resident
    /// SOLIDS (same last-writer-wins fold as the display snapshot). Shipped WITH the
    /// run so the main thread can answer SOLID provenance without a cold
    /// `execute_history` — critical once the run lives on a background thread and the
    /// main-side registry is cold.
    pub provenance: Vec<(String, String)>,
    /// Eager ENTITY ORIGIN: `face/edge NAME -> ORIGINATING feature id` (FIRST writer
    /// in timeline order, never pruned — see `SceneLayout::entity_origin`). Shipped
    /// beside `provenance` so `creating_feature` can answer "which feature gave this
    /// face/edge its name?" (the "Edit owning feature" context action + the Info
    /// tab's `creatingFeature`) with no cold re-run. Crosses the background-worker
    /// seam, so the serde round-trip test asserts it survives.
    pub entity_origin: Vec<(String, String)>,
    /// Assembly-solver POSE write-backs from this run's constraint tail:
    /// `(component feature id, {translate, rotateEulerDeg})` — read RUNNER-SIDE
    /// (the kernel assembly session is thread-local to the thread/worker that ran
    /// `execute_history`, so only the runner can see it) and shipped here so the
    /// engine folds them into the owning ACOMP features' `inputParams` (the
    /// pose-authority contract). Empty on a no-motion solve — a satisfied
    /// assembly must not churn feature fingerprints. `#[serde(default)]` keeps
    /// pre-assembly serialized replies deserializing.
    #[serde(default)]
    pub assembly_poses: Vec<(String, serde_json::Value)>,
    /// `isFixed` write-backs riding the same fold (the Fixed-constraint lane
    /// grounds a component); shape mirrors [`Self::assembly_poses`].
    #[serde(default)]
    pub assembly_fixed: Vec<(String, bool)>,
    /// Names of solids the solve re-posed IN PLACE this run (the display seam:
    /// their producing feature may have replayed `reused`, yet their geometry
    /// moved). The runner already defeated the handle-unchanged reuse fast path
    /// for these (their snapshot entries arrive `Some`, freshly tessellated);
    /// shipped for observability/tests. Empty on zero-mate/no-motion runs.
    #[serde(default)]
    pub moved_solids: Vec<String>,
    /// IMPORTED COLOURS: `entity name -> "#RRGGBB"` for every solid/face this run
    /// left a `color` scene-metadata record on (STEP presentation entities, read
    /// by `brep_kernel::io/appearance.rs` and stamped by IMPORT3D).
    ///
    /// Read RUNNER-SIDE for the same reason as `assembly_poses`: the kernel's
    /// scene-metadata store is thread-local to whoever ran `execute_history`, so
    /// a main-thread read under a background runner sees nothing. The applier
    /// folds these into the engine's own [`crate::metadata::MetadataStore`]
    /// WITHOUT overwriting, so the Info window shows an imported colour and a
    /// user's edit of it still wins.
    ///
    /// Filtered to the names this run actually produced, so a colour left in the
    /// (never-cleared) kernel store by a previous document cannot bleed into
    /// this one.
    #[serde(default)]
    pub imported_colors: Vec<(String, String)>,
    /// Weld beads' last-applied weld colours (name, `#rrggbb`), same filter: a
    /// bead's saved colour still equal to its saved weld colour takes the new one.
    #[serde(default)]
    pub weld_colors: Vec<(String, String)>,
    /// Component entities' part colours (name, `#rrggbb`: the colour each
    /// instance took from its part), same filter: an instance's saved colour
    /// still equal to its saved part colour takes the part's current one.
    #[serde(default)]
    pub part_colors: Vec<(String, String)>,
    /// Each copy this run made (a Pattern instance, a Mirror copy, their
    /// UNION) with the solid it copies, `(copy, source)`, filtered to the
    /// solids this run produced, and every tag copied faces carry after `::`
    /// (`brep_kernel::scene_copy_sources`). A copy with no colour of its own
    /// shows its source's (`metadata::shown_color`).
    #[serde(default)]
    pub copy_sources: Vec<(String, String)>,
    #[serde(default)]
    pub copy_tags: Vec<String>,
    /// What each feature's Colour field colours, `(name, #rrggbb)`
    /// (`brep_kernel::scene_field_colours`): every name the run's fields
    /// reach, unfiltered, since a copy shows a source that is no solid of the
    /// run (a name template renames it). Below a colour picked on the name,
    /// above a copy's inherited one (`metadata::shown_color`).
    #[serde(default)]
    pub field_colours: Vec<(String, String)>,
    /// Every output name some feature of this run CONSUMED — the union of the
    /// per-feature `removed` lists, sorted. The committed-sketch refresh hides a
    /// sketch a downstream extrude/revolve/sheet-metal consumer absorbed, and it
    /// used to learn that by executing the history again on the UI thread; it
    /// reads this instead. NOT pruned the way the display fold prunes: a name
    /// removed and later re-added is still a name this run consumed.
    #[serde(default)]
    pub consumed: Vec<String>,
    /// The run's assembly tail, for a document that has one (see
    /// [`AssemblySync`]).
    #[serde(default)]
    pub assembly: Option<AssemblySync>,
    /// The parts this run showed from a snapshot another kernel build made
    /// ([`brep_kernel::HistoryRequest::defer_stale_parts`]): a later run
    /// rebuilds them.
    #[serde(default)]
    pub stale_parts: Vec<String>,
}

impl SceneRunner {
    /// Provision explicitly trusted packages on this runner's execution thread.
    pub fn set_plugins(&mut self, revision: u64, packages: serde_json::Value) {
        let runtime = serde_json::from_value(packages)
            .map_err(|e| format!("plugin packages: {e}"))
            .and_then(brep_plugins::Runtime::new);
        match runtime {
            Ok(runtime) => { self.plugins = Some(runtime); self.plugin_error = None; }
            Err(error) => { self.plugins = None; self.plugin_error = Some(error); }
        }
        self.plugin_revision = Some(revision);
        self.last_sent.clear();
    }

    pub(crate) fn plugin_action(&self, request: crate::runner::PluginActionRequest) -> crate::runner::PluginActionReply {
        let result = if let Some(source) = &request.script {
            brep_plugins::execute_script(source, &request.input)
        } else { match &self.plugins {
            Some(runtime) => runtime.execute_action(&request.pins, &request.action, &request.input),
            None => Err(self.plugin_error.clone().unwrap_or_else(|| "no plugin packages installed".into())),
        }};
        crate::runner::PluginActionReply { id: request.id, result }
    }

    pub fn new() -> Self {
        Self {
            plugin_revision: None,
            plugins: None,
            plugin_error: None,
            last_sent: HashMap::new(),
            drawn_off: HashMap::new(),
            last_lod: 1.0,
            parts_library_revision: None,
            parts_library_names: std::collections::BTreeSet::new(),
            session_of: None,
        }
    }

    /// Reset the delta baseline (call on a wholesale document switch so the next
    /// run is a full rebuild — no stale reuse across unrelated models).
    pub fn reset(&mut self) {
        self.last_sent.clear();
        // A reset always accompanies the `clear_history_cache` that empties
        // this side's parts library, so forget what was installed — the next
        // run's stamp will not match and the library is re-sent.
        self.parts_library_revision = None;
        self.parts_library_names.clear();
        self.session_of = None;
    }

    /// An owned copy of the assembly session the run of `generation` left on
    /// this thread, or `None` when this thread's session is not that run's.
    pub(crate) fn export_session(&self, generation: u64) -> Option<brep_kernel::SessionTransfer> {
        match self.session_of {
            Some((ran, serial)) if ran == generation && serial == brep_kernel::assembly_session_serial() => {
                brep_kernel::assembly_session_export()
            }
            _ => None,
        }
    }

    /// Execute `request` and fold it into an ordered delta snapshot (does NOT
    /// touch any scene). For each displayed kernel solid in order: if the handle
    /// is unchanged since the last emit, emit `(name, handle, None)` (the applier
    /// keeps its existing display); otherwise (re-)tessellate the resident handle
    /// and emit `(name, handle, Some(display))`. A display-payload error is
    /// recorded in `report.display_errors` and the entry is SKIPPED — and NOT
    /// recorded in the new baseline, so a later successful run re-tessellates it.
    ///
    ///
    /// Colours are NOT applied here. A display arrives colourless and the main
    /// side paints it from the metadata store
    /// ([`EngineState::sync_colors_from_metadata`](crate::engine_state::EngineState::sync_colors_from_metadata)),
    /// which is the only colour authority — a runner may be a background thread
    /// or worker with no view of that store.
    pub fn run(&mut self, request: &HistoryRequest) -> RunOutput {
        self.run_observed(request, &mut |_| true)
    }

    /// [`Self::run`] with a progress observer: `observe` is called before every
    /// feature the kernel actually executes (see
    /// [`brep_kernel::execute_history_observed`]); returning `false` stops the
    /// run at that boundary, and the partial result is folded like any other.
    pub fn run_observed(
        &mut self,
        request: &HistoryRequest,
        observe: &mut dyn FnMut(brep_kernel::HistoryProgress<'_>) -> bool,
    ) -> RunOutput {
        // The parts-library revision ACROSS the run: a run heals a dirty entry
        // and GCs orphans, and those are the only library mutations the main
        // side cannot see for itself. Compared below to decide whether the
        // (potentially megabyte) store has to ride the reply.
        let library_revision_before = brep_kernel::parts_library_revision();
        let result = {
            let mut trace = crate::run_trace::span("runner");
            let result = match &self.plugins {
                Some(runtime) => runtime.with_provider(|| brep_kernel::execute_history_observed(request, observe)),
                None => brep_kernel::execute_history_observed(request, observe),
            };
            if let Some(trace) = trace.as_mut() {
                trace.result(&result);
            }
            result
        };
        let mut report = SceneBuildReport::default();
        let layout = fold_history(&result, &mut report);

        // --- assembly pose-authority read (RUNNER-SIDE) ---- The kernel assembly
        // session (constraint solve tail) is THREAD-LOCAL to whoever ran
        // `execute_history` — i.e. this thread/worker — so the pose and isFixed
        // write-backs must be read HERE and shipped in the RunOutput; a
        // main-thread read under a background runner would see a cold session.
        let pose_updates: serde_json::Value =
            serde_json::from_str(&brep_kernel::assembly_pose_updates_json())
                .unwrap_or(serde_json::Value::Null);
        let assembly_poses: Vec<(String, serde_json::Value)> = pose_updates["poses"]
            .as_object()
            .map(|map| map.iter().map(|(id, pose)| (id.clone(), pose.clone())).collect())
            .unwrap_or_default();
        let assembly_fixed: Vec<(String, bool)> = pose_updates["isFixed"]
            .as_object()
            .map(|map| {
                map.iter()
                    .filter_map(|(id, flag)| flag.as_bool().map(|b| (id.clone(), b)))
                    .collect()
            })
            .unwrap_or_default();
        // The display seam: solids the solve re-posed IN PLACE keep their resident
        // handle, so the handle-unchanged reuse fast path below would wrongly skip
        // re-tessellating them even though their geometry moved. Drop them from
        // the baseline so they re-emit fresh displays. The `movedSolids` key is
        // ABSENT on zero-mate reports — tolerated (empty).
        let dof: serde_json::Value = serde_json::from_str(&brep_kernel::assembly_dof_json())
            .unwrap_or(serde_json::Value::Null);
        let moved_solids: Vec<String> = dof["movedSolids"]
            .as_array()
            .map(|items| {
                items
                    .iter()
                    .filter_map(|item| item["name"].as_str().map(String::from))
                    .collect()
            })
            .unwrap_or_default();
        for name in &moved_solids {
            self.last_sent.remove(name);
        }

        // --- the assembly session + consumed names (RUNNER-SIDE) -------------
        // Same thread-local reason as the poses above, and the whole point of
        // `AssemblySync`: read here, applied there, never re-executed.
        let assembly = request_has_assembly(request).then(|| {
            let authored: HashMap<&str, &serde_json::Value> = request.features.iter()
                .filter_map(|f| f.input_params["id"].as_str().map(|id| (id, &f.input_params["transform"])))
                .collect();
            let mut components: std::collections::BTreeMap<String, ComponentSnapshot> =
                std::collections::BTreeMap::new();
            for feature in &result.results {
                for removed in &feature.removed {
                    components.remove(removed);
                }
                for record in &feature.components {
                    let mut snapshot = ComponentSnapshot::from(record);
                    snapshot.authored_transform = authored.get(record.id.as_str())
                        .map(|value| (*value).clone()).unwrap_or_default();
                    components.insert(record.id.clone(), snapshot);
                }
            }
            // A record's pose is captured when its ACOMP EXECUTES, which is
            // before the constraint tail solves — so a solved component's record
            // still carries its authored placement. Re-pose from the same solver
            // write-back the document adopts, or the projection (the structure
            // tree, the BOM, the structured STEP writer, the component vertex
            // ref) would lag the solve by a run.
            for (id, pose) in &assembly_poses {
                if let Some(component) = components.get_mut(id) {
                    component.transform = pose_params_to_transform(pose);
                }
            }
            // Same for a grounded flag the tail wrote (a legacy Fixed row the
            // lifecycle migrated into the instance setting): the record was
            // captured before it, and the projection must not show the part
            // free until some later run.
            for (id, fixed) in &assembly_fixed {
                if let Some(component) = components.get_mut(id) {
                    component.fixed = *fixed;
                }
            }
            let parse = |json: String| {
                serde_json::from_str::<serde_json::Value>(&json).unwrap_or(serde_json::Value::Null)
            };
            AssemblySync {
                components: components.into_values().collect(),
                state: parse(brep_kernel::assembly_state_json()),
                statuses: parse(brep_kernel::assembly_statuses_json()),
                dof: dof.clone(),
                overlay: parse(brep_kernel::assembly_overlay_json()),
                parts_library: (brep_kernel::parts_library_revision() != library_revision_before)
                    .then(brep_kernel::parts_library_map),
            }
        });
        // The consumed-name union the committed-sketch refresh needs. Sorted, so
        // the reply is byte-stable for a given run (the worker seam serializes it).
        let consumed: Vec<String> = result
            .results
            .iter()
            .flat_map(|feature| feature.removed.iter().cloned())
            .collect::<std::collections::BTreeSet<String>>()
            .into_iter()
            .collect();

        // Display LOD: a finite, positive factor (garbage from a hand-edited saved
        // file → the "Normal" 1.0, since chord = extent·1.5e-3·lod and a 0/NaN lod
        // would zero the tolerance → runaway refinement). A change since the last
        // run means every resident mesh must re-tessellate at the new chord even
        // though its handle is unchanged, so drop the reuse baseline.
        let lod = if request.display_lod.is_finite() && request.display_lod > 0.0 {
            request.display_lod
        } else {
            1.0
        };
        if lod != self.last_lod {
            self.last_sent.clear();
            self.last_lod = lod;
        }

        let mut snapshot: Vec<(String, u32, Option<SolidDisplay>)> =
            Vec::with_capacity(layout.order.len());
        let mut next_sent: HashMap<String, u32> = HashMap::with_capacity(layout.order.len());

        // Which solids changed since the last emit, meshed as ONE batch: the
        // kernel spreads the batch across its pool on native (an imported
        // assembly emits hundreds of new instances in one run) and walks it in
        // order elsewhere. Results come back in `fresh` order, and every solid
        // keeps its place in `layout.order`.
        let fresh: Vec<(usize, u32)> = layout
            .order
            .iter()
            .enumerate()
            .filter_map(|(index, name)| {
                let handle = layout.handles[name];
                (self.last_sent.get(name) != Some(&handle)).then_some((index, handle))
            })
            .collect();
        let fresh_handles: Vec<u32> = fresh.iter().map(|(_, handle)| *handle).collect();
        let mut payloads = display_payloads_handles_native(&fresh_handles, lod).into_iter();
        let mut fresh_indices = fresh.iter().map(|(index, _)| *index).peekable();

        for (index, name) in layout.order.iter().enumerate() {
            let handle = layout.handles[name];
            if fresh_indices.peek() != Some(&index) {
                // Handle unchanged since last emit ⇒ same resident geometry ⇒ the
                // applier keeps its existing display. This is EXACTLY the old
                // `reused && source_handle == handle` fast path (monotonic handles):
                // the canary below verifies the implication holds.
                debug_assert!(
                    layout.reused.contains(name),
                    "handle unchanged must imply reused (monotonic handles): {name}"
                );
                snapshot.push((name.clone(), handle, None));
                next_sent.insert(name.clone(), handle);
                continue;
            }
            fresh_indices.next();
            let payload = payloads.next().expect("one payload per fresh solid");
            match payload {
                Ok(payload) => {
                    match drawn_off_note(name, &payload.drawn_off, |at| payload.faces.get(at)?.1.as_deref()) {
                        Some(note) => self.drawn_off.insert(name.clone(), (handle, note)),
                        None => self.drawn_off.remove(name),
                    };
                    let mut solid = solid_display_from_payload(name, payload);
                    solid.source_handle = handle;
                    // Runner thread → the SheetTree thread-local is warm here; stamp
                    // the sheet-metal marker so the UI thread reads it off the scene
                    // (never calling the thread-local from a cold UI thread).
                    solid.is_sheet_metal = brep_kernel::is_sheet_metal_handle(handle);
                    snapshot.push((name.clone(), handle, Some(solid)));
                    next_sent.insert(name.clone(), handle);
                }
                // A tessellation failure skips the solid (non-fatal) and does NOT
                // poison the baseline — dropping it lets a later successful run
                // re-tessellate from scratch.
                Err(error) => report.display_errors.push(format!("{name}: {error}")),
            }
        }

        self.last_sent = next_sent;
        self.drawn_off.retain(|name, (handle, _)| self.last_sent.get(name) == Some(handle));
        // In the order of the solids, on the feature that made each. A solid without one has no place for a notice here;
        // its mesh files still tell it.
        for name in &layout.order {
            if let (Some((_, note)), Some(feature)) = (self.drawn_off.get(name), layout.creators.get(name)) {
                report.feature_notes.push(format!("{feature}: {note}"));
            }
        }
        // Eager provenance for the run's final resident solids (the applier stores
        // this map main-side so per-frame provenance queries never re-run history).
        let provenance: Vec<(String, String)> = layout
            .creators
            .iter()
            .map(|(name, id)| (name.clone(), id.clone()))
            .collect();
        // Eager entity origin (face/edge NAME -> originating feature id) rides
        // alongside, so face/edge provenance survives the off-thread seam too.
        let entity_origin: Vec<(String, String)> = layout
            .entity_origin
            .iter()
            .map(|(name, id)| (name.clone(), id.clone()))
            .collect();
        // The copies this run displays, with every name they copy (a source a
        // name template renamed, a seed a union consumed): those names are no
        // solid of the run, but a copy shows their colour, so their colours and
        // copy entries ship with the copies (a component's colours reach the
        // app only through this ship).
        let (copy_sources, copy_tags) = brep_kernel::scene_copy_sources();
        let copy_sources = reachable_copy_sources(copy_sources, |name| layout.handles.contains_key(name));
        let copied: std::collections::HashSet<&str> = copy_sources.iter().map(|(_, source)| source.as_str()).collect();
        // Imported colours, read HERE for the thread-local reason above and
        // filtered to this run's own entities: the solids it displays plus the
        // faces/edges it named. The kernel store is never cleared between
        // documents, so an unfiltered ship could hand the applier a colour that
        // belongs to a model the user closed.
        let imported_colors: Vec<(String, String)> = serde_json::from_str::<serde_json::Value>(
            &brep_kernel::scene_metadata_colors_json(),
        )
        .ok()
        .and_then(|value| value.as_object().cloned())
        .map(|map| {
            map.into_iter()
                .filter(|(name, _)| {
                    layout.handles.contains_key(name)
                        || layout.entity_origin.contains_key(name)
                        || copied.contains(name.as_str())
                })
                .filter_map(|(name, hex)| hex.as_str().map(|hex| (name, hex.to_string())))
                .collect()
        })
        .unwrap_or_default();

        let weld_colors: Vec<(String, String)> = serde_json::from_str::<serde_json::Value>(
            &brep_kernel::scene_metadata_weld_colors_json(),
        )
        .ok()
        .and_then(|value| value.as_object().cloned())
        .map(|map| {
            map.into_iter()
                .filter(|(name, _)| layout.handles.contains_key(name))
                .filter_map(|(name, hex)| hex.as_str().map(|hex| (name, hex.to_string())))
                .collect()
        })
        .unwrap_or_default();

        let part_colors: Vec<(String, String)> = serde_json::from_str::<serde_json::Value>(
            &brep_kernel::scene_metadata_part_colors_json(),
        )
        .ok()
        .and_then(|value| value.as_object().cloned())
        .map(|map| {
            map.into_iter()
                .filter(|(name, _)| {
                    layout.handles.contains_key(name)
                        || layout.entity_origin.contains_key(name)
                        || copied.contains(name.as_str())
                })
                .filter_map(|(name, hex)| hex.as_str().map(|hex| (name, hex.to_string())))
                .collect()
        })
        .unwrap_or_default();

        RunOutput {
            snapshot,
            report,
            provenance,
            entity_origin,
            assembly_poses,
            assembly_fixed,
            moved_solids,
            imported_colors,
            weld_colors,
            part_colors,
            copy_sources,
            copy_tags,
            field_colours: brep_kernel::scene_field_colours(),
            consumed,
            assembly,
            stale_parts: result.stale_parts.clone(),
        }
    }

    /// The resident handle last EMITTED for `name` (the delta baseline), or `None`
    /// if the runner has not emitted a solid of that name. The measurement-query
    /// path resolves an object's owning-solid handle through this so the query runs
    /// against the SAME resident geometry the last run displayed (on the runner's
    /// own thread, whose registry is warm from that run).
    pub fn handle_of(&self, name: &str) -> Option<u32> {
        self.last_sent.get(name).copied()
    }
}

/// The copy entries `(copy, source)` the display needs: those of the copies
/// `shown` keeps, then those of the names they copy, and so on as far as the
/// display follows a copy (`metadata::COPY_DEPTH`). A source renamed by a
/// name template is itself recorded as a copy of its old name, and a copy of
/// a copy follows the chain, so every link of it ships.
fn reachable_copy_sources(all: Vec<(String, String)>, shown: impl Fn(&str) -> bool) -> Vec<(String, String)> {
    let by_copy: HashMap<String, String> = all.into_iter().collect();
    let mut kept: std::collections::BTreeMap<String, String> = std::collections::BTreeMap::new();
    let mut frontier: Vec<&String> = by_copy.keys().filter(|copy| shown(copy)).collect();
    for _ in 0..crate::metadata::COPY_DEPTH {
        let mut next = Vec::new();
        for copy in frontier {
            if kept.contains_key(copy) {
                continue;
            }
            if let Some(source) = by_copy.get(copy) {
                kept.insert(copy.clone(), source.clone());
                next.push(source);
            }
        }
        if next.is_empty() {
            break;
        }
        frontier = next;
    }
    kept.into_iter().collect()
}

impl Default for SceneRunner {
    fn default() -> Self {
        Self::new()
    }
}

/// Execute the history and reconcile `scene` in place (R10 incremental update):
/// reused solids already present keep their [`SolidDisplay`] verbatim (stable
/// `revision` ⇒ the renderer reuses their GPU buffers); everything else is
/// (re-)tessellated from the resident handle; departed solids are dropped.
///
/// Implemented on the M1 seam: a throwaway [`SceneRunner`] primed from the
/// CURRENT scene (`name → source_handle` of what is displayed) reproduces the
/// pre-seam reuse in a single synchronous call, and its [`RunOutput`] delta is
/// applied back to `scene` by MOVING existing displays out (via
/// [`RenderScene::drain`]) so a reused solid's mesh is never cloned.
pub fn update_scene_from_history(
    scene: &mut RenderScene,
    request: &HistoryRequest,
) -> Result<SceneBuildReport, String> {
    let mut runner = SceneRunner::new();
    runner.last_sent = scene
        .solids()
        .iter()
        .map(|solid| (solid.name.clone(), solid.source_handle))
        .collect();
    let output = runner.run(request);

    // Move the current displays out, then reinsert in snapshot ORDER: a fresh
    // entry replaces, an UNCHANGED entry reuses the moved-out display (whose
    // `source_handle` equals the run's handle — guaranteed by the reuse
    // invariant). Leftovers (departed names) are dropped.
    let mut kept: HashMap<String, SolidDisplay> = scene
        .drain()
        .into_iter()
        .map(|solid| (solid.name.clone(), solid))
        .collect();
    for (name, _handle, maybe) in output.snapshot {
        match maybe {
            Some(display) => scene.insert_solid(display),
            None => scene.insert_solid(
                kept.remove(&name).expect("keep target present"),
            ),
        }
    }
    Ok(output.report)
}

/// Execute `request` and return the FINAL resident solids as `(name, handle)` in
/// display order — the export lane (STEP/STL) needs the current solids' resident
/// handles, which the scene build does not itself retain. Run right after a scene
/// build (warm incremental cache) this replays the cached features, so the
/// handles it returns are the very ones the displayed scene was built from; run
/// cold it re-executes and registers fresh (still-valid) handles. Either way the
/// handles are live in the thread-local registry when this returns, ready to
/// hand to `brep_kernel::export_step_handles`.
pub fn resident_solid_handles(request: &HistoryRequest) -> Vec<(String, u32)> {
    let _trace = crate::run_trace::span("export_resident_handles");
    let result = execute_history(request);
    let mut report = SceneBuildReport::default();
    let layout = fold_history(&result, &mut report);
    layout
        .order
        .iter()
        .map(|name| (name.clone(), layout.handles[name]))
        .collect()
}

