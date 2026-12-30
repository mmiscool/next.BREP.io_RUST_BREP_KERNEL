//! Native batch authoring. Validation works on a cloned recipe; execution uses
//! a native runner barrier so the transaction cannot expose pending results.
use super::*;
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};

fn alias_ref(text: &str) -> Option<(&str, &str)> {
    let rest = text.strip_prefix('@')?;
    let n = rest.find(['/', ':']).unwrap_or(rest.len());
    Some((&rest[..n], &rest[n..]))
}

/// Validate reference grammar without requiring an output to exist yet.
fn validate_reference(text: &str, aliases: &BTreeMap<String, String>) -> Result<(), String> {
    if let Some((alias, suffix)) = alias_ref(text) {
        if !aliases.contains_key(alias) {
            return Err(format!("missing alias @{alias}"));
        }
        if !suffix.is_empty()
            && !suffix.starts_with(':')
            && suffix
                .strip_prefix('/')
                .and_then(|s| s.split_once('/'))
                .filter(|(kind, _)| matches!(*kind, "output" | "face" | "edge"))
                .and_then(|(_, index)| index.parse::<usize>().ok())
                .is_none()
        {
            return Err(format!("invalid reference {text}"));
        }
    }
    Ok(())
}

fn validate_references(
    value: &Value,
    aliases: &BTreeMap<String, String>,
    path: &str,
) -> Result<(), String> {
    let mut refs = Vec::new();
    strings(value, &mut refs);
    for reference in refs {
        validate_reference(&reference, aliases).map_err(|error| format!("{path}: {error}"))?;
    }
    Ok(())
}

fn strings(value: &Value, out: &mut Vec<String>) {
    match value {
        Value::String(s) => out.push(s.clone()),
        Value::Array(a) => a.iter().for_each(|v| strings(v, out)),
        Value::Object(o) => o.values().for_each(|v| strings(v, out)),
        _ => (),
    }
}

fn resolve(
    value: &mut Value,
    aliases: &BTreeMap<String, String>,
    outputs: &BTreeMap<String, Vec<String>>,
) -> Result<(), String> {
    match value {
        Value::String(s) => {
            if let Some((alias, suffix)) = alias_ref(s) {
                let id = aliases
                    .get(alias)
                    .ok_or_else(|| format!("missing alias @{alias}"))?;
                *s = if let Some((kind, index)) =
                    suffix.strip_prefix('/').and_then(|s| s.split_once('/'))
                {
                    if !matches!(kind, "output" | "face" | "edge") {
                        return Err(format!("invalid output kind in {s}"));
                    }
                    let index: usize = index
                        .parse()
                        .map_err(|_| format!("invalid output index in {s}"))?;
                    let key = if kind == "output" {
                        id.clone()
                    } else {
                        format!("{id}/{kind}")
                    };
                    outputs
                        .get(&key)
                        .and_then(|o| o.get(index))
                        .cloned()
                        .ok_or_else(|| format!("{kind} {index} of @{alias} was not generated"))?
                } else if suffix.is_empty() || suffix.starts_with(':') {
                    format!("{id}{suffix}")
                } else {
                    return Err(format!("invalid alias reference {s}"));
                };
            }
        }
        Value::Array(a) => {
            for v in a {
                resolve(v, aliases, outputs)?;
            }
        }
        Value::Object(o) => {
            for v in o.values_mut() {
                resolve(v, aliases, outputs)?;
            }
        }
        _ => (),
    }
    Ok(())
}

fn merge(base: &mut Value, patch: &Value) {
    if let (Some(b), Some(p)) = (base.as_object_mut(), patch.as_object()) {
        for (k, v) in p {
            if let Some(old) = b.get_mut(k) {
                merge(old, v);
            } else {
                b.insert(k.clone(), v.clone());
            }
        }
    } else {
        *base = patch.clone();
    }
}

fn prepare(
    catalogue: &Value,
    items: &[Value],
    history: &mut History,
    aliases: &mut BTreeMap<String, String>,
) -> Result<Vec<Value>, String> {
    let mut ids: BTreeSet<String> = history
        .features()
        .iter()
        .filter_map(|f| f["inputParams"]["id"].as_str().map(str::to_owned))
        .collect();
    ids.extend(aliases.values().cloned());
    let mut features = Vec::new();
    for (i, item) in items.iter().enumerate() {
        let ty = item["type"]
            .as_str()
            .ok_or_else(|| format!("features[{i}].type is required"))?;
        let schema = catalogue["features"].as_array().and_then(|fs| fs.iter().find(|f| f["type"] == ty || (!f["type"].as_str().unwrap_or("").contains('/') && f["shortName"] == ty))).cloned()
            .ok_or_else(|| format!("features[{i}].type: unknown type {ty}"))?;
        let mut params = json!({});
        if let Some(properties) = schema["inputParamsSchema"].as_object() {
            for (key, spec) in properties { params[key] = spec["default_value"].clone(); }
        }
        params["id"] = Value::Null;
        let patch = item
            .get("inputParams")
            .or_else(|| item.get("params"))
            .cloned()
            .unwrap_or(json!({}));
        let object = patch
            .as_object()
            .ok_or_else(|| format!("features[{i}].params must be an object"))?;
        for key in object.keys() {
            // Programmatic payloads a feature's form never shows but its
            // builder reads: ACOMP's occurrence attributes, and IMPORT3D's
            // `stepText` (the STEP document an import bakes in) and the ball
            // faces chosen for it (undeclared so no form renders them, kernel
            // `import3d::schema`).
            if params.get(key).is_none()
                && !(super::components::is_acomp_feature_type(ty)
                    && (key == "occurrenceAttributes" || key == super::bom::OCCURRENCE_ATTRIBUTES))
                && !(ty == "IMPORT3D" && (key == "stepText" || key == brep_kernel::BALL_HOLDS_PARAM))
            {
                return Err(format!("features[{i}].params.{key}: unknown field"));
            }
        }
        merge(&mut params, &patch);
        let id = item["id"]
            .as_str()
            .or_else(|| params["id"].as_str())
            .map(str::to_owned)
            .unwrap_or_else(|| loop {
                let id = history.next_feature_id(schema["shortName"].as_str().unwrap_or(ty));
                if !ids.contains(&id) {
                    break id;
                }
            });
        if id.is_empty() || !ids.insert(id.clone()) {
            return Err(format!("features[{i}].id: empty or duplicate id `{id}`"));
        }
        if matches!(ty, "ACOMP" | "ASSEMBLY COMPONENT")
            && !brep_kernel::is_component_reference(&id)
            && brep_kernel::validate_feature_name(&id).is_err()
        {
            return Err(format!(
                "features[{i}].id: a component id is ACOMP<digits> or a name of letters, digits and `-` starting with a letter"
            ));
        }
        params["id"] = json!(id);
        if super::components::is_acomp_feature_type(ty) {
            if !object.contains_key("isFixed") {
                params.as_object_mut().unwrap().remove("isFixed");
            }
            // Occurrence attributes live in the ACOMP's `bom` record — the
            // one the BOM reads. A params-level `occurrenceAttributes` (the
            // key this path once wrote) is folded into it.
            let record = super::bom::OCCURRENCE_ATTRIBUTES;
            if let Some(legacy) = params.as_object_mut().and_then(|p| p.remove("occurrenceAttributes")) {
                merge(&mut params[record], &legacy);
            }
            if let Some(attributes) = item.get("attributes") {
                if !attributes.is_object() {
                    return Err(format!("features[{i}].attributes must be an object"));
                }
                merge(&mut params[record], attributes);
            }
            if let Some(key) = params[record].as_object().and_then(|object| {
                object.keys().find(|key| super::part_mass::PART_ONLY_KEYS.contains(&key.as_str())).cloned()
            }) {
                return Err(format!(
                    "features[{i}].attributes.{key}: {key} is an attribute of the PART, not of one occurrence — put it in the part's partAttributes (or use `material`)"
                ));
            }
            if let Some(name) = item.get("display_name") {
                params[record]["Name"] = name.clone();
            }
            // `material` is a PART attribute: `author_batch` writes it onto
            // the placed part's own document, never onto this occurrence.
        }
        if let Some(alias) = item.get("alias") {
            let alias = alias
                .as_str()
                .filter(|s| !s.is_empty() && !s.contains(['@', '/', ':']))
                .ok_or_else(|| format!("features[{i}].alias: invalid alias"))?;
            if aliases.insert(alias.into(), id.clone()).is_some() {
                return Err(format!("features[{i}].alias: duplicate alias {alias}"));
            }
        }
        brep_kernel::feature_pipeline::validate_literal_feature_params(schema["type"].as_str().unwrap_or_default(), &params)?;
        features.push(json!({"type":schema["type"], "inputParams":params, "persistentData":item.get("persistent_data").or_else(|| item.get("persistentData")).cloned().unwrap_or(json!({}))}));
    }
    Ok(features)
}

/// Stable topological order; dependencies include explicit `depends_on` aliases
/// and alias references anywhere in parameters or persistent data.
fn plan(
    items: &[Value],
    features: &[Value],
    aliases: &BTreeMap<String, String>,
) -> Result<(Vec<usize>, Vec<Vec<usize>>), String> {
    let positions: BTreeMap<&str, usize> = features
        .iter()
        .enumerate()
        .map(|(i, f)| (f["inputParams"]["id"].as_str().unwrap(), i))
        .collect();
    let mut deps = vec![Vec::new(); features.len()];
    for (i, feature) in features.iter().enumerate() {
        let mut refs = Vec::new();
        strings(&feature["inputParams"], &mut refs);
        strings(&feature["persistentData"], &mut refs);
        if let Some(explicit) = items[i].get("depends_on") {
            let a = explicit
                .as_array()
                .ok_or_else(|| format!("features[{i}].depends_on must be an array"))?;
            for r in a {
                refs.push(format!(
                    "@{}",
                    r.as_str().ok_or("depends_on entries must be aliases")?
                ));
            }
        }
        for r in refs {
            validate_reference(&r, aliases).map_err(|error| format!("features[{i}]: {error}"))?;
            if let Some((a, _)) = alias_ref(&r) {
                let id = &aliases[a];
                if let Some(&p) = positions.get(id.as_str()) {
                    deps[i].push(p);
                }
            }
        }
        deps[i].sort_unstable();
        deps[i].dedup();
    }
    let mut order = Vec::new();
    while order.len() < features.len() {
        let Some(i) = (0..features.len())
            .find(|i| !order.contains(i) && deps[*i].iter().all(|d| order.contains(d)))
        else {
            return Err(format!(
                "dependency cycle among feature positions {:?}",
                (0..features.len())
                    .filter(|i| !order.contains(i))
                    .collect::<Vec<_>>()
            ));
        };
        order.push(i);
    }
    Ok((order, deps))
}

/// What [`EngineState::stage_feature_begin`] keeps until the run lands.
#[derive(Debug, Clone)]
pub(crate) struct StagedFeature {
    id: String,
    before: History,
    metadata: crate::metadata::MetadataStore,
    library: brep_kernel::PartsLibraryMap,
    staged: History,
    /// `History::edit_serial` right after the staged feature was appended.
    edit_serial: u64,
}

/// Why the user's edits are refused while a structured batch evaluates.
const BATCH_BUSY: &str = "an agent's change to this document is still evaluating";

/// Where a structured batch is ([`EngineState::author_batch_begin`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BatchStep {
    Parts,
    Document,
    Items,
    Constraints,
    Finish,
    Restoring,
    Done,
}

/// What one step of a batch asks of [`EngineState::author_batch_advance`].
enum Flow {
    /// Go on: the engine's own run (if one was started) is checked first.
    Go,
    /// A part engine's run is still in flight: answer "not yet".
    Wait,
    /// The batch's evaluation ended with this result body.
    Ran(Value),
}

/// A part engine's batch: waiting to start, or started.
enum PartWork {
    Args(Value),
    Job(Box<BatchJob>),
}

/// A structured batch in flight: everything `author_batch` used to keep on
/// its stack across its (blocking) waits, so the waits can be frames.
pub(crate) struct BatchJob {
    args: Value,
    items: Vec<Value>,
    rollback: bool,
    before: History,
    metadata: crate::metadata::MetadataStore,
    library: brep_kernel::PartsLibraryMap,
    staged: History,
    document: Value,
    aliases: BTreeMap<String, String>,
    part_aliases: BTreeMap<String, BTreeMap<String, String>>,
    part_work: Vec<(String, Value)>,
    constraint_ids: Vec<String>,
    features: Vec<Value>,
    order: Vec<usize>,
    deps: Vec<Vec<usize>>,
    step: BatchStep,
    part_results: Vec<Value>,
    /// The part definition being compiled, on an engine of its own: its
    /// batch arguments until the engine's first (empty-recipe) run lands,
    /// then its batch.
    part: Option<(Box<EngineState>, PartWork)>,
    next_part: usize,
    prepared_library: brep_kernel::PartsLibraryMap,
    outputs: BTreeMap<String, Vec<String>>,
    results: Vec<Value>,
    failed_items: BTreeSet<usize>,
    next_order: usize,
    /// The item whose run is in flight, with its partial result row.
    running: Option<(usize, Value)>,
    constraints: Option<Value>,
    constraint_errors: BTreeMap<String, String>,
    run: Option<Result<Value, String>>,
    restore: bool,
}

fn failed(report: &Value) -> bool {
    report.get("error").is_some()
        || [
            "featureErrors",
            "displayErrors",
            "unresolved",
            "featureFulfilment",
        ]
        .iter()
        .any(|key| match &report[*key] {
            Value::Object(o) => !o.is_empty(),
            Value::Array(a) => !a.is_empty(),
            _ => false,
        })
}

/// Why the agent's feature `id` is taken back: its errors, else what it could
/// not do of what it was asked (which picks are gone, and what followed).
fn failure_text(report: &Value, id: &str, errors: &[String]) -> String {
    match report["featureFulfilment"][id]["summary"].as_str() {
        _ if !errors.is_empty() => errors.join("; "),
        Some(summary) => summary.to_string(),
        None => "the feature did not evaluate".to_string(),
    }
}

fn refusal_category(refusal: &Value) -> &'static str {
    match refusal["class"].as_str() {
        Some("degenerate_arrangement" | "non_integral_genus" | "invalid_result_topology") => {
            "invalid_topology"
        }
        Some("tangent_node_singularity" | "conservative_empty_overlap") => "contact_related",
        Some("non_convergence") => "numerical_nonconvergence",
        Some("invalid_input") => "invalid_input",
        Some("unsupported_geometry") => "unsupported_geometry",
        _ => "geometry_execution_failure",
    }
}

impl EngineState {
    /// Full diagnostics from the last batch, including a rolled-back attempt.
    pub fn geometry_diagnostics(&self, id: &str) -> Option<Value> {
        self.geometry_diagnostics.get(id).cloned()
    }

    /// Wait on the installed native runner, preserving its resident geometry
    /// and delta baseline. A transaction is one app command, so other commands
    /// cannot observe its intermediate recipes. Kernel operations are not
    /// preemptible inside a feature.
    /// Stage ONE feature without waiting for it (an agent's `cad.*` write,
    /// contract §5.1/§6): snapshot the recipe, metadata and parts library,
    /// append the seeded, validated feature and hand its run to the runner,
    /// then return. [`Self::stage_feature_poll`] finishes it on the frame the
    /// run lands — committing it as one undo checkpoint, or restoring the
    /// snapshot if it failed — so no frame waits for geometry. One stage at a
    /// time per document; `item` is a batch item (`{type, params, …}`).
    pub fn stage_feature_begin(&mut self, item: &Value) -> Result<String, String> {
        if self.staged_feature.is_some() {
            return Err("document_busy: a staged feature is still evaluating".into());
        }
        if self.batch_job.is_some() {
            return Err("document_busy: an agent's batch is still evaluating".into());
        }
        if self.run_pending() || self.queries_pending() || self.mesh_imports_pending() || self.topology_pending() {
            return Err("wait for pending engine work before staging a feature".into());
        }
        if let Some(reason) = self.history.locked() {
            return Err(format!("document is locked: {reason}"));
        }
        let before = self.history.clone();
        let metadata = self.metadata.clone();
        let library = brep_kernel::parts_library_map();
        let mut staged = before.clone();
        let mut aliases = BTreeMap::new();
        if item.get("material").is_some() {
            return Err("material is a PART attribute: set it with bom_set_part_attribute, or in a feature_add_many part's document".into());
        }
        let features = prepare(&self.feature_catalogue(), std::slice::from_ref(item), &mut staged, &mut aliases)?;
        let feature = features.into_iter().next().ok_or("nothing to stage")?;
        let id = feature["inputParams"]["id"].as_str().ok_or("the staged feature has no id")?.to_string();
        let mut validation: Value = serde_json::from_str(&before.request_json()).map_err(|e| e.to_string())?;
        validation["features"].as_array_mut().ok_or("document features missing")?.push(feature.clone());
        self.placeable(std::slice::from_ref(&feature))?;
        crate::unreadable::strip_all(&mut validation);
        serde_json::from_value::<HistoryRequest>(validation).map_err(|e| format!("stage validation: {e}"))?;
        self.add_features(&[feature]);
        // The user may keep editing while the run evaluates (the frame is
        // not held): the serial after OUR write tells the finish whether
        // anything else wrote the recipe meanwhile.
        let edit_serial = self.history.edit_serial();
        // Until it lands, the user's own edits to this document are refused
        // (and said), not interleaved with the agent's.
        self.history.set_busy(Some("an agent's change to this document is still evaluating".into()));
        self.staged_feature = Some(StagedFeature { id: id.clone(), before, metadata, library, staged, edit_serial });
        Ok(id)
    }

    /// Whether a feature is staged and its run has not been finished yet.
    pub fn stage_feature_pending(&self) -> bool {
        self.staged_feature.is_some()
    }

    /// Finish a staged feature once its run has landed: `None` while it is
    /// still evaluating, else its row `{id, committed, status,
    /// generatedSolids, error}`.
    pub fn stage_feature_poll(&mut self) -> Option<Result<Value, String>> {
        if self.staged_feature.is_none() || self.run_pending() {
            return None;
        }
        let st = self.staged_feature.take()?;
        self.history.set_busy(None);
        // Say any refused user edit now: a restore below replaces the history
        // that counted it.
        if self.history.busy_refused() > self.busy_refused_seen {
            self.push_notice("Not applied: an agent's change to this document was still evaluating. Try again.");
        }
        let report: Value = serde_json::from_str(&self.history_report_json()).unwrap_or(Value::Null);
        let id = st.id.clone();
        let names: Vec<String> = serde_json::from_value(report["featureOutputs"][&id].clone()).unwrap_or_default();
        let errors: Vec<String> = report["featureErrors"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(Value::as_str)
            .filter(|e| e.starts_with(&format!("{id}:")))
            .map(|e| e.chars().take(240).collect())
            .collect();
        let evaluated = report["featureTimings"].get(&id).is_some();
        let failed = !errors.is_empty() || report["featureFulfilment"].get(&id).is_some() || report.get("error").is_some() || !evaluated;
        // Did a user edit the recipe while it evaluated?
        let interleaved = self.history.edit_serial() != st.edit_serial;
        if failed && interleaved {
            // Restoring the snapshot would throw the user's edit away: remove
            // only the staged feature, and keep everything else as it is now.
            if let Some(index) = self.history.index_of(&id) {
                self.history.remove_feature(index);
            }
            self.rerun_history();
            let why = failure_text(&report, &id, &errors);
            self.busy_refused_seen = self.history.busy_refused();
            return Some(Ok(json!({ "id": id, "committed": false, "status": "failed", "generatedSolids": [], "error": why, "rolledBack": true, "interleavedEdit": true })));
        }
        if failed {
            // Restore the snapshot exactly; the display re-runs on its own.
            self.history = st.before;
            self.metadata = st.metadata;
            brep_kernel::install_parts_library(&Default::default());
            brep_kernel::install_parts_library(&st.library);
            self.rerun_history();
            let why = failure_text(&report, &id, &errors);
            self.busy_refused_seen = self.history.busy_refused();
            return Some(Ok(json!({ "id": id, "committed": false, "status": "failed", "generatedSolids": [], "error": why, "rolledBack": true })));
        }
        if interleaved {
            // The user's own edits sit on the undo stack beside ours: leave the
            // stack as it is rather than fold them into the agent's step.
            self.history.retain_feature_allocations(&st.staged);
            self.busy_refused_seen = self.history.busy_refused();
            return Some(Ok(json!({ "id": id, "committed": true, "status": "evaluated", "generatedSolids": names, "rolledBack": false, "interleavedEdit": true })));
        }
        // One undo checkpoint for the staged write, as a batch commits.
        let final_document = self.history.request_json();
        self.history = st.before;
        if let Err(e) = self.history.adopt_document_checkpointed(&final_document) {
            return Some(Err(e));
        }
        self.history.retain_feature_allocations(&st.staged);
        self.history.set_rollback(self.history.len().saturating_sub(1));
        self.busy_refused_seen = self.history.busy_refused();
        Some(Ok(json!({ "id": id, "committed": true, "status": "evaluated", "generatedSolids": names, "rolledBack": false })))
    }

    /// Wait for the run in flight (tests drive a threaded engine with it).
    #[cfg_attr(not(test), allow(dead_code))]
    fn finish_batch_run(&mut self) {
        while self.run_pending() {
            self.pump();
            #[cfg(not(target_arch = "wasm32"))]
            if self.run_pending() {
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
        }
    }

    /// Full-document rollback includes recipe, library, metadata, counters and
    /// undo/redo. Runtime caches and the generation counter are deliberately
    /// invalidated, not rewound. No file, network or document-tab side effects.
    ///
    /// This form WAITS for every run of the batch: for a nested part engine,
    /// a test, or a host with no frame to keep. The app's command never calls
    /// it — it steps [`Self::author_batch_begin`] / [`Self::author_batch_poll`]
    /// once per frame, so a long batch (a 9 s extrude of a traced logo) never
    /// holds the window's frame thread.
    pub fn author_batch(&mut self, args: &Value) -> Result<Value, String> {
        let mut job = self.author_batch_prepare(args)?;
        loop {
            if let Some(result) = self.author_batch_advance(&mut job) {
                return result;
            }
            #[cfg(not(target_arch = "wasm32"))]
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
    }

    /// Start a structured batch without waiting for its geometry: validation
    /// and every write happen here or in later [`Self::author_batch_poll`]s,
    /// each of which only hands runs to the runner and reads what landed.
    /// `Ok(Some(result))` when it finished at once (an inline runner, or a
    /// refusal), `Ok(None)` while it evaluates. User edits to the document
    /// are refused (and said) until it ends, as for a staged feature.
    pub fn author_batch_begin(&mut self, args: &Value) -> Result<Option<Value>, String> {
        let mut job = self.author_batch_prepare(args)?;
        match self.author_batch_advance(&mut job) {
            Some(result) => result.map(Some),
            None => {
                self.batch_job = Some(Box::new(job));
                Ok(None)
            }
        }
    }

    /// Step the batch [`Self::author_batch_begin`] left running: `None` while
    /// it still evaluates (or none is running), else its result (once).
    pub fn author_batch_poll(&mut self) -> Option<Result<Value, String>> {
        let mut job = self.batch_job.take()?;
        let result = self.author_batch_advance(&mut job);
        if result.is_none() {
            self.batch_job = Some(job);
        }
        result
    }

    /// Whether a batch started by [`Self::author_batch_begin`] is still running.
    pub fn author_batch_pending(&self) -> bool {
        self.batch_job.is_some()
    }

    /// A write the batch itself makes: let it past the busy flag that
    /// refuses the user's edits while the batch runs.
    fn batch_write<R>(&mut self, write: impl FnOnce(&mut Self) -> R) -> R {
        let reason = self.history.busy().map(str::to_owned);
        self.history.set_busy(None);
        let result = write(self);
        self.history.set_busy(reason);
        result
    }

    /// Validate a batch and plan it, touching no live state.
    fn author_batch_prepare(&mut self, args: &Value) -> Result<BatchJob, String> {
        if cfg!(target_arch = "wasm32") {
            return Err("structured native authoring requires a native MCP host".into());
        }
        if self.batch_job.is_some() || self.staged_feature.is_some() {
            return Err("document_busy: an agent's change to this document is still evaluating".into());
        }
        if self.run_pending()
            || self.queries_pending()
            || self.mesh_imports_pending()
            || self.topology_pending()
        {
            return Err("wait for pending engine work before authoring a batch".into());
        }
        if let Some(reason) = self.history.locked() {
            return Err(format!("document is locked: {reason}"));
        }
        let items = args["features"]
            .as_array()
            .ok_or("features must be an array")?;
        let rollback = args["rollback_on_error"].as_bool().unwrap_or(false);
        let before = self.history.clone();
        let metadata = self.metadata.clone();
        let library = brep_kernel::parts_library_map();
        let mut staged = before.clone();
        let mut document: Value =
            serde_json::from_str(&staged.request_json()).map_err(|e| e.to_string())?;
        let mut aliases = BTreeMap::new();
        let mut part_aliases = BTreeMap::new();
        let mut part_work = Vec::new();
        let mut constraint_ids = Vec::new();
        if let Some(parts) = args.get("parts") {
            self.history.block_readable(crate::unreadable::PARTS_LIBRARY)?;
            for (i, part) in parts
                .as_array()
                .ok_or("parts must be an array")?
                .iter()
                .enumerate()
            {
                let alias = part["alias"]
                    .as_str()
                    .filter(|s| !s.is_empty() && !s.contains(['@', '/', ':']))
                    .ok_or_else(|| format!("parts[{i}].alias is required"))?;
                if aliases.insert(alias.into(), alias.into()).is_some()
                    || document["partsLibrary"].get(alias).is_some()
                {
                    return Err(format!("parts[{i}]: duplicate part {alias}"));
                }
                let mut doc = part["document"].clone();
                let native = doc["features"]
                    .as_array()
                    .ok_or_else(|| format!("parts[{i}].document.features must be an array"))?
                    .clone();
                let mut allocation_base = doc.clone();
                allocation_base["features"] = json!([]);
                let mut part_history = History::from_request_json(&allocation_base.to_string())?;
                let mut local_aliases = BTreeMap::new();
                let mut scope = EngineState::new();
                scope.inherit_plugins(self);
                scope.history = part_history.clone();
                let mut prepared = prepare(&scope.feature_catalogue(), &native, &mut part_history, &mut local_aliases)
                    .map_err(|e| format!("parts[{i}].document.{e}"))?;
                let _ = plan(&native, &prepared, &local_aliases)
                    .map_err(|e| format!("parts[{i}].document.{e}"))?;
                for (index, f) in prepared.iter_mut().enumerate() {
                    for key in ["alias", "depends_on"] {
                        if let Some(value) = native[index].get(key) {
                            f[key] = value.clone();
                        }
                    }
                }
                part_aliases.insert(alias.to_owned(), local_aliases);
                // Keep client order for result positions; the isolated batch
                // below executes its own dependency plan.
                doc["features"] = json!(prepared);
                doc["featureCounter"] = serde_json::from_str::<Value>(&part_history.request_json())
                    .unwrap_or_default()["featureCounter"]
                    .clone();
                part_work.push((alias.to_owned(), doc.clone()));
                document["partsLibrary"][alias] = json!({"sourceKey":alias,"sourceSignature":"batch", "document":doc,"snapshot":""});
            }
        }
        let features = prepare(&self.feature_catalogue(), items, &mut staged, &mut aliases)?;
        // `material` on a component names the PART's material: it goes onto
        // the part's own `partAttributes`. Only a part this batch defines can
        // take it here (an existing library part is edited through
        // `bom_set_part_attribute`, which also writes the kernel store), and
        // two components of one part must agree.
        let mut materials: BTreeMap<String, Value> = BTreeMap::new();
        for (i, item) in items.iter().enumerate() {
            let Some(material) = item.get("material") else { continue };
            let part = features[i]["inputParams"]["partName"].as_str().unwrap_or_default();
            let part = part.strip_prefix('@').unwrap_or(part).to_string();
            if !part_work.iter().any(|(alias, _)| *alias == part) {
                return Err(format!(
                    "features[{i}].material: Material is an attribute of the PART '{part}', not of this occurrence — set it with bom_set_part_attribute (only a part defined in this batch's `parts` takes it here)"
                ));
            }
            if let Some(previous) = materials.insert(part.clone(), material.clone()) {
                if previous != *material {
                    return Err(format!(
                        "features[{i}].material: part '{part}' is given two materials ({previous} and {material}); a material belongs to the part, so its components must agree"
                    ));
                }
            }
        }
        for (part, material) in materials {
            for (alias, doc) in part_work.iter_mut() {
                if *alias == part {
                    doc[super::bom::PART_ATTRIBUTES]["Material"] = material.clone();
                    document["partsLibrary"][alias.as_str()]["document"] = doc.clone();
                }
            }
        }
        let (order, deps) = plan(items, &features, &aliases)?;
        document["featureCounter"] = serde_json::from_str::<Value>(&staged.request_json())
            .unwrap_or_default()["featureCounter"]
            .clone();
        if let Some(expressions) = args.get("expressions") {
            let Some(script) = expressions.as_str() else {
                return Err("expressions must be a script string".into());
            };
            // Stored one statement per line, like every expressions write.
            document["expressions"] = Value::String(brep_kernel::format_expressions(script));
        }
        // Constraints use the native catalogue and descriptor shape.
        if let Some(constraints) = args.get("constraints") {
            let catalogue = brep_kernel::constraint_schema_catalogue();
            let mut counter = document["assembly"]["idCounter"].as_u64().unwrap_or(0);
            for (i, constraint) in constraints
                .as_array()
                .ok_or("constraints must be an array")?
                .iter()
                .enumerate()
            {
                let ty = constraint["type"]
                    .as_str()
                    .ok_or("constraint type is required")?;
                if ty == "fixed" {
                    return Err(format!("constraints[{i}].type: {}", brep_kernel::FIXED_IS_NOT_A_CONSTRAINT));
                }
                let entry = catalogue
                    .as_array()
                    .and_then(|a| a.iter().find(|e| e["type"].as_str() == Some(ty)))
                    .ok_or_else(|| format!("constraints[{i}].type: unknown constraint {ty}"))?;
                counter += 1;
                let id = format!("{}{}", entry["shortName"].as_str().unwrap_or("C"), counter);
                let mut params = json!({});
                if let Some(schema) = entry["inputParamsSchema"].as_object() {
                    for (k, v) in schema {
                        params[k] = v["default_value"].clone();
                    }
                }
                merge(
                    &mut params,
                    constraint
                        .get("params")
                        .or_else(|| constraint.get("inputParams"))
                        .unwrap_or(&json!({})),
                );
                for key in params
                    .as_object()
                    .ok_or_else(|| format!("constraints[{i}].params must be an object"))?
                    .keys()
                {
                    if entry["inputParamsSchema"].get(key).is_none() {
                        return Err(format!("constraints[{i}].params.{key}: unknown field"));
                    }
                }
                constraint_ids.push(id.clone());
                params["id"] = json!(id);
                validate_references(&params, &aliases, &format!("constraints[{i}].params"))?;
                if let Some(a) = constraint["alias"].as_str() {
                    if aliases.insert(a.into(), id).is_some() {
                        return Err(format!("constraints[{i}].alias is duplicate"));
                    }
                }
                if !document["assembly"]["constraints"].is_array() {
                    document["assembly"]["constraints"] = json!([]);
                }
                let mut persistent = constraint
                    .get("persistent_data")
                    .or_else(|| constraint.get("persistentData"))
                    .cloned()
                    .unwrap_or(json!({}));
                validate_references(
                    &persistent,
                    &aliases,
                    &format!("constraints[{i}].persistentData"),
                )?;
                let explicit = constraint
                    .get("params")
                    .or_else(|| constraint.get("inputParams"));
                // Interactive creation adopts a measurement on its first solve.
                // A batch's explicitly supplied target already expresses intent.
                for (field, flag) in [
                    ("distance", "initializedDistance"),
                    ("angle", "initializedAngle"),
                ] {
                    if explicit.is_some_and(|p| p.get(field).is_some()) {
                        persistent
                            .as_object_mut()
                            .ok_or_else(|| {
                                format!("constraints[{i}].persistent_data must be an object")
                            })?
                            .entry(flag)
                            .or_insert(json!(true));
                    }
                }
                document["assembly"]["constraints"].as_array_mut().unwrap().push(json!({"type":ty,"inputParams":params,"persistentData":persistent,"enabled":constraint.get("enabled").cloned().unwrap_or(json!(true))}));
            }
            document["assembly"]["idCounter"] = json!(counter);
        }
        if let Some(patch) = args.get("metadata") {
            let map = patch.as_object().ok_or("metadata must be an object")?;
            for key in map.keys() {
                if let Some((a, _)) = alias_ref(key) {
                    if !aliases.contains_key(a) {
                        return Err(format!("metadata.{key}: missing alias @{a}"));
                    }
                }
            }
        }
        // Parse the entire proposed request before touching any live state.
        let mut validation = document.clone();
        validation["features"]
            .as_array_mut()
            .ok_or("document features missing")?
            .extend(features.clone());
        self.placeable(&features)?;
        crate::unreadable::strip_all(&mut validation);
        serde_json::from_value::<HistoryRequest>(validation)
            .map_err(|e| format!("batch validation: {e}"))?;
        self.geometry_diagnostics.clear();
        self.history.set_busy(Some(BATCH_BUSY.into()));
        Ok(BatchJob {
            args: args.clone(),
            items: items.clone(),
            rollback,
            before,
            metadata,
            library,
            staged,
            document,
            aliases,
            part_aliases,
            part_work,
            constraint_ids,
            features,
            order,
            deps,
            step: BatchStep::Parts,
            part_results: Vec::new(),
            part: None,
            next_part: 0,
            prepared_library: Default::default(),
            outputs: BTreeMap::new(),
            results: vec![Value::Null; items.len()],
            failed_items: BTreeSet::new(),
            next_order: 0,
            running: None,
            constraints: None,
            constraint_errors: BTreeMap::new(),
            run: None,
            restore: false,
        })
    }

    /// Advance the batch as far as it goes without waiting for a run: `None`
    /// while one is in flight (the caller steps it again later), else its
    /// result. Never sleeps and never blocks on the runner.
    fn author_batch_advance(&mut self, job: &mut BatchJob) -> Option<Result<Value, String>> {
        loop {
            if self.run_pending() {
                self.pump();
                if self.run_pending() {
                    return None;
                }
            }
            let flow = match job.step {
                BatchStep::Parts => self.batch_parts(job),
                BatchStep::Document => self.batch_document(job),
                BatchStep::Items => self.batch_items(job),
                BatchStep::Constraints => self.batch_constraints(job),
                BatchStep::Finish => self.batch_finish(job).map(Flow::Ran),
                BatchStep::Restoring => {
                    self.batch_restored(job);
                    continue;
                }
                BatchStep::Done => return Some(self.batch_conclude(job)),
            };
            match flow {
                Ok(Flow::Go) => {}
                Ok(Flow::Wait) => return None,
                Ok(Flow::Ran(value)) => self.batch_settle(job, Ok(value)),
                Err(error) => self.batch_settle(job, Err(error)),
            }
        }
    }

    /// Compile each native part definition in isolation first, one engine
    /// per part. This resolves generated-output aliases inside part histories
    /// too, without turning the part into an imported/baked solid. The part
    /// engine has a runner thread of its own, so its compile is stepped like
    /// the document's runs, never run on the caller's thread.
    fn batch_parts(&mut self, job: &mut BatchJob) -> Result<Flow, String> {
        if let Some((part, work)) = job.part.as_mut() {
            let part_job = match work {
                PartWork::Job(part_job) => part_job,
                PartWork::Args(part_args) => {
                    // The engine's first run (its empty recipe) must land
                    // before its batch may start.
                    if part.run_pending() {
                        part.pump();
                        if part.run_pending() {
                            return Ok(Flow::Wait);
                        }
                    }
                    let part_job = part.author_batch_prepare(part_args)?;
                    *work = PartWork::Job(Box::new(part_job));
                    let PartWork::Job(part_job) = work else { unreachable!() };
                    part_job
                }
            };
            let Some(result) = part.author_batch_advance(part_job) else {
                return Ok(Flow::Wait);
            };
            let (part, _) = job.part.take().expect("the part engine being stepped");
            let mut evaluated = result?;
            let position = job.next_part;
            let alias = job.part_work[position].0.clone();
            for (id, details) in &part.geometry_diagnostics {
                self.geometry_diagnostics
                    .insert(format!("part:{alias}:{id}"), details.clone());
            }
            for item in evaluated["items"].as_array_mut().into_iter().flatten() {
                if let Some(id) = item["diagnostic"]["detailId"].as_str().map(str::to_owned) {
                    item["diagnostic"]["detailId"] = json!(format!("part:{alias}:{id}"));
                }
            }
            job.part_results.push(json!({"position":position,"alias":alias,"id":alias,"status":if evaluated["success"] == true {"evaluated"} else {"failed"},"committed":false,"items":evaluated["items"],"outputs":evaluated["outputs"]}));
            if evaluated["success"] != true {
                for (i, (remaining, _)) in job.part_work.iter().enumerate().skip(position + 1) {
                    job.part_results.push(json!({"position":i,"alias":remaining,"id":remaining,"status":"not_evaluated","committed":false}));
                }
                let pending: Vec<Value> = job.items.iter().enumerate().map(|(i,item)| json!({"position":i,"alias":item["alias"],"id":job.features[i]["inputParams"]["id"],"status":"not_evaluated","committed":false,"dependencyFailure":{"part":alias}})).collect();
                return Ok(Flow::Ran(
                    json!({"success":false,"requiresRestore":true,"items":pending,"partResults":job.part_results,"constraintResults":[],"aliases":job.aliases,"partAliases":job.part_aliases,"diagnosticsTool":"geometry_diagnostics"}),
                ));
            }
            job.document["partsLibrary"][alias.as_str()]["document"] =
                serde_json::from_str::<Value>(&part.history_request_json())
                    .map_err(|e| e.to_string())?;
            job.next_part += 1;
            return Ok(Flow::Go);
        }
        let Some((_, source)) = job.part_work.get(job.next_part).cloned() else {
            job.step = BatchStep::Document;
            return Ok(Flow::Go);
        };
        let mut base = source.clone();
        let part_features = base["features"].take();
        base["features"] = json!([]);
        base.as_object_mut().unwrap().remove("metadata");
        let mut part = EngineState::new();
        #[cfg(not(target_arch = "wasm32"))]
        part.set_runner(Box::new(crate::runner::ThreadRunner::new()));
        part.inherit_plugins(self);
        part.set_history_json(&base.to_string())?;
        let mut part_args = json!({"features":part_features,"rollback_on_error":true});
        if let Some(metadata) = source.get("metadata") {
            part_args["metadata"] = metadata.clone();
        }
        job.part = Some((Box::new(part), PartWork::Args(part_args)));
        Ok(Flow::Go)
    }

    /// Install the batch's parts library and recipe (constraints wait until
    /// every instance exists).
    fn batch_document(&mut self, job: &mut BatchJob) -> Result<Flow, String> {
        job.constraints = job.document.get("assembly").cloned();
        job.document.as_object_mut().unwrap().remove("assembly");
        let document = job.document.to_string();
        self.batch_write(|engine| engine.edit_document_json(&document))?;
        job.prepared_library =
            serde_json::from_value(job.document.get("partsLibrary").cloned().unwrap_or(json!({})))
                .map_err(|e| format!("partsLibrary: {e}"))?;
        job.step = BatchStep::Items;
        Ok(Flow::Go)
    }

    /// One item per call: read what the last item's run produced, then hand
    /// the next item's run to the runner.
    fn batch_items(&mut self, job: &mut BatchJob) -> Result<Flow, String> {
        if let Some((i, mut result)) = job.running.take() {
            let id = job.features[i]["inputParams"]["id"].as_str().unwrap().to_string();
            let report: Value =
                serde_json::from_str(&self.history_report_json()).map_err(|e| e.to_string())?;
            let names: Vec<String> =
                serde_json::from_value(report["featureOutputs"][&id].clone())
                    .unwrap_or_default();
            job.outputs.insert(id.clone(), names.clone());
            let errors: Vec<Value> = report["featureErrors"]
                .as_array()
                .into_iter()
                .flatten()
                .filter(|e| e.as_str().is_some_and(|e| e.starts_with(&format!("{id}:"))))
                .cloned()
                .collect();
            let has_error = !errors.is_empty()
                || report["featureFulfilment"].get(&id).is_some()
                || report.get("error").is_some();
            if has_error {
                job.failed_items.insert(i);
            }
            result["status"] = json!(if has_error {
                "failed"
            } else if report["featureTimings"].get(&id).is_some() {
                "evaluated"
            } else {
                "not_evaluated"
            });
            if result["status"] == "not_evaluated" {
                job.failed_items.insert(i);
            }
            result["generatedSolids"] = json!(names);
            self.geometry_diagnostics.insert(id.clone(), json!({"errors":errors,"refusal":report["featureRefusals"][&id],"unresolved":report["unresolved"],"fulfilment":report["featureFulfilment"][&id],"approximations":report["featureApproximations"][&id],"operation":job.features[i]["type"],"operands":job.features[i]["inputParams"],"dependencies":job.deps[i]}));
            let mut why: Vec<String> =
                errors.iter().filter_map(Value::as_str).map(|s| s.chars().take(240).collect()).collect();
            if why.is_empty() && has_error {
                why.push(failure_text(&report, &id, &[]));
            }
            result["error"] = json!(why);
            let mut references = Vec::new();
            for name in &names {
                if let Some(solid) = self.scene.solid(name) {
                    references.push(json!({"solid":name,"faces":solid.faces.iter().map(|f| &f.name).collect::<Vec<_>>(),"edges":solid.edges.iter().map(|e| &e.name).collect::<Vec<_>>()}));
                }
            }
            job.outputs.insert(
                format!("{id}/face"),
                references
                    .iter()
                    .flat_map(|r| r["faces"].as_array().into_iter().flatten())
                    .filter_map(Value::as_str)
                    .map(str::to_owned)
                    .collect(),
            );
            job.outputs.insert(
                format!("{id}/edge"),
                references
                    .iter()
                    .flat_map(|r| r["edges"].as_array().into_iter().flatten())
                    .filter_map(Value::as_str)
                    .map(str::to_owned)
                    .collect(),
            );
            result["generatedReferences"] = json!(references);
            let schema = self
                .feature_schema(job.features[i]["type"].as_str().unwrap_or(""))
                .unwrap_or_default();
            let operands: serde_json::Map<String, Value> = job.features[i]["inputParams"]
                .as_object()
                .into_iter()
                .flat_map(|o| o.iter())
                .filter(|(k, _)| {
                    matches!(
                        schema["inputParamsSchema"][*k]["type"].as_str(),
                        Some("reference_selection" | "boolean_operation")
                    ) || k.as_str() == "partName"
                })
                .map(|(k, v)| (k.clone(), v.clone()))
                .collect();
            result["diagnostic"] = json!({"operation":job.features[i]["type"],"owningComponent": if super::components::is_acomp_feature_type(job.features[i]["type"].as_str().unwrap_or("")) { Some(&id) } else { None }, "operands":operands,"affectedTopology":report["featureRefusals"][&id]["faces"],"category":if has_error { Some(refusal_category(&report["featureRefusals"][&id])) } else { None },"kernelClass":report["featureRefusals"][&id]["class"],"detailId":id});
            result["committed"] = json!(true);
            job.results[i] = result;
            return Ok(Flow::Go);
        }
        while let Some(&i) = job.order.get(job.next_order) {
            job.next_order += 1;
            let id = job.features[i]["inputParams"]["id"].as_str().unwrap().to_string();
            let blocked: Vec<usize> = job.deps[i]
                .iter()
                .filter(|d| job.failed_items.contains(*d))
                .copied()
                .collect();
            let mut result = json!({"position":i,"alias":job.items[i]["alias"],"id":id,"committed":false,"dependencies":job.deps[i]});
            if !blocked.is_empty() {
                job.failed_items.insert(i);
                result["status"] = json!("not_evaluated");
                result["dependencyFailures"] = json!(blocked);
                job.results[i] = result;
                continue;
            }
            if let Err(error) = resolve(&mut job.features[i], &job.aliases, &job.outputs) {
                job.failed_items.insert(i);
                result["status"] = json!("failed");
                result["error"] = json!({"category":"reference_resolution","message":error,"path":format!("features[{i}]")});
                job.results[i] = result;
                continue;
            }
            brep_kernel::install_parts_library(&job.prepared_library);
            self.history.set_parts_library(
                serde_json::to_value(brep_kernel::parts_library_map())
                    .map_err(|e| e.to_string())?,
            );
            let feature = job.features[i].clone();
            self.batch_write(|engine| engine.add_features(&[feature]));
            job.running = Some((i, result));
            return Ok(Flow::Go);
        }
        job.step = BatchStep::Constraints;
        Ok(Flow::Go)
    }

    /// Resolve and install the constraints once every instance exists.
    fn batch_constraints(&mut self, job: &mut BatchJob) -> Result<Flow, String> {
        job.step = BatchStep::Finish;
        let Some(mut constraints) = job.constraints.take() else {
            return Ok(Flow::Go);
        };
        if let Some(entries) = constraints["constraints"].as_array_mut() {
            let (aliases, outputs, errors) = (&job.aliases, &job.outputs, &mut job.constraint_errors);
            entries.retain_mut(|entry| {
                let id = entry["inputParams"]["id"].as_str().unwrap_or("").to_owned();
                if let Err(error) = resolve(entry, aliases, outputs) {
                    errors.insert(id, error);
                    false
                } else {
                    true
                }
            });
        }
        let mut final_doc: Value =
            serde_json::from_str(&self.history.request_json()).map_err(|e| e.to_string())?;
        final_doc["assembly"] = constraints;
        let document = final_doc.to_string();
        self.batch_write(|engine| engine.edit_document_json(&document))?;
        Ok(Flow::Go)
    }

    /// Metadata, then the batch's result rows.
    fn batch_finish(&mut self, job: &mut BatchJob) -> Result<Value, String> {
        if let Some(patch) = job.args.get("metadata").and_then(Value::as_object) {
            self.history.block_readable(crate::unreadable::METADATA)?;
            let mut merged = self.metadata.to_json();
            for (key, record) in patch {
                let mut name = json!(key);
                resolve(&mut name, &job.aliases, &job.outputs)?;
                let name = name.as_str().unwrap();
                if self.metadata.keeps(name) {
                    return Err(crate::metadata::kept_row_sentence(name));
                }
                merge(&mut merged[name], record);
            }
            self.metadata.load_json(Some(&merged));
            self.sync_colors_from_metadata();
        }
        let final_report: Value =
            serde_json::from_str(&self.history_report_json()).map_err(|e| e.to_string())?;
        let statuses = self.assembly_statuses_value();
        let constraint_failure = statuses.as_array().is_some_and(|a| {
            a.iter()
                .any(|s| s["enabled"] != false && s["satisfied"] == false)
        });
        let success = job.failed_items.is_empty()
            && !failed(&final_report)
            && !constraint_failure
            && job.constraint_errors.is_empty();
        let constraint_results: Vec<Value> = job.constraint_ids.iter().enumerate().map(|(i,id)| {
            let row = statuses.as_array().and_then(|a| a.iter().find(|r| r["id"].as_str() == Some(id)));
            let state = if job.constraint_errors.contains_key(id) || row.is_none() || row.is_some_and(|r| r["enabled"] == false) { "not_evaluated" } else if row.is_some_and(|r| r["satisfied"] == false) { "failed" } else { "evaluated" };
            json!({"position":i,"alias":job.args["constraints"][i]["alias"],"id":id,"status":state,"committed":!job.constraint_errors.contains_key(id),"error":job.constraint_errors.get(id),"diagnostics":row,"dependencyFailures":if job.constraint_errors.contains_key(id) { job.failed_items.iter().copied().collect::<Vec<_>>() } else { vec![] }})
        }).collect();
        // Keep explicitly supplied definitions, including ones not yet
        // instantiated. Normal library GC still applies on later edits.
        let mut retained_library = brep_kernel::parts_library_map();
        for (alias, _) in &job.part_work {
            if let Some(entry) = job.prepared_library.get(alias) {
                retained_library
                    .entry(alias.clone())
                    .or_insert_with(|| entry.clone());
            }
        }
        brep_kernel::install_parts_library(&retained_library);
        self.history.set_parts_library(
            serde_json::to_value(&retained_library).map_err(|e| e.to_string())?,
        );
        for result in &mut job.part_results {
            result["committed"] = json!(true);
        }
        self.geometry_diagnostics
            .insert("__report__".into(), final_report);
        Ok(json!({"success":success,"items":job.results,"partResults":job.part_results,"constraintResults":constraint_results,"aliases":job.aliases,"partAliases":job.part_aliases,"outputs":job.outputs,"diagnosticsTool":"geometry_diagnostics","constraintStatuses":statuses,"dof":self.assembly_dof_value()}))
    }

    /// The run is over: restore the snapshot (and re-run it) when it failed
    /// or rolls back, else collapse its rebuilds into one undo checkpoint.
    fn batch_settle(&mut self, job: &mut BatchJob, run: Result<Value, String>) {
        if self.history.busy_refused() > self.busy_refused_seen {
            self.push_notice("Not applied: an agent's change to this document was still evaluating. Try again.");
        }
        let restore = run
            .as_ref()
            .map(|r| r["requiresRestore"] == true || (job.rollback && r["success"] != true))
            .unwrap_or(true);
        job.run = Some(run);
        job.restore = restore;
        if restore {
            self.history = job.before.clone();
            self.metadata = job.metadata.clone();
            brep_kernel::install_parts_library(&Default::default());
            brep_kernel::install_parts_library(&job.library);
            self.rerun_history();
            // Still refuse the user's edits while the restoring run evaluates.
            self.history.set_busy(Some(BATCH_BUSY.into()));
            job.step = BatchStep::Restoring;
        } else {
            // Collapse the staged rebuilds into a single user undo checkpoint.
            let final_document = self.history.request_json();
            self.history = job.before.clone();
            match self.history.adopt_document_checkpointed(&final_document) {
                Ok(_) => {
                    self.history.retain_feature_allocations(&job.staged);
                    self.history
                        .set_rollback(self.history.len().saturating_sub(1));
                }
                Err(error) => job.run = Some(Err(error)),
            }
            job.step = BatchStep::Done;
        }
    }

    /// The restoration rebuild has landed. It may heal/GC library entries or
    /// fold a solver pose: preserve the exact pre-transaction authored state.
    fn batch_restored(&mut self, job: &mut BatchJob) {
        self.history = job.before.clone();
        self.metadata = job.metadata.clone();
        brep_kernel::install_parts_library(&Default::default());
        brep_kernel::install_parts_library(&job.library);
        job.step = BatchStep::Done;
    }

    fn batch_conclude(&mut self, job: &mut BatchJob) -> Result<Value, String> {
        self.busy_refused_seen = self.history.busy_refused();
        let restore = job.restore;
        let mut result = job.run.take().unwrap_or_else(|| Err("batch did not run".into()))?;
        result.as_object_mut().unwrap().remove("requiresRestore");
        result["rolledBack"] = json!(restore);
        result["transaction"] = json!({"validationAtomic":true,"geometryAtomic":job.rollback,"idCountersRolledBack":restore,"runtimeGenerationRolledBack":false});
        if restore {
            fn uncommit(value: &mut Value) {
                match value {
                    Value::Object(object) => {
                        if object.contains_key("committed") {
                            object.insert("committed".into(), json!(false));
                        }
                        for value in object.values_mut() {
                            uncommit(value);
                        }
                    }
                    Value::Array(array) => {
                        for value in array {
                            uncommit(value);
                        }
                    }
                    _ => (),
                }
            }
            uncommit(&mut result);
        }
        Ok(result)
    }
}

/// Transform strings are expressions, including strings nested in vec3s.
pub(super) fn contains_expression(value: &Value) -> bool {
    match value {
        Value::String(_) => true,
        Value::Array(a) => a.iter().any(contains_expression),
        Value::Object(o) => o.values().any(contains_expression),
        _ => false,
    }
}






