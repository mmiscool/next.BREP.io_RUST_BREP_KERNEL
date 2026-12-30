use super::*;
use serde_json::Value;

/// What an assembly action answers while the main-side session is still on
/// its way from the background runner (see `EngineState::ensure_assembly_session`):
/// nothing was changed, and the same action succeeds once the copy lands, a
/// frame or so later.
pub const ASSEMBLY_SESSION_PENDING: &str = "the assembly is still updating; try again in a moment";

// Assembly sessions are thread-local. The runner reads its session at the end of
// every run and ships it (`pipeline::AssemblySync`); the main thread ADOPTS that
// — the component projection, the solved constraint state, the statuses, the DOF
// summary and the overlay rows — instead of executing the history a second time.
// Componentless histories ship nothing and the projection is cleared.
//
// The ONE main-side replay left is `ensure_assembly_session`: a constraint
// mutation auto-solves against the resident geometry of the thread that asks, and
// the kernel's registry is thread-local, so the session has to exist HERE. That
// is per USER constraint edit, not per run. Mutations then call the kernel ABI,
// adopt the result with an undo checkpoint, and re-snapshot so the panels read
// the mutation before the rerun's reply lands. Auto-solve reruns the display
// history; otherwise manual Solve does.

/// What a component-insert names: an EXISTING parts-library entry (skip the
/// store read — just add an instance) or a NEW part payload to hand to
/// `add_part_to_library` (which dedups by sourceKey+signature and returns the
/// EFFECTIVE entry name the instance must reference).
pub enum ComponentInsert<'a> {
    Existing {
        part_name: &'a str,
    },
    New {
        name: &'a str,
        source_key: &'a str,
        source_signature: &'a str,
        document_json: &'a str,
    },
}

/// A STABLE content signature of a document: a sorted-key JSON walk hashed
/// with the (fixed-key, cross-process-deterministic) std SipHash. The ONE
/// signature fn, at the ENGINE altitude so app-side and engine-side writers
/// share one copy: the app's insert flow (`panels::file`), the edit-in-place
/// Finish (`panels::assembly_edit::refresh_library_entry`) and the
/// update-components comparison (`panels::update_components`) all write/compare
/// a parts-library `sourceSignature` with THIS function — a freshly inserted,
/// unchanged part must always compare up-to-date, which a second copy would
/// break the moment either drifted.
/// Uses the kernel's shared sorted-key hash, also used for in-memory library
/// fingerprints. Invalid JSON retains the raw-text hashing fallback.
pub fn document_signature(doc_json: &str) -> String {
    use std::hash::{Hash, Hasher};
    let hash = match serde_json::from_str::<serde_json::Value>(doc_json) {
        Ok(value) => brep_kernel::stable_json_hash(&value),
        Err(_) => {
            let mut hasher = std::collections::hash_map::DefaultHasher::new();
            doc_json.hash(&mut hasher);
            hasher.finish()
        }
    };
    format!("{hash:016x}")
}

/// A nested occurrence's Fix/Float as the assembly solve reads it.
///
/// `top_params` is the top-level instance's `inputParams`, `rest` the
/// occurrence's path inside it (`ACOMP2`, `ACOMP1:ACOMP2`) and `document` the
/// definition that instance places. Only an occurrence the solve moves can be
/// fixed or freed here: every instance above it must be flexible (a rigid
/// sub-assembly moves as one body, its parts never move on their own). The
/// state is the instance's own `flexibleFixed[rest]`, else the grounding of
/// the definition that places it (an explicit `isFixed`, else the first
/// component, else a legacy Fixed row that definition still carries — an
/// embedded copy keeps it until the part is saved again), as
/// `assembly::flexible` decides it.
pub fn nested_fixed_state(top_params: &Value, rest: &str, document: &Value) -> Result<bool, String> {
    let acomp = |document: &'_ Value, id: &str| -> Option<Value> {
        document["features"].as_array()?.iter().find(|f| {
            matches!(f["type"].as_str(), Some("ACOMP" | "ASSEMBLY COMPONENT")) && f["inputParams"]["id"].as_str() == Some(id)
        }).cloned()
    };
    let rigid = |name: &str| {
        format!("'{name}' is a rigid sub-assembly: it moves as one body, so its parts are not fixed or freed here. Tick Flexible on it, or edit it as the Work part")
    };
    let segments: Vec<&str> = rest.split(':').collect();
    let (last, above) = segments.split_last().ok_or("empty occurrence path")?;
    let top_name = top_params["partName"].as_str().unwrap_or_default();
    if top_params["flexible"] != Value::Bool(true) {
        return Err(rigid(top_name));
    }
    let mut document = document;
    for id in above {
        let feature = acomp(document, id).ok_or_else(|| format!("component '{id}' is missing"))?;
        let name = feature["inputParams"]["partName"].as_str().unwrap_or_default().to_string();
        if feature["inputParams"]["flexible"] != Value::Bool(true) {
            return Err(rigid(&name));
        }
        document = &document["partsLibrary"][&name]["document"];
    }
    acomp(document, last).ok_or_else(|| format!("component '{last}' is missing"))?;
    if let Some(fixed) = top_params["flexibleFixed"][rest].as_bool() {
        return Ok(fixed);
    }
    let components: Vec<&Value> = document["features"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|f| matches!(f["type"].as_str(), Some("ACOMP" | "ASSEMBLY COMPONENT")))
        .collect();
    let feature = components.iter().find(|f| f["inputParams"]["id"].as_str() == Some(last));
    if let Some(fixed) = feature.and_then(|f| f["inputParams"]["isFixed"].as_bool()) {
        return Ok(fixed);
    }
    if components.first().and_then(|f| f["inputParams"]["id"].as_str()) == Some(last) {
        return Ok(true);
    }
    let fixed_by_constraint = document["assembly"]["constraints"].as_array().into_iter().flatten().any(|c| {
        c["type"].as_str() == Some("fixed")
            && c["inputParams"]["elements"].as_array().into_iter().flatten().filter_map(Value::as_str).any(|e| e.split(':').next() == Some(*last))
    });
    Ok(fixed_by_constraint)
}

/// Rigid inverse `[Rᵀ | −Rᵀ·t]` of a component pose — used to express a picked
/// WORLD point in COMPONENT-LOCAL coordinates (the vertex-ref contract).
fn rigid_inverse_point(transform: &brep_kernel::AffineTransform, world: [f64; 3]) -> [f64; 3] {
    let m = &transform.elements;
    let d = [world[0] - m[3], world[1] - m[7], world[2] - m[11]];
    [
        m[0] * d[0] + m[4] * d[1] + m[8] * d[2],
        m[1] * d[0] + m[5] * d[1] + m[9] * d[2],
        m[2] * d[0] + m[6] * d[1] + m[10] * d[2],
    ]
}

/// The component a run fixed for the legacy Fixed `row`, which names one
/// thing, if it did (`migrated` is what the run says of the rows it met: an id
/// alone may stand on two of them, or on none).
fn fixed_component<'a>(migrated: &'a Value, row: &Value) -> Option<&'a str> {
    let id = row["inputParams"]["id"].as_str().unwrap_or("");
    let [element] = row_elements(row)[..] else { return None };
    let same = |met: &&Value| met["id"].as_str().unwrap_or("") == id && met["element"] == *element;
    migrated.as_array()?.iter().filter(same).find_map(|met| met["component"].as_str())
}

/// What a stored constraint row names, read as the kernel reads it.
fn row_elements(row: &Value) -> Vec<&str> {
    row["inputParams"]["elements"].as_array().into_iter().flatten().filter_map(Value::as_str).collect()
}

/// Put `rows` ([`EngineState::held_fixed_rows`]) back at their places in the
/// constraints of the assembly block `state`.
fn put_back(state: &mut Value, rows: &[(usize, Value)]) {
    if let Some(constraints) = state.get_mut("constraints").and_then(Value::as_array_mut) {
        for (index, row) in rows {
            constraints.insert((*index).min(constraints.len()), row.clone());
        }
    }
}

impl EngineState {
    // --- read surface ------------------------------------------------------

    /// Whether the current document is an ASSEMBLY document: any ACOMP-typed
    /// feature, or a present `assembly` constraint block. Componentless
    /// documents skip every main-side sync (zero cost for modeling files).
    pub fn history_has_assembly(&self) -> bool {
        let has_acomp = (0..self.history.len()).any(|index| {
            matches!(
                self.history.feature_type(index).as_deref(),
                Some("ACOMP") | Some("ASSEMBLY COMPONENT")
            )
        });
        has_acomp
            || self
                .history
                .assembly_block()
                .map(|block| !block.is_null())
                .unwrap_or(false)
    }

    /// The scene's component records (deterministic id order) as of the last
    /// applied run — the Assembly Structure tree's projection source. A VIEW
    /// over the scene, never an owning structure.
    pub fn assembly_components(&self) -> &[crate::pipeline::ComponentSnapshot] {
        &self.assembly_components
    }

    /// The assembly tail of the last applied run, or an empty stand-in for a
    /// componentless document / a document that has not run yet.
    fn assembly_sync(&self) -> std::borrow::Cow<'_, crate::pipeline::AssemblySync> {
        match &self.assembly_sync {
            Some(sync) => std::borrow::Cow::Borrowed(sync),
            None => std::borrow::Cow::Owned(crate::pipeline::AssemblySync::default()),
        }
    }

    /// The per-constraint status rows (`[{id, type, enabled, open, status,
    /// message, satisfied, error}]`) the run reported.
    pub fn assembly_statuses_value(&mut self) -> Value {
        match &self.assembly_sync().statuses {
            Value::Null => Value::Array(Vec::new()),
            value => value.clone(),
        }
    }

    /// The current `assembly` block (post-solve): `{constraints, idCounter}`.
    pub fn assembly_state_value(&mut self) -> Value {
        match &self.assembly_sync().state {
            // Before the first run there is no state at all; answer with the
            // empty block every caller expects rather than a bare null.
            Value::Null => serde_json::json!({ "constraints": [], "idCounter": 0 }),
            value => value.clone(),
        }
    }

    /// The last solve's DOF/diagnostics summary (`{ok, dof, rank, redundant,
    /// …}` — `movedSolids` may be absent; tolerate it).
    pub fn assembly_dof_value(&mut self) -> Value {
        self.assembly_sync().dof.clone()
    }

    /// Per-constraint overlay rows (world anchors/directions/status/value) —
    /// the constraints panel reads the evaluated value/unit for the
    /// distance/angle label suffix; the viewport graphics read the rest.
    pub fn assembly_overlay_value(&mut self) -> Value {
        match &self.assembly_sync().overlay {
            Value::Null => Value::Array(Vec::new()),
            value => value.clone(),
        }
    }

    /// The parts-library entry names currently resident (insert-flow "existing
    /// entries first" list). The main-side store, seeded by document ingest and
    /// kept current by the runs that heal or GC it (`apply_run_output` installs
    /// the store a run moved), and grown by [`insert_component`](Self::insert_component).
    pub fn parts_library_names(&mut self) -> Vec<String> {
        serde_json::from_str::<Value>(&brep_kernel::parts_library_json())
            .ok()
            .and_then(|value| {
                value
                    .as_object()
                    .map(|map| map.keys().cloned().collect::<Vec<_>>())
            })
            .unwrap_or_default()
    }

    // --- the adopt + fold (pose-authority contract) -------------------------

    /// Adopt the assembly tail the runner shipped with the applied run: the
    /// component projection, and the post-solve constraint state folded back
    /// into the document (silent — a solver write-back is not a user edit; the
    /// pose/`isFixed` half was already folded in `apply_run_output`, and the
    /// parts-library store the run moved was installed there too).
    /// Componentless documents just clear the projection.
    ///
    /// This is the call that used to be `sync_assembly`, a second full
    /// `execute_history` on the UI thread. See `pipeline::AssemblySync`.
    pub(crate) fn adopt_assembly_sync(&mut self) {
        let Some(sync) = &self.assembly_sync else {
            self.assembly_components.clear();
            // No ACOMP references left ⇒ any partsLibrary block is orphaned
            // payload (the kernel GCs the store the same way at the end of
            // every run) — drop it so deleting the last instance never leaves
            // a dangling entry in the saved document. Gated on the WHOLE
            // history, not on the run: the run executes the rolled-to PREFIX,
            // so rolling back behind the first ACOMP ships no tail while the
            // document's components — and therefore its library — are still
            // very much there. The store on this side keeps the entries (a
            // background runner GCs its own), so the history remembers them.
            if !self.history_has_assembly() {
                self.history.drop_unplaced_parts(|entry| {
                    brep_kernel::feature_pipeline::links::preparations::is_prepared_part(&entry["document"])
                });
            }
            return;
        };
        self.history.forget_unplaced_parts();
        self.assembly_components = sync.components.clone();
        let mut state = sync.state.clone();
        let held = self.held_fixed_rows(&sync.dof["migratedFixed"]);
        put_back(&mut state, &held);
        // Legacy Fixed rows this run turned into the instance setting (the
        // kernel lifecycle's migration): say so once — the fold below drops
        // them from the document, so the next run carries none.
        let rows = self.history.assembly_block().and_then(|block| block["constraints"].as_array()).into_iter().flatten().enumerate();
        let gone = rows.filter(|(index, row)| row["type"] == "fixed" && !held.iter().any(|(kept, _)| kept == index));
        let migrated: Vec<String> = gone
            .map(|(_, row)| {
                let id = row["inputParams"]["id"].as_str().unwrap_or("");
                let names = row_elements(row);
                let named = names.join("', '");
                let why = if row["enabled"] == false {
                    format!("it was disabled; it named '{named}'")
                } else if names.len() > 1 {
                    format!("it named '{named}', and one takes a single part")
                } else if let Some(component) = fixed_component(&sync.dof["migratedFixed"], row) {
                    return format!(
                        "Fixed constraint {id} is now {component}'s Fixed setting: a part is fixed on its own row, not by a constraint"
                    );
                } else {
                    format!("'{named}' names no component")
                };
                format!("Fixed constraint {id} was removed: it fixed nothing ({why}); fix a part on its own row")
            })
            .collect();
        self.fold_assembly_state(state, false);
        // Said of rows that did go: a document that takes no edit keeps them.
        let left = self.history.assembly_block().and_then(|block| block["constraints"].as_array());
        if left.into_iter().flatten().filter(|row| row["type"] == "fixed").count() == held.len() {
            for notice in migrated {
                self.push_notice(notice);
            }
        }
    }

    /// The document's legacy Fixed rows a run could not turn into an instance
    /// setting, with their places: the row names a placed component, but one
    /// the run did not build (it failed, or the history is rolled back before
    /// it). They stay in the document until a run has the component.
    /// `migrated` lists what the run made of the rows it met.
    fn held_fixed_rows(&self, migrated: &Value) -> Vec<(usize, Value)> {
        // A row that does not name exactly one thing never fixed any.
        let placed = |row: &Value| {
            let [element] = row_elements(row)[..] else { return None };
            let component = element.split(':').next()?;
            self.history.feature_type(self.history.index_of(component)?)
        };
        let rows = self.history.assembly_block().and_then(|block| block["constraints"].as_array());
        rows.into_iter()
            .flatten()
            .enumerate()
            .filter(|(_, row)| row["type"] == "fixed" && row["enabled"] != false && fixed_component(migrated, row).is_none())
            .filter(|(_, row)| placed(row).is_some_and(|ty| super::components::is_acomp_feature_type(&ty)))
            .map(|(index, row)| (index, row.clone()))
            .collect()
    }

    /// Write the post-solve `assembly` block into the document — the state half
    /// of the pose-authority write-back, which the kernel's
    /// `assembly_apply_document_json` performs alongside the pose half.
    /// `checkpoint` = true for a USER mutation (undoable), false for the silent
    /// post-run adopt. A null state (no session / no constraints yet) writes
    /// nothing.
    fn fold_assembly_state(&mut self, state: Value, checkpoint: bool) {
        if state.is_null() {
            return;
        }
        if self.history.assembly_block() == Some(&state) {
            return;
        }
        self.history.set_assembly_block(state, checkpoint);
    }

    /// Make sure a main-side kernel assembly SESSION exists for the last applied
    /// run — the one thing the runner's reply cannot carry. Returns whether it
    /// does; `false` means "not yet": the copy has been asked for and lands on
    /// a later pump, and the caller answers [`ASSEMBLY_SESSION_PENDING`] (or
    /// waits a frame) instead of acting on a session that is not there.
    ///
    /// A constraint mutation auto-solves immediately, against the resident
    /// geometry of whichever thread holds it, and the kernel's registry and
    /// session are both thread-local; so a mutation needs the session HERE.
    /// That is per USER constraint edit — adding, editing, enabling,
    /// reordering or removing a mate, inferring constraints, or pressing Solve —
    /// not per run, which is the whole difference from the old `sync_assembly`.
    /// Cheap no-op when the session is already current, and for a componentless
    /// document (nothing to solve).
    ///
    /// The runner's own session comes first: a copy asked for earlier
    /// ([`crate::runner::HistoryRunner::request_session`]) and answered for the
    /// run applied here, else the native thread's bounded hand-over
    /// ([`crate::runner::HistoryRunner::session_for_main`]) while no newer run
    /// is in flight. Only a runner that runs on this thread anyway (the inline
    /// runner) may REPLAY the history here instead: a background runner's
    /// document is never rebuilt on the UI thread — that replay ran the whole
    /// assembly, every part with a stale snapshot included, and froze the page
    /// (the wasm worker can never hand its session over synchronously).
    pub(crate) fn ensure_assembly_session(&mut self) -> bool {
        if self.assembly_session_generation == Some(self.applied_generation)
            && self.assembly_session_serial == brep_kernel::assembly_session_serial()
        {
            return true;
        }
        if !self.history_has_assembly() {
            return true;
        }
        self.session_wanted = true;
        if self.session_transfer {
            self.take_session_copies();
            if self.session_current() {
                return true;
            }
            if !self.run_pending() {
                let mut _trace = crate::run_trace::span("assembly_session_import");
                match self.runner.session_for_main(self.applied_generation) {
                    crate::runner::SessionOnMain::Resident => {
                        self.session_imports += 1;
                        self.mark_session_current();
                        return true;
                    }
                    crate::runner::SessionOnMain::Copied(transfer) => {
                        self.import_session(transfer);
                        return true;
                    }
                    crate::runner::SessionOnMain::Unavailable => {}
                }
            }
        }
        if !self.runner.session_replay_on_main() {
            self.ask_for_session();
            return false;
        }
        self.session_replays += 1;
        let request: brep_kernel::HistoryRequest =
            match serde_json::from_value(self.run_request_value()) {
                Ok(request) => request,
                Err(_) => return false, // unparseable mid-edit document — retry next frame
            };
        let mut _trace = crate::run_trace::span("assembly_session");
        let result = self.execute_plugin_history(&request);
        if let Some(trace) = _trace.as_mut() {
            trace.result(&result);
        }
        self.mark_session_current();
        true
    }

    pub(crate) fn session_current(&self) -> bool {
        self.assembly_session_generation == Some(self.applied_generation)
            && self.assembly_session_serial == brep_kernel::assembly_session_serial()
    }

    /// Install a runner's session copy as this thread's session.
    fn import_session(&mut self, transfer: brep_kernel::SessionTransfer) {
        let retired = brep_kernel::assembly_session_import(transfer);
        // Dropping the replaced copy costs milliseconds: not here.
        #[cfg(not(target_arch = "wasm32"))]
        std::thread::spawn(move || drop(retired));
        #[cfg(target_arch = "wasm32")]
        drop(retired);
        self.session_imports += 1;
        self.mark_session_current();
    }

    /// Ask the runner for a copy of the applied run's session, once per
    /// generation, and only while no newer run is in flight (that run replaces
    /// the session; the pump asks again when it lands).
    fn ask_for_session(&mut self) {
        if self.run_pending() || self.session_requested == Some(self.applied_generation) {
            return;
        }
        if self.runner.request_session(self.applied_generation) {
            self.session_requested = Some(self.applied_generation);
        }
    }

    /// Pump side: import an answered copy of the applied run's session, drop
    /// one of an older run, and — once this document has needed its session —
    /// ask for the copy of each run that lands, once.
    pub(crate) fn take_session_copies(&mut self) {
        while let Some((generation, transfer)) = self.runner.poll_session() {
            if self.session_requested == Some(generation) {
                self.session_requested = None;
            }
            if generation != self.applied_generation {
                continue; // an older run's copy: superseded
            }
            match transfer {
                Some(transfer) => {
                    if !self.session_current() {
                        self.import_session(transfer);
                    }
                    self.session_recoveries = 0;
                }
                // The runner no longer holds the applied run's session (a
                // cancel replaced it, or it ran something since): one rerun
                // installs a fresh one there — a cache hit — and its copy is
                // asked for as it lands. A second refusal is left standing:
                // the actions keep answering pending rather than replay here.
                None if self.session_recoveries == 0 && !self.run_pending() => {
                    self.session_recoveries += 1;
                    self.rerun_history();
                }
                None => {}
            }
        }
        if self.session_wanted
            && self.session_prefetched != Some(self.applied_generation)
            && !self.run_pending()
            && !self.session_current()
            && self.history_has_assembly()
            && !self.runner.session_replay_on_main()
        {
            self.session_prefetched = Some(self.applied_generation);
            self.ask_for_session();
        }
    }

    /// How often this document's session came from a main-side REPLAY of its
    /// history, and how often from the runner (automation readback; a
    /// background runner must never replay).
    pub fn assembly_session_counts(&self) -> (u64, u64) {
        (self.session_replays, self.session_imports)
    }

    /// Whether the main-side session is in place for the applied run, asking
    /// the runner for it when it is not (see `Self::ensure_assembly_session`).
    /// For a caller outside the engine that must read it on a later frame
    /// rather than act without it (a Work part push, Update components).
    pub fn assembly_session_ready(&mut self) -> bool {
        self.ensure_assembly_session()
    }

    fn mark_session_current(&mut self) {
        self.assembly_session_generation = Some(self.applied_generation);
        self.assembly_session_serial = brep_kernel::assembly_session_serial();
    }

    /// Re-read the main-side session into [`Self::assembly_sync`] after a
    /// MUTATION solved against it, so the panels (which read the snapshot, not
    /// the kernel) show the mutation immediately instead of lagging until the
    /// rerun's reply lands. The component projection is unchanged by a
    /// constraint mutation — only the solve moves poses, and the rerun brings
    /// those — so it is carried over.
    pub(crate) fn snapshot_assembly_from_session(&mut self) {
        let parse = |json: String| serde_json::from_str::<Value>(&json).unwrap_or(Value::Null);
        let components = self.assembly_components.clone();
        self.assembly_sync = Some(crate::pipeline::AssemblySync {
            components,
            state: parse(brep_kernel::assembly_state_json()),
            statuses: parse(brep_kernel::assembly_statuses_json()),
            dof: parse(brep_kernel::assembly_dof_json()),
            overlay: parse(brep_kernel::assembly_overlay_json()),
            parts_library: None,
        });
    }

    /// Run the document fold: `assembly_apply_document_json(document)` →
    /// adopt the returned document (assembly block replaced; solved poses +
    /// isFixed folded into features by `inputParams.id`). `checkpoint` = true
    /// for USER mutations (undoable), false for the silent post-run fold.
    /// A missing session (no run yet) is tolerated silently.
    fn apply_assembly_fold(&mut self, checkpoint: bool) {
        // The fold only rewrites the `assembly` block and per-feature
        // `inputParams` — it never reads `partsLibrary` — so hand it the
        // document WITHOUT the library. Otherwise every edit serialized,
        // parsed and re-serialized the whole embedded part payload three times
        // over for nothing. `adopt_document` keeps the field when the adopted
        // document carries no block, so the library survives the round trip.
        let document = self.history.request_json_without_parts_library();
        match brep_kernel::assembly_apply_document_impl(&document) {
            Ok(mut folded) => {
                let held = self.held_fixed_rows(&Value::Null);
                if let (false, Ok(mut document)) = (held.is_empty(), serde_json::from_str::<Value>(&folded)) {
                    put_back(&mut document["assembly"], &held);
                    folded = document.to_string();
                }
                let adopted = if checkpoint {
                    self.history.adopt_document_checkpointed(&folded)
                } else {
                    self.history.adopt_document(&folded)
                };
                if let Err(error) = adopted {
                    self.push_notice(format!("assembly fold failed: {error}"));
                }
                // The panels read the SHIPPED snapshot, not the kernel, so a
                // mutation that solved against the live session has to refresh
                // it — otherwise the constraint the user just added shows its
                // pre-solve status until the rerun's reply lands a frame or more
                // later. ONLY on the Ok arm: with no session the kernel's reads
                // answer with defaults, which would blank a good snapshot.
                self.snapshot_assembly_from_session();
            }
            Err(_) => {} // no session yet (fresh document before its first run)
        }
    }

    /// Shared tail of every USER constraint mutation: fold (checkpointed) and,
    /// when auto-solve is on, re-run the display history so the viewport
    /// re-poses (changed ACOMP transforms dirty their fingerprints → those
    /// instances re-execute + re-tessellate; the runner's tail re-solves).
    ///
    /// `pub(super)` because a constraint mutation also arrives from the VIEWPORT:
    /// an overlay handle drag commits on release
    /// ([`EngineState::constraint_drag_release`]) and needs the same two things
    /// this gives every panel edit — an undo entry for the drag, and a rerun
    /// that re-keys the moved instance's cache entry to its new pose.
    pub(super) fn after_constraint_mutation(&mut self) {
        self.apply_assembly_fold(true);
        if self.settings.assembly_auto_solve {
            self.rerun_history();
        } else {
            self.dirty = true;
        }
    }

    // --- constraint mutations (kernel ABI + fold + optional rerun) ----------

    /// Add a constraint (`params_json` = inputParams; the kernel mints the id
    /// from the type's short name when absent). Returns the minted id.
    pub fn assembly_add_constraint(
        &mut self,
        constraint_type: &str,
        params_json: &str,
    ) -> Result<String, String> {
        if constraint_type == "fixed" {
            return Err(brep_kernel::FIXED_IS_NOT_A_CONSTRAINT.to_string());
        }
        if !self.ensure_assembly_session() {
            return Err(ASSEMBLY_SESSION_PENDING.into());
        }
        let reply =
            brep_kernel::assembly_add_constraint_impl(constraint_type, params_json)?;
        self.after_constraint_mutation();
        let id = serde_json::from_str::<Value>(&reply)
            .ok()
            .and_then(|value| value.get("id").and_then(|id| id.as_str()).map(String::from))
            .unwrap_or_default();
        Ok(id)
    }

    /// Replace a constraint's `inputParams` (the dialog commit).
    pub fn assembly_update_constraint(&mut self, id: &str, params_json: &str) -> Result<(), String> {
        if !self.ensure_assembly_session() {
            return Err(ASSEMBLY_SESSION_PENDING.into());
        }
        brep_kernel::assembly_update_constraint_impl(id, params_json)?;
        self.after_constraint_mutation();
        Ok(())
    }

    /// Update WITHOUT the rerun tail — for callers whose own continuation
    /// re-runs anyway (the ref-select Finish, whose `end_ref_select` reruns).
    /// Still folds (checkpointed) so the document is current before that run.
    pub(crate) fn assembly_update_constraint_no_rerun(
        &mut self,
        id: &str,
        params_json: &str,
    ) -> Result<(), String> {
        if !self.ensure_assembly_session() {
            return Err(ASSEMBLY_SESSION_PENDING.into());
        }
        brep_kernel::assembly_update_constraint_impl(id, params_json)?;
        self.apply_assembly_fold(true);
        Ok(())
    }

    /// Delete a constraint.
    pub fn assembly_remove_constraint(&mut self, id: &str) -> Result<(), String> {
        if !self.ensure_assembly_session() {
            return Err(ASSEMBLY_SESSION_PENDING.into());
        }
        brep_kernel::assembly_remove_constraint_impl(id)?;
        self.after_constraint_mutation();
        Ok(())
    }

    /// Enable/disable a constraint (the row checkbox).
    pub fn assembly_set_constraint_enabled(&mut self, id: &str, enabled: bool) -> Result<(), String> {
        if !self.ensure_assembly_session() {
            return Err(ASSEMBLY_SESSION_PENDING.into());
        }
        brep_kernel::assembly_set_constraint_enabled_impl(id, enabled)?;
        self.after_constraint_mutation();
        Ok(())
    }

    /// Persist WHICH constraint has its dialog open (view state — SILENT fold,
    /// no solve, no rerun, no undo entry). An open COUNTS
    /// ([`Self::assembly_constraint_opens`]) — including a re-open of the
    /// constraint already open, which is what the dialog door needs to surface
    /// the pane for a label click on a form the user cannot see. ACCORDION: at
    /// most ONE constraint is open — opening one first closes every other inside the same silent fold,
    /// so the panel toggle, the context bar's add-from-selection, and a viewport
    /// label click all converge on a single open constraint. The constraints
    /// PANEL reads this flag as its mode: open one and its form replaces the
    /// tree (`panels::assembly_constraints`), which is why every one of those
    /// surfaces opens the dialog without knowing the panel exists.
    pub fn assembly_set_constraint_open(&mut self, id: &str, open: bool) -> Result<(), String> {
        if !self.ensure_assembly_session() {
            return Err(ASSEMBLY_SESSION_PENDING.into());
        }
        // At most one dialog is open, and closing it leaves none: a state with
        // several open (an older document, a script) must not hand the next one
        // to the tree after each "Return to tree".
        {
            let others: Vec<String> =
                serde_json::from_str::<Value>(&brep_kernel::assembly_state_json())
                    .ok()
                    .and_then(|state| {
                        state.get("constraints").and_then(|l| l.as_array()).map(|entries| {
                            entries
                                .iter()
                                .filter_map(|entry| {
                                    let cid =
                                        entry.get("inputParams")?.get("id")?.as_str()?;
                                    let is_open =
                                        entry.get("open").and_then(|v| v.as_bool()).unwrap_or(false);
                                    (is_open && cid != id).then(|| cid.to_string())
                                })
                                .collect()
                        })
                    })
                    .unwrap_or_default();
            for other in others {
                brep_kernel::assembly_set_constraint_open_impl(&other, false)?;
            }
        }
        brep_kernel::assembly_set_constraint_open_impl(id, open)?;
        if open {
            self.constraint_opens = self.constraint_opens.wrapping_add(1);
        }
        self.apply_assembly_fold(false);
        Ok(())
    }

    /// How many constraint dialogs this engine has OPENED through
    /// [`Self::assembly_set_constraint_open`] — the app's dialog door reads it
    /// beside [`Self::assembly_open_constraint`] so a re-open of the constraint
    /// already open is still an open (the id alone does not move: a viewport
    /// label click on the constraint whose form is up, made precisely because
    /// the user is on another tab).
    ///
    /// It counts the OPENS, not the flag's history. The flag itself lives in
    /// the kernel and a freshly minted constraint arrives `open: true` without
    /// passing through the setter — that one needs no count, because a new
    /// constraint brings a new id and the door's id half already sees it.
    pub fn assembly_constraint_opens(&self) -> u64 {
        self.constraint_opens
    }

    /// The id of the constraint whose DIALOG is open, or `None`.
    ///
    /// The accordion keeps at most one (`assembly_set_constraint_open` closes
    /// every other), so this is the panel's mode as ONE value. Reads the same
    /// two fields the Constraints panel's row builder reads — `inputParams.id`
    /// and `open` — off the borrowed fold state, without cloning the whole
    /// assembly block the way `assembly_state_value` does: the app's dialog
    /// door calls this every frame.
    pub fn assembly_open_constraint(&self) -> Option<String> {
        self.assembly_sync()
            .state
            .get("constraints")?
            .as_array()?
            .iter()
            .find(|entry| entry.get("open").and_then(Value::as_bool).unwrap_or(false))
            .and_then(|entry| entry.get("inputParams")?.get("id")?.as_str())
            .map(str::to_string)
    }

    /// Reorder a constraint to `index` (drag-reorder).
    pub fn assembly_move_constraint(&mut self, id: &str, index: usize) -> Result<(), String> {
        if !self.ensure_assembly_session() {
            return Err(ASSEMBLY_SESSION_PENDING.into());
        }
        brep_kernel::assembly_move_constraint_impl(id, index)?;
        self.after_constraint_mutation();
        Ok(())
    }

    // --- automatic inference (the Auto Constraints button) ------------------

    /// The constraint types the inference lane can produce — `[{type, label,
    /// icon, longName, detects, defaultOn}]`, straight off the kernel's rule
    /// table. The dialog lists THIS; it keeps no roster of its own, so a rule
    /// added in the kernel shows up as a row without an app change.
    pub fn assembly_inferable_types(&self) -> Value {
        serde_json::from_str(&brep_kernel::assembly_inferable_types_json())
            .unwrap_or_else(|_| Value::Array(Vec::new()))
    }

    /// SCAN the placed components for the constraints their placement implies,
    /// creating nothing. `options` is the kernel's `InferOptions` JSON (`{}` for
    /// the defaults; the dialog sends the ticked `types`).
    pub fn assembly_infer_constraints(&mut self, options: &str) -> Value {
        if !self.ensure_assembly_session() {
            return serde_json::json!({ "error": ASSEMBLY_SESSION_PENDING, "pending": true });
        }
        serde_json::from_str(&brep_kernel::assembly_infer_constraints_json(options))
            .unwrap_or(Value::Null)
    }

    /// Scan and CREATE, as one undoable step: the kernel adds every accepted
    /// candidate and solves the batch once, then the usual mutation tail folds
    /// the result into the document and re-runs the display. A scan that found
    /// nothing skips the tail entirely (no checkpoint, no rerun).
    pub fn assembly_apply_inferred_constraints(&mut self, options: &str) -> Value {
        if !self.ensure_assembly_session() {
            return serde_json::json!({ "error": ASSEMBLY_SESSION_PENDING, "pending": true });
        }
        let reply: Value =
            serde_json::from_str(&brep_kernel::assembly_apply_inferred_constraints_json(options))
                .unwrap_or(Value::Null);
        let created = reply
            .get("created")
            .and_then(|value| value.as_array())
            .map(|list| list.len())
            .unwrap_or(0);
        if created > 0 {
            self.after_constraint_mutation();
        }
        reply
    }

    /// Manual solve (the panel's Solve button): solve the session, fold, and
    /// ALWAYS re-run the display (that is the point of pressing Solve — it
    /// works with auto-solve disabled).
    pub fn assembly_run_solve(&mut self) -> Result<(), String> {
        if !self.ensure_assembly_session() {
            return Err(ASSEMBLY_SESSION_PENDING.into());
        }
        // Nothing to solve without components — bail BEFORE the kernel solve:
        // an empty assembly solving to a no-op is the correct result. (This
        // bail was once also the only thing between a missing session and a
        // native abort; the `_impl` doors now return that error as text.)
        if self.assembly_components().is_empty() {
            return Ok(());
        }
        brep_kernel::assembly_run_solve_impl()?;
        self.apply_assembly_fold(true);
        self.rerun_history();
        Ok(())
    }

    // --- component actions (route to the owning ACOMP feature) --------------

    /// Insert a component instance (the palette/insert flow): resolve the
    /// parts-library entry (add or reuse), refresh the document's
    /// `partsLibrary` block, append an ACOMP feature referencing the RETURNED
    /// effective part name with an identity transform, and re-run. The FIRST
    /// component of the document writes `isFixed: true` EXPLICITLY (dialog-
    /// visible); later instances write `false`. Returns the new feature id
    /// (`ACOMP<digits>` — the history's global counter mints that exact form).
    pub fn insert_component(&mut self, insert: ComponentInsert<'_>) -> Result<String, String> {
        let part_name = self.resolve_component_insert(insert)?;
        let first = !(0..self.history.len()).any(|index| {
            matches!(
                self.history.feature_type(index).as_deref(),
                Some("ACOMP") | Some("ASSEMBLY COMPONENT")
            )
        });
        let id = self.history.next_feature_id("ACOMP");
        let feature = serde_json::json!({
            "type": "ACOMP",
            "inputParams": {
                "id": id,
                "partName": part_name,
                "transform": { "translate": [0, 0, 0], "rotateEulerDeg": [0, 0, 0] },
                "isFixed": first,
            },
            "persistentData": {}
        });
        self.add_feature(&feature.to_string())?;
        Ok(id)
    }

    /// The parts-library entry an insert (or a replace) names: an existing
    /// entry as is, or a new payload added (deduplicated by
    /// sourceKey+signature) — with the document's `partsLibrary` block
    /// refreshed so the next run ingests it. Returns the EFFECTIVE entry name.
    pub(crate) fn resolve_component_insert(&mut self, insert: ComponentInsert<'_>) -> Result<String, String> {
        self.history.block_readable(crate::unreadable::PARTS_LIBRARY)?;
        let part_name = match insert {
            ComponentInsert::Existing { part_name } => {
                if !self.parts_library_names().iter().any(|name| name == part_name) {
                    return Err(format!("part '{part_name}' is not in the parts library"));
                }
                part_name.to_string()
            },
            ComponentInsert::New {
                name,
                source_key,
                source_signature,
                document_json,
            } => match brep_kernel::add_part_to_library_impl(
                name,
                source_key,
                source_signature,
                document_json,
            ) {
                Ok(part_name) => part_name,
                Err(error) => {
                    // The Insert component dialog closes on Insert, so its
                    // status line never shows this; the toast is what the user
                    // sees (a file that is not a part document, for one).
                    self.push_notice(format!("Could not insert '{name}': {error}"));
                    return Err(error);
                }
            },
        };
        // The block must ride the request so the display runner ingests the
        // (new) entry on the very next run.
        if let Ok(library) = serde_json::from_str::<Value>(&brep_kernel::parts_library_json()) {
            self.history.set_parts_library(library);
        }
        Ok(part_name)
    }

    /// Fix/Unfix a component: toggles the OWNING ACOMP feature's
    /// `inputParams.isFixed` (one truth, one undo lane) and re-runs. A nested
    /// occurrence (`ACOMP1:ACOMP2`) is fixed or freed on the top instance that
    /// lends it (`inputParams.flexibleFixed`, by instance-local path), never in
    /// the sub-assembly's document; [`nested_fixed_state`] says when that is
    /// not possible.
    pub fn set_component_fixed(&mut self, component_id: &str, fixed: bool) -> Result<(), String> {
        if let Some((top, rest)) = component_id.split_once(':') {
            self.occurrence_fixed(component_id)?;
            let index = self.history.index_of(top).ok_or_else(|| format!("no component feature '{top}'"))?;
            let mut params = self.history.feature_params(index).unwrap_or_else(|| serde_json::json!({}));
            let Some(map) = params.as_object_mut() else {
                return Err(format!("component '{top}': malformed inputParams"));
            };
            let overrides = map.entry("flexibleFixed").or_insert_with(|| serde_json::json!({}));
            if !overrides.is_object() {
                *overrides = serde_json::json!({});
            }
            overrides[rest] = Value::Bool(fixed);
            self.update_feature_params(top, &params.to_string())?;
            return Ok(());
        }
        self.set_components_fixed(&[component_id.to_string()], fixed)
    }

    /// Fix/Unfix several top-level components at once (a packed BOM row's
    /// placements): every owning ACOMP's `inputParams.isFixed`, ONE undo step,
    /// one re-run. The same write [`Self::set_component_fixed`] makes for one.
    pub fn set_components_fixed(&mut self, component_ids: &[String], fixed: bool) -> Result<(), String> {
        let mut edits = Vec::with_capacity(component_ids.len());
        for component_id in component_ids {
            if component_id.contains(':') {
                return Err(format!("'{component_id}' is a nested occurrence: fix or unfix it on its own"));
            }
            let index = self
                .history
                .index_of(component_id)
                .ok_or_else(|| format!("no component feature '{component_id}'"))?;
            let mut params = self
                .history
                .feature_params(index)
                .unwrap_or_else(|| serde_json::json!({}));
            let Some(map) = params.as_object_mut() else {
                return Err(format!("component '{component_id}': malformed inputParams"));
            };
            map.insert("isFixed".into(), Value::Bool(fixed));
            edits.push((component_id.clone(), params));
        }
        self.update_many_feature_params(&edits)?;
        Ok(())
    }

    /// Whether a nested occurrence (`ACOMP1:ACOMP2`) is fixed, or why it
    /// cannot be fixed or freed from this assembly ([`nested_fixed_state`]).
    pub fn occurrence_fixed(&self, path: &str) -> Result<bool, String> {
        let (top, rest) = path.split_once(':').ok_or_else(|| format!("'{path}' is not a nested occurrence"))?;
        let index = self.history.index_of(top).ok_or_else(|| format!("no component feature '{top}'"))?;
        let params = self.history.feature_params(index).unwrap_or_default();
        let part = params["partName"].as_str().unwrap_or_default();
        nested_fixed_state(&params, rest, &self.history.parts_library()[part]["document"])
    }

    /// Select a component in the viewport: emphasis over exactly its member
    /// solids (the tree↔viewport sync lane; a viewport pick of any member
    /// lights the tree row through the same emphasis set).
    pub fn select_component(&mut self, component_id: &str) {
        self.select_components(&[component_id.to_string()]);
    }

    /// A component's member SOLID scene names (empty for an unknown id) — the
    /// selection/hover unit COMPONENT entries resolve to.
    pub fn component_member_solids(&self, component_id: &str) -> Vec<String> {
        // A Pattern Component's id stands for its whole group (seeds and
        // instances), as a pattern-of-a-pattern seed or a sidebar selection.
        if brep_kernel::is_pattern_component_id(component_id) {
            let group = self.pattern_group(component_id);
            return self
                .assembly_components
                .iter()
                .filter(|record| group.contains(&record.id))
                .flat_map(|record| record.solids.iter().cloned())
                .collect();
        }
        self.assembly_components
            .iter()
            .filter(|record| record.id == component_id)
            .flat_map(|record| record.solids.iter().cloned())
            .collect()
    }

    /// TOGGLE a component in the current selection as ONE unit (the additive
    /// Ctrl/Cmd+click under COMPONENT promotion): when EVERY member solid is
    /// already selected the whole set deselects, otherwise the whole set joins
    /// the selection — the rest of the selection stays.
    pub fn toggle_component_selection(&mut self, component_id: &str) {
        let members = self.component_member_solids(component_id);
        if members.is_empty() {
            return;
        }
        let all_selected = members
            .iter()
            .all(|name| self.emphasis.selected_solids.contains(name));
        for name in members {
            if all_selected {
                self.emphasis.selected_solids.remove(&name);
            } else {
                self.emphasis.selected_solids.insert(name);
            }
        }
        self.emphasis.generation = self.emphasis.generation.wrapping_add(1);
        self.dirty = true;
    }

    /// Select SEVERAL components at once: emphasis over the union of their
    /// member solids (the interference window's row click highlights both
    /// participants of a pair through this).
    pub fn select_components(&mut self, component_ids: &[String]) {
        // An id may be a nested occurrence (`ACOMP2:ACOMP1`): the solids of
        // its top component under that path.
        let members: Vec<String> = self
            .assembly_components
            .iter()
            .flat_map(|record| {
                record.solids.iter().filter(move |solid| {
                    component_ids.iter().any(|id| {
                        id == &record.id
                            || (id.split(':').next() == Some(record.id.as_str()) && solid.starts_with(&format!("{id}:")))
                    })
                })
            })
            .cloned()
            .collect();
        let json = serde_json::json!({ "selected": { "solids": members } }).to_string();
        let _ = self.emphasis.apply_json(&json);
        self.dirty = true;
    }

    // --- constraint reference selection (the ref-select reuse) --------------

    /// Enter the modal reference picker for an ASSEMBLY CONSTRAINT's
    /// `elements`-style field (same widget, different commit target — Finish
    /// routes through `Self::assembly_update_constraint_no_rerun` instead of
    /// feature params). No roll-to-before: constraints pick against the FULL
    /// assembly.
    pub fn begin_ref_select_for_constraint(
        &mut self,
        constraint_id: &str,
        path: Vec<String>,
        label: String,
        filter: Vec<String>,
        multiple: bool,
        seed_names: Vec<String>,
    ) {
        let restore_index = self.history.rollback();
        self.selection_filter = SelectionFilter::from_ref_filter(&filter);
        self.ref_select = Some(RefSelectState {
            feature_id: constraint_id.to_string(),
            path,
            label,
            filter,
            multiple,
            names: seed_names,
            restore_index,
            target: RefSelectTarget::AssemblyConstraint,
            picks: 0,
            claimed: false,
            finish_requested: false,
        });
        self.sync_ref_select_emphasis();
    }

    /// Commit a finished constraint ref-select: read the constraint's params
    /// from the session state, write the picked names at the field path, and
    /// update (fold only — the caller's continuation reruns).
    pub(crate) fn assembly_commit_constraint_refs(
        &mut self,
        constraint_id: &str,
        path: &[String],
        names: &[String],
        multiple: bool,
    ) {
        let state = self.assembly_state_value();
        let Some(entry) = state
            .get("constraints")
            .and_then(Value::as_array)
            .and_then(|constraints| {
                constraints.iter().find(|entry| {
                    entry
                        .get("inputParams")
                        .and_then(|params| params.get("id"))
                        .and_then(Value::as_str)
                        == Some(constraint_id)
                })
            })
        else {
            self.push_notice(format!("unknown constraint '{constraint_id}'"));
            return;
        };
        let mut params = entry
            .get("inputParams")
            .cloned()
            .unwrap_or_else(|| serde_json::json!({}));
        let value = if multiple {
            Value::Array(names.iter().cloned().map(Value::String).collect())
        } else {
            Value::String(names.first().cloned().unwrap_or_default())
        };
        super::selection_ux::set_json_at(&mut params, path, value);
        if let Err(error) = self.assembly_update_constraint_no_rerun(constraint_id, &params.to_string())
        {
            self.push_notice(format!("constraint update failed: {error}"));
        }
    }

    /// Build the `{solidName}@x,y,z` COMPONENT-LOCAL vertex ref for a vertex
    /// pick on a component member (lane-E contract: world pick transformed by
    /// the owning component's inverse pose). `None` when the solid belongs to
    /// no component (vertex refs only exist for constraint selection).
    pub(crate) fn component_vertex_ref(
        &self,
        solid_name: &str,
        world_position: [f64; 3],
    ) -> Option<String> {
        let record = self.assembly_components.iter().find(|record| {
            record.solids.iter().any(|member| member == solid_name)
        })?;
        let local = rigid_inverse_point(&record.affine(), world_position);
        Some(format!(
            "{solid_name}@{},{},{}",
            local[0], local[1], local[2]
        ))
    }
}

impl EngineState {
    fn prepared_variant_request(&self) -> Result<brep_kernel::HistoryRequest, String> {
        if self.run_pending() || self.expression_preview().is_some() {
            return Err("Finish rebuilding and close the expression preview before reviewing preparations".into());
        }
        if self.history.rollback() != self.history.len().saturating_sub(1)
            || self.weldment_state().view != brep_kernel::feature_pipeline::weldment::View::AsMachined {
            return Err("Roll to the end and choose As machined before reviewing preparations".into());
        }
        let request = serde_json::from_value(self.history.request_value()).map_err(|e| e.to_string())?;
        self.execute_plugin_history(&request);
        Ok(request)
    }

    pub fn review_prepared_variant(&self, member: &str) -> Result<Value, String> {
        let request = self.prepared_variant_request()?;
        brep_kernel::feature_pipeline::links::preparations::review(&request, member)
    }

    pub fn create_prepared_variant(&mut self, context: &str, name: &str, member: &str, welds: &[String], key: &str) -> Result<(), String> {
        if let Some(reason) = self.history.locked() { return Err(reason.into()); }
        let request = self.prepared_variant_request()?;
        let mut document = self.history.request_value();
        brep_kernel::feature_pipeline::links::preparations::create(&mut document, &request, context, name, member, welds, key)?;
        self.edit_document_through_end(document)?;
        Ok(())
    }

    pub fn prepared_parts(&self) -> Vec<String> {
        let placed: std::collections::BTreeSet<_> = self.history.features().iter()
            .filter(|f| matches!(f["type"].as_str(), Some("ACOMP" | "ASSEMBLY COMPONENT")))
            .filter_map(|f| f["inputParams"]["partName"].as_str()).collect();
        self.history.parts_library().as_object().into_iter().flatten()
            .filter(|(name, entry)| !placed.contains(name.as_str()) && brep_kernel::feature_pipeline::links::preparations::is_prepared_part(&entry["document"]))
            .map(|(name, _)| name.clone()).collect()
    }

    pub fn link_rows(&self) -> Result<Vec<Value>, String> {
        brep_kernel::feature_pipeline::links::list_in_context(&self.history.request_value(), self.preparation_owner_available)
    }
}


