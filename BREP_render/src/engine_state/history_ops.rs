use super::*;

/// How many times in a row a dead background runner is restarted and the
/// document rebuilt before the engine stops and reports it instead.
const MAX_RUNNER_RESTARTS: u32 = 1;

// --- Scene feed (R10) -------------------------------------------------

impl EngineState {
    pub fn weldment_state(&self) -> brep_kernel::feature_pipeline::weldment::State {
        self.history.document_block("weldment").cloned()
            .and_then(|v| serde_json::from_value(v).ok()).unwrap_or_default()
    }

    pub fn set_weldment_state(&mut self, state: brep_kernel::feature_pipeline::weldment::State) -> Result<(), String> {
        if let Some(reason) = self.history.locked() { return Err(reason.to_owned()); }
        self.history.block_readable(crate::unreadable::WELDMENT)?;
        let features: Vec<_> = (0..self.history_len()).map(|i|
            (self.feature_id_at(i).unwrap_or_default(), self.feature_type_at(i).unwrap_or_default())).collect();
        state.boundary(features.iter().map(|(id, kind)| (id.as_str(), kind.as_str())))?;
        if self.weldment_state() != state {
            let block = (state != Default::default()).then(|| serde_json::json!(state));
            self.history.set_document_block("weldment", block, None);
            self.rerun_history();
        }
        Ok(())
    }

    /// Run a whole history and reconcile the display scene (R10 incremental):
    /// reused solids keep their buffers, the rest re-tessellate. Returns the build
    /// report JSON (`{featureErrors, unresolved, displayErrors}`). Marks dirty.
    ///
    /// A SCENE-ONLY one-shot: it does not touch the engine-owned history document
    /// and does not run the `Self::finish_apply` tail, so it also does not paint
    /// model colours. Callers that need those use [`Self::set_history_json`].
    pub fn run_history_json(&mut self, request_json: &str) -> Result<String, String> {
        let request: HistoryRequest = serde_json::from_str(request_json)
            .map_err(|error| format!("history request parse: {error}"))?;
        let report = self.run_plugin_scene(&request)?;
        self.dirty = true;
        Ok(with_suppressed(with_auto_targets(with_approximations(
            with_refusals(
                serde_json::json!({
                    "featureErrors": report.feature_errors,
                    "featureNotes": report.feature_notes,
                    "featureFulfilment": fulfilment_map(&report),
                    "unresolved": report.unresolved,
                    "displayErrors": report.display_errors,
                }),
                &report,
            ),
            &report,
        ), &report), &report)
        .to_string())
    }

    /// (Re)run the current rolled-to prefix of the engine's history through the
    /// SAME kernel pipeline and reconcile the display scene. Stores + returns the
    /// build report JSON.
    pub(super) fn rerun_history(&mut self) -> String {
        self.rerun_history_forcing(None)
    }

    pub(super) fn rerun_history_forcing(&mut self, feature_id: Option<&str>) -> String {
        if self.defer_plugin_run() { return self.history_report.clone(); }
        // This run publishes whatever a symbol edit did to the PORT features,
        // so `pump` need not run again for it.
        self.history.take_ports_followed();
        // Keep the incremental cache when rolling or editing: producer entries
        // own their handles, so rolling before a consuming boolean can reuse its
        // inputs. Document switches clear the cache in `set_history_json`.
        // Tag each submission with a generation; `pump` applies completed deltas
        // immediately for the inline runner or on a later frame for workers.
        // A transient preview replaces what the run evaluates, in the request
        // only: the history keeps its own source.
        self.drop_stale_expression_preview();
        let request_value = self.run_request_value();
        match serde_json::from_value::<HistoryRequest>(request_value) {
            Ok(mut request) => {
                if let Some(id) = feature_id {
                    request.force_rebuild.push(id.to_string());
                }
                // Carry the live display LOD to the runner (the request is the run
                // boundary the thread/worker receives). The runner re-tessellates
                // every resident mesh when this differs from its last run's lod.
                request.display_lod = self.settings.lod_factor;
                request.defer_stale_parts = std::mem::take(&mut self.defer_stale_next);
                self.run_generation += 1;
                // A new run supersedes a cancelled one's notice.
                self.cancelled_run = None;
                self.runner_stopped = None;
                // A worker left down after a failed restart is replaced
                // first: the library and the run go to the live one.
                self.revive_runner_if_down();
                // The PARTS-LIBRARY CHANNEL. A background runner (native
                // thread / browser worker) owns its own kernel store, so it
                // needs the library — but sending it WITH every run meant
                // stringifying every embedded part payload on the UI thread
                // for every edit, which froze the browser on an imported STEP
                // assembly. It is sent only when it CHANGES; `fetch` does not
                // run in the steady state. Inline shares this thread's store
                // and no-ops.
                self.runner.sync_parts_library(
                    brep_kernel::parts_library_revision(),
                    &mut brep_kernel::parts_library_map,
                );
                self.sync_plugin_runner();
                self.runner.submit_run(request, self.run_generation);
            }
            // A parse failure runs nothing: clear the surfaced frames/profiles (so
            // stale construction geometry does not linger — the scene keeps its
            // previous solids) and set an error report, then run the shared
            // post-apply tail synchronously (no kernel work), so this branch shares
            // the dirty/gizmo/overlay continuation verbatim with a real apply.
            Err(error) => {
                self.construction_frames.clear();
                self.sketch_profiles.clear();
                self.sketch_paths.clear();
                self.sketch_points.clear();
                self.sketch_axes.clear();
                self.wire_harness_report = None;
                self.ports_report = None;
                self.finish_apply(
                    serde_json::json!({ "error": format!("history request: {error}") }).to_string(),
                );
            }
        }
        // Inline applies the submitted run NOW; a thread impl would defer it to a
        // later frame's `pump`. Either way `history_report` is fresh once the reply
        // is applied — for Inline that is before this call returns.
        self.pump();
        self.history_report.clone()
    }

    /// Drain every completed run reply and APPLY it — the POLL/APPLY half of the
    /// M2a seam. Called from `rerun_history` for the Inline
    /// runner's immediate apply, and once per frame from the app so a future async
    /// runner's completed runs land on the main thread. A reply older than
    /// [`applied_generation`](Self::applied_generation) (a newer run that finished
    /// first) is dropped.
    pub fn pump(&mut self) {
        self.pump_with(false);
    }

    /// [`pump`](Self::pump) leaving a run reply, and a refusal asking for the
    /// parts library, for a later pump: everything else drains. For a
    /// background document whose library is not installed this frame (see
    /// [`run_landing`](Self::run_landing)); a reply that arrives meanwhile
    /// waits for the next frame, which installs the library first.
    pub fn pump_holding_runs(&mut self) {
        self.pump_with(true);
    }

    fn pump_with(&mut self, hold_runs: bool) {
        self.history.begin_frame();
        // A user edit refused because an agent's staged feature is evaluating
        // is said, once per refusal, rather than silently dropped.
        if self.history.busy_refused() > self.busy_refused_seen {
            self.busy_refused_seen = self.history.busy_refused();
            self.push_notice(format!(
                "Not applied: {}. Try again when it has finished.",
                self.history.busy().unwrap_or("an agent's change to this document is still evaluating")
            ));
        }
        if let Some(error) = self.runner.poll_failure() {
            self.recover_from_runner_failure(error);
        }
        self.pump_plugin_installations();
        // The runner REFUSED a run because its resident parts library could not
        // serve it (see `Reply::NeedPartsLibrary`). It has already forgotten
        // its copy, so re-running re-installs the library and re-submits. This
        // is a real path, not just a tripwire: the kernel's orphan GC drops
        // entries at the end of every run, so an undo to zero components empties
        // the RUNNER's store while this side's (which never ran) keeps
        // everything — no revision bookkeeping can see that, only the runner's
        // content preflight can. `library_resync` breaks the rerun→pump→rerun
        // recursion (the reinstall makes the second attempt succeed, but a
        // guard beats relying on that). The guard is tested FIRST because
        // `poll_library_request` CONSUMES the flag — polling it while a resync
        // is already in flight would swallow a second refusal.
        if !hold_runs && !self.library_resync && self.runner.poll_library_request() {
            self.library_resync = true;
            self.rerun_history();
            self.library_resync = false;
        }
        // A symbol edit relabelled, added or removed a PORT feature. The eCAD
        // editors write their blocks straight into the history, which does not
        // run it, so the run happens here, on the next frame, for every host.
        if self.history.take_ports_followed() {
            self.rerun_history();
        }
        // Phases arrive before their import's final reply; only a preview
        // asks for them.
        while let Some(phase) = self.runner.poll_mesh_import_phase() {
            if self.pending_mesh_imports.get(&phase.id) == Some(&MeshImportDestination::Preview) {
                self.mesh_preview_phases.push_back(phase);
            }
        }
        while let Some(reply) = self.runner.poll_region_fit() {
            self.region_fit_results.push_back(reply);
        }
        while let Some(reply) = self.runner.poll_apply_region_choices() {
            self.apply_choices_results.push_back(reply);
        }
        while let Some(reply) = self.runner.poll_mesh_import() {
            // A document switch clears this set. Ignore any older reconstruction
            // reply that was already running when its Reset crossed the queue.
            let Some(destination) = self.pending_mesh_imports.remove(&reply.id) else {
                continue;
            };
            if destination == MeshImportDestination::Preview {
                self.mesh_preview_results.push_back(reply);
                continue;
            }
            match reply.result {
                Ok(output) => match self.import_step_feature(&output.step_text) {
                    Ok(_) => {
                        self.push_notice(
                            "RANSAC reconstruction complete; building imported CAD body",
                        );
                        for message in output.report.messages.iter().filter(|m| m.starts_with("3MF texture")) {
                            self.push_notice(message.clone());
                        }
                        // A body the chain refused is left out of the model;
                        // say so, by name, rather than let it vanish.
                        if let Some(notice) = crate::runner::refused_bodies_notice(&output.report)
                        {
                            self.push_notice(notice);
                        }
                    }
                    Err(error) => self.push_notice(format!("mesh import failed: {error}")),
                },
                Err(error) => self.push_notice(format!("mesh import failed: {error}")),
            }
        }
        // STEP probes: the parse ran on the runner; stash the structure it
        // found (the import consumes it) and queue the outcome for the panel.
        while let Some(reply) = self.runner.poll_step_probe() {
            if !self.pending_step_probes.remove(&reply.id) {
                continue; // cancelled, or a document switch — nobody is waiting
            }
            if let Some(outline) = reply.outline {
                self.chosen_ball_holds.extend(reply.ball_holds.map(|holds| (reply.id, holds)));
                let outcome = match outline {
                    Ok(Some(outline)) => super::StepProbeOutcome::Outline(
                        super::model_io::StepAssemblyProbe {
                            parts: outline.parts,
                            instances: outline.instances,
                            nested_depth: outline.nested_depth,
                        },
                    ),
                    Ok(None) => super::StepProbeOutcome::Flat,
                    Err(error) => super::StepProbeOutcome::Failed(error),
                };
                self.step_probe_results.push_back((reply.id, outcome));
                continue;
            }
            let outcome = match reply.result {
                Ok(Some(assembly)) => {
                    let probe = super::model_io::probe_counts(&assembly);
                    // The kernel already refuses a structure that reaches no
                    // geometry, so this is belt-and-braces: an assembly with
                    // zero instances would import as zero components, which
                    // is the silent failure the structured lane forbids.
                    if probe.instances == 0 {
                        super::StepProbeOutcome::Flat
                    } else {
                        self.pending_step_assembly = Some(assembly);
                        super::StepProbeOutcome::Structure(probe)
                    }
                }
                Ok(None) => super::StepProbeOutcome::Flat,
                Err(error) => super::StepProbeOutcome::Failed(error),
            };
            self.step_probe_results.push_back((reply.id, outcome));
        }
        if let Some(at) = self.runner.poll_scad_import_progress() {
            if let Some((_, _, step)) = self.pending_scad_import.as_mut().filter(|(id, ..)| *id == at.id) {
                *step = at.step;
            }
        }
        while let Some(reply) = self.runner.poll_scad_import() {
            if self.pending_scad_import.take_if(|(id, ..)| *id == reply.id).is_some() {
                self.scad_import_result = Some(reply.outcome);
            }
        }
        // The in-flight run's latest progress report (a background runner
        // posts one before each feature it executes). Kept only for a run
        // newer than the applied one: a report from a superseded run — or one
        // still arriving after a cancel bumped the generations — is stale.
        if let Some(progress) = self.runner.poll_progress() {
            if progress.generation > self.applied_generation {
                self.run_progress = Some(progress);
            }
        }
        self.pump_plugin_callbacks();
        while let Some(reply) = if hold_runs { None } else { self.runner.poll_run() } {
            self.runs_replied += 1;
            if reply.generation >= self.run_generation && self.accept_plugin_run(&reply) {
                self.applied_generation = reply.generation;
                self.runner_failures = 0;
                self.apply_run_output(reply.output);
            } else {
                // Superseded — but the runner's baseline has moved past every
                // display in it, so a later keep can name one of them. Hold
                // them for that keep (see `superseded_displays`).
                for (name, _handle, maybe) in reply.output.snapshot {
                    if let Some(display) = maybe {
                        self.superseded_displays.insert(name, display);
                    }
                }
            }
        }
        // A document's first run showed parts made by another kernel build
        // from their snapshots: the model is on screen, so frame it now, and
        // rebuild those parts in a second run (the default rule), whose
        // progress the busy line names. Submitted in this same pump, so the
        // document never reads as settled with stale parts in it.
        if let Some(stale) = self.stale_parts_shown.take() {
            if self.pending_fit {
                self.pending_fit = false;
                self.zoom_to_fit();
            }
            self.stale_parts = stale;
            self.rerun_history();
        }
        // A session copy asked for earlier lands here; once the document has
        // needed its session, the copy of a run that just landed is asked for.
        self.take_session_copies();
        // A component replace classifies its mates once its run has landed.
        if self.replace_pending.is_some() {
            self.finish_component_replace();
        }
        if !self.run_pending() {
            self.run_progress = None;
        }
        // Deferred one-shot framing (Import / Open): frame the scene the moment the
        // run they submitted has fully landed. Consumed unconditionally once the run
        // is no longer pending — even when it produced no solids (bbox empty →
        // `zoom_to_fit` no-ops) — so a later unrelated run never inherits a stale fit.
        if self.pending_fit && !self.run_pending() {
            self.pending_fit = false;
            self.zoom_to_fit();
        }
        if self.instructions_wizard_pending && !self.run_pending() {
            self.instructions_wizard_pending = false;
            if let Err(error) = self.instructions_run_wizard() {
                self.push_notice(format!("The instructions wizard could not run: {error}"));
            }
        }
        if self.instructions_views_pending && !self.run_pending() {
            self.instructions_views_pending = false;
            if let Err(error) = self.instructions_refresh_views() {
                self.push_notice(format!("The re-targeted steps' views could not be made: {error}"));
            }
        }
        // Drain any completed measurement replies too (a background runner surfaces
        // them a frame after selection); for Inline this is a no-op each frame since
        // `object_info_json` already pumped its own query same-call.
        self.pump_queries();
        self.pump_topology();
        self.pump_sheet_lines();
        self.pump_weld_clash();
        // The CAM generation queue: progress and replies, then the next job.
        self.cam_pump();
    }

    /// Ask the runner for the B-rep topology of the displayed solids `names`
    /// that the scene does not hold for their current handle and that have not
    /// been asked for since the last applied run, then drain whatever has
    /// already answered (all of it, for the synchronous Inline runner). The
    /// drawing sheet's door, and the balloon bubble drag's (which re-projects
    /// the arrow head on the exact solid, `pmi_reproject_balloon_head`):
    /// nothing else needs topology on this side, so a document with neither a
    /// sheet nor a dragged balloon never asks.
    pub fn request_exact_solids<'a>(&mut self, names: impl IntoIterator<Item = &'a str>) {
        let mut wanted: Vec<(String, u32)> = Vec::new();
        for name in names {
            let Some(display) = self.scene.solid(name) else { continue };
            let handle = display.source_handle;
            if handle == 0 || display.is_sketch || self.scene.exact_solid(name).is_some() {
                continue;
            }
            if self.topology_asked.insert(handle) {
                wanted.push((name.to_string(), handle));
            }
        }
        if !wanted.is_empty() {
            self.next_topology_id += 1;
            let id = self.next_topology_id;
            self.pending_topology.insert(id);
            self.runner.submit_topology(crate::runner::TopologyRequest { id, solids: wanted });
        }
        self.pump_topology();
    }

    /// Fold every answered topology request into the scene. A reply for a
    /// display that has moved on to another handle is dropped; the next
    /// projection asks for the new one.
    pub fn pump_topology(&mut self) {
        let mut landed = false;
        while let Some(reply) = self.runner.poll_topology() {
            if !self.pending_topology.remove(&reply.id) {
                continue; // cancelled, or a document switch
            }
            for (name, handle, solid) in reply.solids {
                self.scene.set_exact_solid(&name, handle, solid);
            }
            landed = true;
        }
        if landed {
            self.pmi_refresh_stale_balloon();
        }
    }

    /// Whether a topology request is still in flight — the frame loop and the
    /// idle contract wait on it like a measurement query.
    pub fn topology_pending(&self) -> bool {
        !self.pending_topology.is_empty()
    }

    /// Whether a measurement query is still in flight (its reply not yet drained) —
    /// the query analogue of [`run_pending`](Self::run_pending), so the app keeps the
    /// frame loop alive until a background runner's measurement lands and displays.
    /// Always `false` for the synchronous Inline runner.
    pub fn queries_pending(&self) -> bool {
        !self.pending_query.is_empty()
    }

    /// Whether RANSAC reconstruction is still executing on the native runner
    /// thread or browser worker.
    pub fn mesh_imports_pending(&self) -> bool {
        !self.pending_mesh_imports.is_empty()
    }

    /// Whether the run in flight has something to land this frame: its reply,
    /// a refusal to re-submit, or plugin work (which is not told apart). A
    /// background document's [`pump`](Self::pump) needs its own parts
    /// library installed only then.
    pub fn run_landing(&mut self) -> bool {
        self.run_pending() && (self.plugin_work_pending() || self.runner.run_reply_waiting())
    }

    /// Whether a submitted run has not yet been applied (`run_generation !=
    /// applied_generation`). Always `false` for the synchronous Inline runner
    /// (submit → immediate `pump` keeps the two in lockstep); a background runner
    /// uses it to keep the frame loop alive until its reply lands.
    pub fn run_pending(&self) -> bool {
        self.run_generation != self.applied_generation || self.plugin_work_pending()
    }

    /// The generation of the last APPLIED run — bumps once per applied history
    /// run (document loads, edits, constraint mutations, solves). A cheap
    /// staleness key for app-side caches derived from the applied document
    /// (the update-components outdated badge keys on it).
    pub fn applied_generation(&self) -> u64 {
        self.applied_generation
    }

    /// What the in-flight run is executing right now, as far as the runner
    /// has reported (see [`crate::runner::RunProgress`]); `None` when nothing
    /// is running or the run has not reached its first executed feature.
    pub fn run_progress(&self) -> Option<&crate::runner::RunProgress> {
        self.run_progress.as_ref()
    }

    /// The feature id the last cancelled run was executing (empty when it was
    /// cancelled before any progress arrived), until the next submit.
    pub fn cancelled_run(&self) -> Option<&str> {
        self.cancelled_run.as_deref()
    }

    /// What the background worker said when it stopped for the second time in
    /// a row and was left down, until the next submit. While this is set the
    /// document on screen is NOT built from its history, and
    /// [`cancelled_run`](Self::cancelled_run) (set alongside, for the readers
    /// that only ask whether the report on hand is current) does not mean a
    /// cancel: the host says why instead (the browser's page whose app was
    /// updated on the server names the reload that fixes it).
    pub fn runner_stopped(&self) -> Option<&str> {
        self.runner_stopped.as_deref()
    }

    /// CANCEL the in-flight run. The runner abandons its work and comes back
    /// with an EMPTY resident registry (a fresh thread / a fresh worker — see
    /// [`crate::runner::HistoryRunner::cancel`]), so this side forgets
    /// everything that was waiting on it: the run itself (generations are
    /// bumped past it, so a straggling reply from the old runner is dropped
    /// as stale), pending measurement queries, document-bound mesh imports
    /// and a deferred fit. The DISPLAY SCENE is left as the last applied run
    /// built it — the document is ahead of it now, which the notice says; the
    /// next edit re-runs the whole history through the new runner (a cold
    /// run: the warm cache went with the old one). Nothing inside a feature
    /// is interruptible, so the native thread keeps burning CPU until the
    /// feature it is on finishes; the browser worker is terminated outright.
    ///
    /// `false` when nothing was running, or the runner cannot abandon (the
    /// synchronous Inline runner, whose runs are over before anyone can ask).
    pub fn cancel_run(&mut self) -> bool {
        self.cancel_run_with_notice(true)
    }

    pub(super) fn cancel_run_with_notice(&mut self, notify: bool) -> bool {
        if self.plugin_installation_pending() { return false; }
        if self.cancel_plugin_action() { return true; }
        if !self.run_pending() {
            return self.cancel_step_probes();
        }
        if !self.runner.cancel() {
            return false;
        }
        let (stalled_on, dropped_imports, dropped_probes) = self.forget_runner_work();
        self.cancelled_run = Some(stalled_on.clone().unwrap_or_default());
        if notify {
            self.push_notice(match stalled_on {
                Some(id) if !id.is_empty() => format!(
                    "Run cancelled while executing {id}. The model shows the last completed \
                     result; edit or delete the feature to rebuild."
                ),
                _ => "Run cancelled. The model shows the last completed result; the next edit \
                      rebuilds it."
                    .to_string(),
            });
        }
        self.notice_dropped_runner_work(dropped_imports, dropped_probes);
        true
    }

    /// Stop the STEP files being read while no history runs. Nothing inside a
    /// read is interruptible, so the runner is replaced as for a run, and the
    /// model, complete until then, is built again on the new one: that takes
    /// its time, but the next edit does not wait for a read nobody wants.
    fn cancel_step_probes(&mut self) -> bool {
        if !self.step_probes_pending() || !self.runner.cancel() {
            return false;
        }
        let (_, dropped_imports, dropped_probes) = self.forget_runner_work();
        self.notice_dropped_runner_work(dropped_imports, dropped_probes);
        self.rerun_history();
        true
    }

    /// After the runner was replaced by an empty one (a cancel, or a browser
    /// worker that died): forget everything that was waiting on the old one.
    /// Returns the feature the run had reached and how many mesh imports and
    /// STEP probes were dropped.
    fn forget_runner_work(&mut self) -> (Option<String>, usize, usize) {
        // The replaced runner holds no session, and drops any answer pending.
        self.session_requested = None;
        let stalled_on = self.run_progress.take().map(|progress| progress.feature_id);
        // Past every generation submitted so far: a reply the old runner
        // already posted (sitting in the main event loop on wasm) carries an
        // older number than this and is dropped by `pump`'s gate.
        self.run_generation += 1;
        self.applied_generation = self.run_generation;
        self.pending_query.clear();
        // The new runner's registry counts handles from one again, so every
        // topology keyed by an old handle could alias a new display.
        self.pending_topology.clear();
        self.topology_asked.clear();
        self.scene.clear_exact_solids();
        self.sheet_lines.forget();
        // The old runner's held displays name ITS handles; the new one's
        // first run emits every display afresh.
        self.superseded_displays.clear();
        let dropped_imports = self.pending_mesh_imports.len();
        self.pending_mesh_imports.clear();
        if self.pending_scad_import.take().is_some() {
            self.scad_import_result = Some(crate::scad_import::ScadImportOutcome::Failed("the import's background worker was stopped".to_string()));
        }
        let dropped_probes = self.pending_step_probes.len();
        self.pending_step_probes.clear();
        self.pending_fit = false;
        self.instructions_wizard_pending = false;
        self.instructions_views_pending = false;
        self.library_resync = false;
        (stalled_on, dropped_imports, dropped_probes)
    }

    fn notice_dropped_runner_work(&mut self, dropped_imports: usize, dropped_probes: usize) {
        if dropped_imports > 0 {
            self.push_notice(format!(
                "cancelled {dropped_imports} pending mesh import{}",
                if dropped_imports == 1 { "" } else { "s" }
            ));
        }
        if dropped_probes > 0 {
            self.push_notice("cancelled the STEP file being read — upload it again to import it");
        }
    }

    /// The runner's background agent DIED (see
    /// [`crate::runner::HistoryRunner::poll_failure`]): a browser worker that
    /// could not start, or trapped. Nothing it held will answer, so without
    /// this the busy line said "Rebuilding model" forever over an empty scene.
    /// Replace it as a cancel does and
    /// rebuild the document on the new one; a second failure in a row stops
    /// retrying and says so, rather than restarting a worker that dies on
    /// this document every time (the next edit tries again, with one restart).
    ///
    /// Giving up spawns NOTHING: the dead agent is left down until the next
    /// run needs one ([`revive_runner_if_down`](Self::revive_runner_if_down)).
    /// Replacing it here as well made a worker that dies on start die again
    /// by itself, with the counter just
    /// reset, so the restart and the give-up alternated without end.
    fn recover_from_runner_failure(&mut self, error: String) {
        if self.runner_down {
            // Already said; a late death report of the agent left down.
            return;
        }
        self.runner_failures += 1;
        let stalled_on = self.run_progress.as_ref().map(|progress| progress.feature_id.clone());
        let was_running = self.run_pending();
        let restart = self.runner_failures <= MAX_RUNNER_RESTARTS;
        if restart {
            self.runner.cancel();
        }
        let (_, dropped_imports, dropped_probes) = self.forget_runner_work();
        self.notice_dropped_runner_work(dropped_imports, dropped_probes);
        if restart {
            self.push_notice(format!("The model's background worker stopped ({error}); restarted it and rebuilding."));
            self.rerun_history();
        } else {
            // Said; the user's next edit is a fresh try with one restart of its own.
            self.runner_failures = 0;
            self.runner_down = true;
            self.cancelled_run = was_running.then(|| stalled_on.unwrap_or_default());
            self.runner_stopped = Some(error.clone());
            self.push_notice(format!(
                "The model's background worker stopped again ({error}). The model shows the last \
                 completed result; reload the page to try again."
            ));
        }
    }

    /// Before a run is submitted: an agent left down after a failed restart
    /// (see [`recover_from_runner_failure`](Self::recover_from_runner_failure))
    /// is replaced now, so the run goes to a live one and not into the dead
    /// one where it would wait forever.
    pub(super) fn revive_runner_if_down(&mut self) {
        if std::mem::take(&mut self.runner_down) {
            // (`cancel` also drops a death report the dead agent left queued.)
            self.runner.cancel();
        }
    }

    /// How many run replies the runner has sent back (see `runs_replied`).
    pub fn runs_replied(&self) -> u64 {
        self.runs_replied
    }

    /// Whether the display scene currently holds at least one solid. Used by the
    /// app's async-safe first-frame framing: under a background runner (thread /
    /// worker) the seed run lands a frame (or many) after boot, so the shell waits
    /// for `has_solids() && !run_pending()` before its one-shot `zoom_to_fit`.
    pub fn has_solids(&self) -> bool {
        !self.scene.solids().is_empty()
    }

    /// Swap in a different history runner (the platform injects its own — the native
    /// app installs a [`ThreadRunner`](crate::runner::ThreadRunner); wasm keeps the
    /// default Inline until M3's worker). Resets the new runner's delta baseline so
    /// the next run rebuilds fully. Call BEFORE seeding a document so the seed builds
    /// through the installed runner.
    pub fn set_runner(&mut self, runner: Box<dyn crate::runner::HistoryRunner>) {
        self.invalidate_weld_clash();
        self.runner = runner;
        self.plugin_runner_replaced();
        self.runner.reset();
        // A reset drops any answer still on its way.
        self.session_requested = None;
        self.superseded_displays.clear();
        self.pending_mesh_imports.clear();
        self.mesh_preview_results.clear();
        self.pending_topology.clear();
        self.topology_asked.clear();
        self.scene.clear_exact_solids();
        self.sheet_lines.forget();
    }

    /// Apply a [`SceneRunner`](crate::pipeline::SceneRunner) delta to the display
    /// scene and build the history report JSON — the APPLY half of the M2a seam.
    ///
    /// Reconcile preserving ORDER + reuse: MOVE every current display out of the
    /// scene ([`RenderScene::drain`](crate::scene::RenderScene::drain)) into a
    /// name-keyed `kept` map, then reinsert in snapshot order — a fresh entry
    /// (`Some`) replaces, an UNCHANGED entry (`None`) reuses its moved-out display
    /// (stable `revision` ⇒ GPU-buffer reuse, Task-1; its `source_handle` equals
    /// the run's handle by the monotonic-handle reuse invariant). Leftovers in
    /// `kept` — departed kernel solids AND the previous run's sketch sheets — are
    /// dropped; `refresh_committed_sketches` (run in the shared continuation after)
    /// re-adds the sheets, so dropping them here is correct.
    ///
    /// Then the report continuation (identical to the pre-seam run): keep the run's
    /// resolved frames + solved sketch profiles and fold the per-feature timings /
    /// output-names into the id-keyed report JSON, then hand it to
    /// [`finish_apply`](Self::finish_apply) — the shared dirty/gizmo/overlay tail
    /// that the parse-error branch in [`rerun_history`](Self::rerun_history) also
    /// calls, so both paths share the continuation verbatim.
    pub(super) fn apply_run_output(&mut self, output: crate::pipeline::RunOutput) {
        self.clear_bend_face_selection();
        let crate::pipeline::RunOutput {
            snapshot,
            mut report,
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
            field_colours,
            consumed,
            assembly,
            stale_parts,
        } = output;
        self.copy_sources = copy_sources.into_iter().collect();
        self.field_colours = field_colours.into_iter().collect();
        self.copy_tags = copy_tags.into_iter().collect();
        // Parts shown from a stale snapshot: the pump rebuilds them next. A
        // run that showed none ends any rebuild in progress.
        if stale_parts.is_empty() {
            self.stale_parts.clear();
        } else {
            self.stale_parts_shown = Some(stale_parts);
        }
        for (id, data) in &report.plugin_persistent_data {
            self.history.fold_plugin_persistent_data(id, data.clone());
        }
        // A Transform Face whose `pivot` is still null gets the default its own
        // run computed (`transform_face::DEFAULT_PIVOT_KEY`), stored without an
        // undo step — but only while its faces are the ones that run resolved.
        for (id, pivot, faces) in &report.face_transform_pivots {
            self.fold_face_transform_pivot(id, *pivot, faces);
        }
        // The runner already forced fresh displays for the solver-moved solids
        // (their snapshot entries arrive `Some`); nothing extra to do main-side.
        let _ = moved_solids;
        // Un-pose the active PMI view's exploded displays BEFORE the reconcile
        // keeps them, so the re-pose after apply starts from the modeling
        // pose and never compounds. A live component drag's poses go first
        // (they were applied last).
        self.component_live_restore();
        self.pmi_restore_explode();
        // A motion study's posed frame goes too (re-posed after apply).
        self.simulation_restore_displays();

        // The names this run consumed, for the committed-sketch refresh in the
        // tail below — the runner folded them, so the UI thread does not execute
        // the history a second time to fold them again.
        self.consumed_names = consumed.into_iter().collect();
        // Adopt the run's assembly tail. The PARTS LIBRARY comes out of it here
        // rather than in `adopt_assembly_sync`, so the (potentially megabyte)
        // store is installed and mirrored into the document exactly once, on the
        // run that moved it, and never kept in the snapshot afterwards.
        self.assembly_sync = assembly.map(|mut sync| {
            // Layout edits can split a repeated member or change its placement.
            // Save and the next rebuild must use the definition actually placed.
            if self.history.features().iter().any(|f| f["type"]=="FRAME_LAYOUT") {
                for c in &mut sync.components {
                    if self.history.index_of(&c.id).is_some_and(|i|
                        self.history.features()[i]["inputParams"]["frameLayout"].is_string()) {
                        let pose = brep_kernel::transform_to_pose_params(&c.affine());
                        self.history.fold_param_no_undo(&c.id,"partName",serde_json::json!(c.part_name));
                        self.history.fold_param_no_undo(&c.id,"transform",pose.clone());
                        c.authored_transform = pose;
                    }
                }
            }
            if let Some(library) = sync.parts_library.take() {
                // CLEAR, then install. `install_parts_library` keeps a resident
                // entry whose identity (source key + signature + document hash)
                // matches the incoming one VERBATIM — the right rule for the
                // main → runner direction it was written for, because the
                // runner may hold a heal the sender never saw. This is the
                // other direction: the run that just healed an entry (a heal
                // rewrites the snapshot and deliberately does NOT change the
                // identity) is the one holding the newer copy, so keeping the
                // resident one would silently drop it and the document would
                // re-heal on every open. Emptying first makes every incoming
                // entry a fresh insert, i.e. "the store IS what the run left".
                brep_kernel::install_parts_library(&Default::default());
                brep_kernel::install_parts_library(&library);
                if let Ok(block) = serde_json::to_value(&library) {
                    self.history.set_parts_library(block);
                }
            }
            sync
        });

        // --- assembly pose-authority fold -------- Adopt the solver's pose /
        // isFixed write-backs into the owning ACOMP features by
        // `inputParams.id` BEFORE anything persists or re-runs this document.
        // Deliberately NOT `update_feature_params`: the fold must not mint an
        // undo entry nor trigger a rerun (rerun → solve → fold → rerun would
        // loop); `fold_param_no_undo` writes the param silently, and the next
        // run's request simply carries the solved pose (a no-motion solve emits
        // no updates, so fingerprints never churn).
        for (id, pose) in assembly_poses {
            self.fold_assembly_pose(&id, pose);
        }
        // A legacy Fixed row migrated by the run: the instance setting it
        // became (`isFixed`, or `flexibleFixed[path]` on the flexible instance
        // that lends an occurrence `ACOMP1:ACOMP2`).
        for (id, fixed) in assembly_fixed {
            self.fold_assembly_fixed(&id, fixed);
        }

        // Adopt the run's eager provenance (SOLID last-writer) + entity origin
        // (face/edge first-writer) wholesale (both drive `creating_feature` + the
        // Info tab's `creatingFeature` with no cold re-run), and INVALIDATE the
        // object-info measurement cache + any in-flight query: the geometry changed,
        // so cached measurements are stale and a pending reply is superseded (a
        // re-selection re-queries against the fresh geometry).
        self.provenance = provenance.into_iter().collect();
        self.entity_origin = entity_origin.into_iter().collect();
        self.info_cache.clear();
        self.pending_query.clear();

        // Fold the run's IMPORTED COLOURS into the engine's own metadata store —
        // the seam between the kernel's (thread-local, never persisted by us)
        // name-keyed store and the one the Info window edits and the document
        // saves. NON-overwriting on purpose: an import re-stamps its colour on
        // every replay, and a colour the user changed in the panel must win.
        // A weld bead is the one exception: its colour follows the weld's
        // Weld colour while the saved colour is still the one the weld applied
        // (`weldColor`); a colour the user set differs from it and wins. A
        // component's entity follows its PART's colour the same way
        // (`partColor`): a recoloured part shows through a refresh, and a
        // colour set on the instance in the assembly stays.
        let weld_colors: std::collections::HashMap<String, String> = weld_colors.into_iter().collect();
        let part_colors: std::collections::HashMap<String, String> = part_colors.into_iter().collect();
        for (name, hex) in imported_colors {
            let saved = self.metadata.attribute(&name, "color").map(str::to_string);
            let applied = weld_colors
                .get(&name)
                .map(|applied| ("weldColor", applied))
                .or_else(|| part_colors.get(&name).map(|applied| ("partColor", applied)));
            match applied {
                Some((marker, applied)) => {
                    let saved_applied = self.metadata.attribute(&name, marker).map(str::to_string);
                    if saved.is_none() || saved == saved_applied {
                        self.metadata.set_attribute(&name, "color", &hex);
                        self.metadata.set_attribute(&name, marker, applied);
                    }
                }
                None if saved.is_none() => self.metadata.set_attribute(&name, "color", &hex),
                None => {}
            }
        }

        // Reconcile the scene: move current displays out, reinsert in order.
        let mut kept: std::collections::HashMap<String, crate::scene::SolidDisplay> = self
            .scene
            .drain()
            .into_iter()
            .map(|solid| (solid.name.clone(), solid))
            .collect();
        for (name, handle, maybe) in snapshot {
            match maybe {
                Some(display) => {
                    self.superseded_displays.remove(&name);
                    self.scene.insert_solid(display);
                }
                // "Unchanged": the runner last emitted `handle` for this name.
                // That emit is the scene's display when its reply was applied,
                // and a held superseded display when it was dropped — the
                // handle says which, since handles are monotonic and never
                // recycled within one runner. Neither holding it is a protocol
                // breach (a reply lost between the runner and `pump`), and the
                // app is not the place to crash on one, in any build: the
                // solid is left out of this frame and the report names it.
                None => {
                    let kept_display = kept.remove(&name);
                    let display = match kept_display {
                        Some(display) if display.source_handle == handle => Some(display),
                        _ => self
                            .superseded_displays
                            .remove(&name)
                            .filter(|display| display.source_handle == handle),
                    };
                    match display {
                        Some(display) => self.scene.insert_solid(display),
                        None => {
                            report.display_errors.push(format!(
                                "{name}: the run kept resident handle {handle}, which no reply has displayed"
                            ));
                        }
                    }
                }
            }
        }
        // Topology is kept only for a display whose handle survived the run,
        // and so is the record of what was asked: a surviving handle is in
        // flight, answered or not in the registry, and every other is gone.
        self.scene.prune_exact_solids();
        for name in self.tool_bodies() {
            if let Some(display) = self.scene.solid_mut(&name) {
                display.opacity = Some(0.28);
            }
        }
        let live: std::collections::HashSet<u32> =
            self.scene.solids().iter().map(|solid| solid.source_handle).collect();
        self.topology_asked.retain(|handle| live.contains(handle));

        // Keep every plane frame the run resolved (DATUM/PLANE/SKETCH);
        // `refresh_construction_datums` filters to the D/P producers.
        self.construction_frames = report.frames.clone();
        // Keep every solved sketch profile so `refresh_committed_sketches` can
        // synthesize the committed sketch sheet solids.
        self.sketch_profiles = report.profiles.clone();
        // ...and every path chain, so a sketch whose geometry closes NO region (an
        // open chain — the reported single line) still has something to draw.
        self.sketch_paths = report.paths.clone();
        self.member_cuts = report.member_cuts.clone();
        self.identify_drilled_feet();
        self.member_bends = report.member_bends.clone();
        self.member_bend_faces = std::mem::take(&mut report.member_bend_faces);
        self.weld_records = report.weld_records.clone();
        self.weld_path_limits = report.weld_path_limits.clone();
        self.groove_fills = if report.feature_errors.is_empty() && report.unresolved.is_empty() {
            report.groove_fills.clone()
        } else { Vec::new() };
        self.double_groove_fills = if report.feature_errors.is_empty() && report.unresolved.is_empty() {
            report.double_groove_fills.clone()
        } else { Vec::new() };
        self.circumferential_grooves = if report.feature_errors.is_empty() && report.unresolved.is_empty() {
            std::mem::take(&mut report.circumferential_grooves)
        } else { Vec::new() };
        self.fillet_runs = if report.feature_errors.is_empty() && report.unresolved.is_empty() {
            report.fillet_runs.clone()
        } else { Vec::new() };
        self.tack_runs = if report.feature_errors.is_empty() && report.unresolved.is_empty() {
            std::mem::take(&mut report.tack_runs)
        } else { Vec::new() };
        self.fillet_joints = if report.feature_errors.is_empty() && report.unresolved.is_empty() {
            report.fillet_joints.clone()
        } else { Vec::new() };
        // A wire whose set length holds a spline lies on the SOLVED shape the
        // harness tail published (`WireHarness:{spline}:Wire`): the spline draws
        // that, so moving an end visibly re-solves the route, bundles or not.
        let held: Vec<(String, Vec<brep_kernel::NurbsCurve>)> = self
            .sketch_paths
            .iter()
            .filter_map(|(name, chain)| {
                brep_kernel::held_path_segment(name).map(|segment| (segment.to_string(), chain.clone()))
            })
            .collect();
        for (segment, chain) in held {
            let edge = format!("{segment}:SplineEdge");
            for (name, curves) in self.sketch_paths.iter_mut() {
                if *name == edge {
                    *curves = chain.clone();
                }
            }
        }
        // ...and every published point, so a sketch holding ONLY points (a
        // hole-placement sketch) still has something to draw.
        self.sketch_points = report.points.clone();
        // Keep every axis line the run published so the angle gizmo can resolve a
        // revolve `axis` reference to a world line without re-running.
        self.sketch_axes = report.axes.clone();
        // ...and every face sketch's chart, for the editor.
        self.sketch_face_charts = report.face_charts.clone();
        // ...and the wire-harness routing report, for the harness panel.
        self.wire_harness_report = report.wire_harness.clone();
        // ...and the ports tail's report, for the Qualify panel: the tail is not
        // a feature, so nothing else carries what it refused or could not resolve.
        self.ports_report = report.ports.clone();
        // ...and the PMI report (every view's resolved annotations).
        self.pmi_report = report.pmi.clone();
        // ...and who owns each body, for Group by feature.
        self.feature_live_outputs = report.feature_live_outputs.clone();
        self.fold_plugin_annotation_data();
        // Fold the per-feature timing / output-name pairs into id-keyed maps so the
        // history-tree UI can look them up by feature id.
        let timings: serde_json::Map<String, serde_json::Value> = report
            .feature_timings
            .iter()
            .map(|(id, ms)| (id.clone(), serde_json::json!(ms)))
            .collect();
        let outputs: serde_json::Map<String, serde_json::Value> = report
            .feature_outputs
            .iter()
            .map(|(id, names)| (id.clone(), serde_json::json!(names)))
            .collect();
        let live_outputs: serde_json::Map<String, serde_json::Value> = report
            .feature_live_outputs
            .iter()
            .map(|(id, names)| (id.clone(), serde_json::json!(names)))
            .collect();
        let report_json = with_suppressed(with_auto_targets(with_approximations(
            with_refusals(
                serde_json::json!({
                    "featureErrors": report.feature_errors,
                    "featureNotes": report.feature_notes,
                    "featureFulfilment": fulfilment_map(&report),
                    "unresolved": report.unresolved,
                    "displayErrors": report.display_errors,
                    "featureTimings": timings,
                    "featureOutputs": outputs,
                    "featureLiveOutputs": live_outputs,
                }),
                &report,
            ),
            &report,
        ), &report), &report)
        .to_string();
        self.track_broken_sketch_links(&report.unresolved);
        self.finish_apply(report_json);
    }

    /// Track the BROKEN sketch links: every linked edge (a sketch's
    /// `externalRefs` entry) this run could not resolve where the sketch runs —
    /// the kernel's own `unresolved` word, per feature, so an edge a LATER
    /// feature consumed (gone from the final scene, present where the sketch
    /// runs) is never mistaken for a lost one.
    ///
    /// Nothing in the document changes (owner 2026-12-09, slice 2): the link
    /// keeps its geometry where it was, held, still a protected reference, and
    /// its `projectedEdges` entry, so undoing the deletion that lost the edge,
    /// or bringing the edge back any other way, heals it with no write. The
    /// editor shows it as broken in References with Relink and Release. A link
    /// that BECOMES broken gets one warning naming the edge and the sketch; one
    /// that stays broken run after run is not repeated.
    ///
    /// A run that did not reach a sketch (rolled back to before it, as entering
    /// and editing a sketch do) says nothing about its links: they keep what the
    /// last run that ran it said. Skipped entirely while a sketch is being edited.
    pub(super) fn track_broken_sketch_links(&mut self, unresolved: &[String]) {
        if self.sketch_edit.is_some() {
            return;
        }
        let mut broken: std::collections::BTreeMap<String, Vec<String>> = std::collections::BTreeMap::new();
        let ran_to = self.history.rollback();
        for index in 0..self.history.len() {
            if !self.history.feature_type(index).is_some_and(|t| matches!(t.as_str(), "S" | "SKETCH")) {
                continue;
            }
            let Some(id) = self.history.feature_id(index).filter(|id| !id.is_empty()) else {
                continue;
            };
            // A sketch past the rolled-to step did not run: it keeps what the
            // last run that ran it said (entering a sketch runs to the step
            // before it).
            if index > ran_to {
                if let Some(names) = self.broken_sketch_links.get(&id) {
                    broken.insert(id, names.clone());
                }
                continue;
            }
            let Some(persistent) = self.history.feature_persistent_data(index) else {
                continue;
            };
            let refs: Vec<crate::sketch::ExternalRef> = persistent
                .get("externalRefs")
                .and_then(|v| serde_json::from_value(v.clone()).ok())
                .unwrap_or_default();
            // `"{id}: {name}"`, possibly with the kernel's rename hint appended.
            let lost: Vec<String> = refs
                .iter()
                .map(|r| r.edge_name.clone())
                .filter(|name| {
                    let line = format!("{id}: {name}");
                    unresolved
                        .iter()
                        .any(|u| *u == line || u.starts_with(&format!("{line} (renamed:")))
                })
                .collect();
            if !lost.is_empty() {
                broken.insert(id, lost);
            }
        }
        let fresh: Vec<(String, String)> = broken
            .iter()
            .flat_map(|(id, names)| names.iter().map(move |name| (id.clone(), name.clone())))
            .filter(|(id, name)| !self.broken_sketch_links.get(id).is_some_and(|b| b.contains(name)))
            .collect();
        for (id, name) in fresh {
            self.push_notice_as(
                super::NoticeSeverity::Warning,
                format!(
                    "Sketch {id}: the linked edge {name} no longer exists. Its geometry stays where it was; edit the sketch and use Relink or Release in References."
                ),
            );
        }
        self.broken_sketch_links = broken;
    }

    /// The linked edges of sketch `id` that the last full run found BROKEN (see
    /// `Self::track_broken_sketch_links`).
    pub fn broken_sketch_links(&self, id: &str) -> &[String] {
        self.broken_sketch_links.get(id).map_or(&[], Vec::as_slice)
    }

    /// The shared post-apply TAIL: mark dirty, store the report JSON, re-sync an
    /// armed gizmo, and rebuild the persistent committed-sketch + construction-datum
    /// overlays. Called after a real run's [`apply_run_output`](Self::apply_run_output)
    /// AND from [`rerun_history`](Self::rerun_history)'s parse-error branch, so both
    /// paths run the identical continuation. Callers read the result via
    /// [`Self::history_report`](Self::history_report_json).
    fn finish_apply(&mut self, report_json: String) {
        self.dirty = true;
        self.history_report = report_json;
        // Keep an armed gizmo glued to its feature as the model rebuilds. During a
        // transform drag the re-sync is driven by `transform_drag_to` itself (which
        // resolves the delta against the frozen grab frame first, then syncs), so
        // skip it here to avoid a redundant double-feed per drag frame. Transform
        // mode re-feeds the widget frame; dimension mode re-projects the annotation
        // leaders onto the rebuilt (param-changed) geometry.
        if self.transform_gizmo.drag.is_none() {
            match self.transform_gizmo.mode {
                GizmoMode::Transform => self.sync_transform_gizmo(),
                GizmoMode::Dimension => self.refresh_feature_dimension_overlay(),
                GizmoMode::None => {}
            }
        }
        // Rebuild the persistent committed-sketch overlays against the reconciled
        // scene (also covers `set_history_json`, which returns this call's result).
        self.refresh_committed_sketches();
        // Rebuild the persistent construction datum/plane overlays from the frames
        // the run just surfaced (D/P features only; sketches render as curves).
        self.refresh_construction_datums();
        // Rebuild the BOARD's 3D bodies from the `pcb` block, for the same reason
        // the sketch sheets are rebuilt here: the reconcile above kept only the
        // run's own outputs. A document with no `pcb` block returns immediately
        // inside.
        self.refresh_board_geometry();
        // Assembly documents: adopt the component projection and the solved
        // constraint state the runner shipped, and fold that state back into the
        // document (the pose-authority contract — see `assembly_ops`).
        // Componentless documents return immediately inside.
        self.adopt_assembly_sync();
        // Component selection needs the new member projection above, not the
        // previous run's assembly. This also completes a deferred Move Copy.
        // Keep an armed COMPONENT Move gizmo glued to its (possibly re-solved)
        // component: re-anchor at the fresh member bbox. Never during its own
        // drag — the drag feed owns the widget frame (free-move live-follow).
        if self.component_move.drag.is_none() {
            self.component_move_sync();
        }
        // Rebuild the assembly-constraint viewport overlays from the rows the
        // same reply carried (an inert no-op — empty group — for a document with
        // no assembly state). ORDER MATTERS: the overlay read must follow the
        // adopt.
        self.refresh_constraint_overlay();
        // PMI: re-pose the active view's exploded solids on the fresh displays
        // and re-bake its annotation overlay from the run's report.
        self.pmi_after_apply();
        // A motion study being played or scrubbed: its frame back on the
        // fresh displays (or a re-bake if the document moved).
        self.simulation_after_apply();
        // Re-derive every display colour from the metadata store, LAST — after
        // the sketch sheets, the datum overlays and the assembly sync have all
        // settled the scene, so no display inserted above is missed. This is why
        // a model colour now survives a feature edit: the freshly tessellated
        // display arrives colourless and is re-coloured from the store, instead
        // of the colour living only on the display that was just thrown away.
        // A no-op when nothing changed, which is the common case.
        self.sync_colors_from_metadata();
    }

    /// Load a whole history document (a saved part file parses as one); the
    /// engine now OWNS this recipe. Rolls to the last feature and builds it.
    ///
    /// The document's top-level `metadata` field (the Properties-panel
    /// name-keyed store) is lifted out into [`Self::metadata`] before the feature
    /// list is handed to the kernel — loading a part REPLACES the store wholesale
    /// (a document with no `metadata` clears it), mirroring the previous metadata
    /// manager's load semantics. Round-trips with [`Self::history_request_json`].
    ///
    /// The top-level `workbench` field (the ACTIVE-WORKBENCH id the save embedded
    /// — see [`Self::history_request_json`]) is lifted off the kernel recipe the
    /// same way and applied through [`Self::apply_settings_json`] — the SAME seam
    /// the toolbar's workbench dropdown writes through — so the palette / context
    /// offers / workbench buttons react to a restored workbench exactly as they
    /// do to a manual switch (settings generation bump included). Tolerances:
    ///
    /// * a legacy document WITHOUT the field (or with a non-string value) leaves
    ///   the current workbench untouched — opening an old file never yanks the
    ///   user out of their workbench;
    /// * an unknown/stale id is stored RAW (never an error): the settings layer
    ///   deliberately doesn't validate ids, and every consumer resolves through
    ///   the app-side registry's `resolve()`, which falls back to the default
    ///   workbench — so a file saved by a build with a workbench this build
    ///   doesn't know still opens cleanly;
    /// * the restored id is deliberately NOT persisted to the settings blob —
    ///   that blob stays the user's boot preference; a document's workbench is
    ///   session-scoped (the next explicit dropdown change persists as usual).
    pub fn set_history_json(&mut self, request_json: &str) -> Result<String, String> {
        // A locked history (a PLM revision this user may not change) is not
        // replaced either: a fresh `History` would arrive unlocked, which is the
        // one door `History::lock` cannot hold by itself. Opening another
        // document is a new engine, and a reload after checkout unlocks first.
        if let Some(reason) = self.history.locked() {
            return Err(format!("this document is read-only: {reason}"));
        }
        // A document that is not opened leaves the open one as it is: asked
        // before anything of it is dropped.
        let mut document: serde_json::Value = serde_json::from_str(request_json)
            .map_err(|error| format!("history parse: {error}"))?;
        crate::history::no_feature_list(&document)?;
        // A new document: its toolpaths are not this one's.
        self.cam.clear();
        // A document switch is a wholesale model replacement: drop the incremental
        // cache so the new model starts from a clean slate (no cross-document
        // staleness, no unbounded cache growth across many opens). The roll/edit
        // hot path (`rerun_history`) deliberately KEEPS the cache for instant
        // rollback; this is the ONE place the full clear belongs.
        brep_kernel::clear_history_cache();
        // Reset the delta runner's baseline in lockstep with the cache clear so the
        // new document is a FULL rebuild (no reuse against the prior model's names).
        self.runner.reset();
        // A reset drops any answer still on its way.
        self.session_requested = None;
        self.superseded_displays.clear();
        self.pending_mesh_imports.clear();
        self.mesh_preview_results.clear();
        self.pending_topology.clear();
        self.topology_asked.clear();
        self.scene.clear_exact_solids();
        // A probed-but-unconsumed STEP assembly belongs to the document being
        // replaced: importing it into the NEW one would land a file the user never
        // chose here (and hold its solids resident until they did). A probe
        // still running is likewise the old document's: its answer is dropped.
        self.pending_step_assembly = None;
        self.chosen_ball_holds.clear();
        self.pending_step_probes.clear();
        self.step_probe_results.clear();
        self.pending_scad_import = None;
        self.scad_import_result = None;
        // Everything the previous document's run shipped belongs to THAT
        // document: the assembly tail, the component projection, its consumed
        // names, and the main-side session's generation stamp. The new
        // document's first reply replaces them; until it lands, nothing must
        // read the old one's.
        self.assembly_sync = None;
        self.assembly_components.clear();
        self.assembly_session_generation = None;
        self.consumed_names.clear();
        // The open sheet, the open sheet form and the projection cache all
        // name objects of the document being replaced.
        self.forget_sheets();
        // A motion study being played or scrubbed names that document's
        // studies and solids: its bake and posed displays go with it.
        self.simulation_forget_playback();
        // A preview belongs to the document being replaced.
        self.expression_preview = None;
        // What this version cannot read stays as it is stored: it is out of
        // the document while the updates below run, `null` in its place.
        let aside = brep_kernel::Aside::take(&mut document, &crate::unreadable::reads);
        // A document saved before its features named their faces the way they
        // do now has every stored name brought over first (the metadata keys
        // too, so this runs before they are lifted off). Part of the loaded
        // baseline, like the loop-id stamp below: no undo step, not dirty.
        // What it may not decide for the user is said below.
        let mut kept_names = brep_kernel::update_face_names_beside(&mut document, &aside).kept;
        let thumbnail = document.as_object_mut().and_then(|o| o.remove("thumbnail"));
        self.thumbnail_cache.replace(None);
        // Pull `metadata` out of the document so the engine holds the single copy
        // (kept off the History recipe the kernel executes). One that cannot be
        // read stays there, as every block of the kind does.
        let metadata_value = document
            .as_object_mut()
            .filter(|object| object.get("metadata").is_some_and(|value| !value.is_null()))
            .and_then(|object| object.remove("metadata"));
        self.metadata.load_json(metadata_value.as_ref());
        // Lift the saved active-workbench id off the kernel recipe (`metadata`'s
        // sibling — the kernel would ignore the extra field, but the engine owns
        // it) and apply it through the shared settings seam; see the doc comment
        // for the legacy/unknown-id tolerances. Applied BEFORE the rebuild below
        // so anything reading the settings post-run already sees the restored id.
        if let Some(workbench_id) = document
            .as_object_mut()
            .and_then(|object| object.remove("workbench"))
            .as_ref()
            .and_then(serde_json::Value::as_str)
        {
            let _ = self.apply_settings_json(
                &serde_json::json!({ "workbench": workbench_id }).to_string(),
            );
        }
        // Stamp each sketch's per-loop ids onto its geometries before the model
        // is built. Deriving already yields the right ids, so this renames
        // nothing — it PERSISTS them, which is what lets a loop keep its identity
        // when the edge the id came from is deleted. Doing it here (rather than
        // only on sketch commit) covers every document, including one built by a
        // script that never enters sketch mode. See the kernel's
        // `features/sketch/loop_ids`.
        stamp_sketch_loop_ids(&mut document);
        // Expressions are kept one statement per line: a document whose sheet
        // was written on one line opens (and so next saves) split, the same
        // normalisation the editor and the automation setter apply. It is part
        // of the loaded baseline, so it adds no undo step and does not mark the
        // document dirty.
        if let Some(serde_json::Value::String(source)) = document.get_mut("expressions") {
            *source = brep_kernel::format_expressions(source);
        }
        // Mass / Material / Density are PART attributes: an older document
        // that stored them on occurrences has them lifted onto the part here,
        // before the library is installed, and the move is reported once.
        let migration_notices =
            super::part_mass::migrate_occurrence_part_attributes(&mut document);
        // A constraint's `open` flag is interface state (its dialog is up), not
        // part of the model: a document opens with every constraint closed, so
        // the Constraints tab shows the tree. Older files carry the flag, some on
        // every row (constraints added by a script were each minted open).
        strip_constraint_open_flags(&mut document);
        // What followed each feature is written down once, so that nothing
        // added after it changes its body. Part of the loaded baseline too,
        // and after every step that changes a feature's inputs. Not beside a
        // block that is held: its document stays as it is, without the number.
        let doubtful = if aside.holds_of("") { Vec::new() } else { brep_kernel::hold_later(&mut document).doubtful };
        aside.put_back(&mut document, super::document_signature);
        // SEED this thread's kernel parts library from the document's block.
        // The per-run request no longer carries the block (see
        // `History::parts_library`), so this explicit install is the ONE door
        // that seeds a loaded document — it is what `parts_library_json()`
        // (SAVE), the mutation-path session re-run and the export lanes all
        // resolve ACOMPs against, and it bumps the revision so the next run
        // hands the fresh library to the background runner. A run that heals or
        // GCs it ships the result back (`apply_run_output`).
        let library = document
            .get("partsLibrary")
            .and_then(|block| serde_json::from_value(block.clone()).ok())
            .unwrap_or_default();
        brep_kernel::install_parts_library(&library);
        self.history = History::from_request_json(&document.to_string())?;
        self.document_thumbnail.replace(thumbnail.map(|image| (self.history.edit_serial(), image)));
        for notice in migration_notices {
            self.push_notice(notice);
        }
        if !doubtful.is_empty() {
            self.push_notice_as(super::NoticeSeverity::Warning, format!(
                "This document was changed by an older version of the app; check fillets, chamfers and colours on these: {}",
                doubtful.join(", ")
            ));
        }
        // Said until the document is saved: a saved one is not brought over
        // again. Few enough lines that none pushes another out.
        const KEPT_LINES: usize = 6;
        if kept_names.len() > KEPT_LINES {
            let more = kept_names.len() - (KEPT_LINES - 1);
            kept_names.truncate(KEPT_LINES - 1);
            kept_names.push(format!("{more} more features or notes hold an old pick that could not be brought over"));
        }
        for line in kept_names {
            self.push_notice_as(super::NoticeSeverity::Warning, line);
        }
        let unreadable = self.history.unreadable_sentences();
        if !unreadable.is_empty() {
            self.push_notice(unreadable.join(" "));
        }
        // The document's first run on a background runner shows each part
        // another kernel build made from its stored snapshot, at once, and the
        // pump rebuilds those parts in a second run (an inline runner rebuilds
        // in this run: it would block the same thread either way).
        self.defer_stale_next = !self.runner.session_replay_on_main();
        self.stale_parts.clear();
        self.stale_parts_shown = None;
        Ok(self.rerun_history())
    }

    /// The whole history request document (persistence / debugging), with the
    /// engine-owned extras folded back in on top of the kernel recipe so
    /// save→open round-trips them:
    ///
    /// * `metadata` — the Properties-panel store, written only when non-empty so
    ///   an un-annotated model persists as before;
    /// * `workbench` — the CURRENT active-workbench id
    ///   (`self.settings.workbench`), ALWAYS written so a saved part reopens in
    ///   the workbench it was saved from (restored by
    ///   [`Self::set_history_json`]). Always-embed keeps the invariant simple:
    ///   the serialized field tracks the LIVE setting, never a stale stored copy
    ///   — the load lifts it off the kernel recipe entirely, so this is the ONE
    ///   place it is (re)written. Note the deliberate consequence: switching
    ///   workbench changes this document, so the file panel's dirty flag flips —
    ///   consistent with the `metadata` precedent, and semantically true now
    ///   that the workbench is part of the saved file.
    /// The parts the last run showed from a snapshot another kernel build
    /// made, which the run in flight is rebuilding (empty when none): what the
    /// busy line names while a document's parts are refreshed after an update.
    pub fn stale_parts_rebuilding(&self) -> &[String] {
        &self.stale_parts
    }

    pub fn history_request_json(&self) -> String {
        self.history_request_value().to_string()
    }

    /// [`Self::history_request_json`] as a value, for a caller that edits the
    /// document (Update components): nothing is printed or parsed.
    pub fn history_request_value(&self) -> serde_json::Value {
        let mut document = self.history.request_value();
        if let Some(object) = document.as_object_mut() {
            // One that cannot be read stayed in the document.
            if !self.metadata.is_empty() && self.history.block_readable(crate::unreadable::METADATA).is_ok() {
                object.insert("metadata".into(), self.metadata.to_json());
            }
            object.insert("thumbnail".into(), self.model_thumbnail());
            object.insert(
                "workbench".into(),
                serde_json::Value::String(self.settings.workbench.clone()),
            );
        }
        // Which constraint's dialog is open is the session's, never the file's.
        let aside = brep_kernel::Aside::take_known(&mut document, self.history.unreadable());
        strip_constraint_open_flags(&mut document);
        aside.put_back(&mut document, super::document_signature);
        document
    }

    /// Cache the small portable PNG by scene content, not by camera position.
    /// The picture is the DOCUMENT's, so it is rendered only while the scene is
    /// the document's model as built. A run the scene has not caught up with
    /// (an edit whose rebuild is still to come) gets an explicitly pending,
    /// empty image rather than a picture of the previous geometry; plugin work
    /// in flight is not that, since a candidate keeps its own scene until it
    /// commits. A transient presentation — an expression preview (a family
    /// member shown in the document's place) or an illustration — gets the
    /// document's own last picture (the one it was opened with, or the one its
    /// last save rendered) rather than what is on screen. A just-opened file
    /// keeps its embedded image while its unchanged recipe is being rebuilt.
    /// The document's picture is keyed by the history's edit serial, which
    /// moves on user edits, undo and redo only (a run's write-back ticks the
    /// revision). The same built model renders the same bytes every time.
    fn model_thumbnail(&self) -> serde_json::Value {
        let pending = self.run_generation != self.applied_generation();
        let transient = self.expression_preview.is_some() || self.illustration_snapshot.is_some();
        let mut key = vec![self.history.revision(), self.applied_generation(),
            self.scene.visibility_revision(), self.settings_generation, pending as u64, transient as u64];
        key.extend(self.scene.solids().iter().map(|s| s.revision));
        if let Some((old, image)) = self.thumbnail_cache.borrow().as_ref() {
            if *old == key { return image.clone(); }
        }
        let image = if pending || transient {
            self.document_thumbnail.borrow().as_ref().filter(|(serial, _)| *serial == self.history.edit_serial())
                .map(|(_, image)| image.clone())
                .unwrap_or_else(|| crate::thumbnail::empty_embedded("pending"))
        } else {
            let capture = crate::thumbnail::capture(&self.scene);
            let image = match crate::thumbnail::render_png(&capture, crate::thumbnail::SIZE) {
                Some(png) => crate::thumbnail::embedded_png(&png, crate::thumbnail::SIZE, "ready"),
                None => crate::thumbnail::empty_embedded("empty"),
            };
            self.document_thumbnail.replace(Some((self.history.edit_serial(), image.clone())));
            image
        };
        self.thumbnail_cache.replace(Some((key, image.clone())));
        image
    }

    /// The tree listing `{ step, features:[{index,type,id}] }` for the UI panel.
    pub fn history_listing_json(&self) -> String {
        self.history.listing_json()
    }

    /// The last build report JSON.
    pub fn history_report_json(&self) -> String {
        self.history_report.clone()
    }

    pub fn history_len(&self) -> usize {
        self.history.len()
    }

    /// The rolled-to (selected) feature index.
    pub fn history_rollback(&self) -> usize {
        self.history.rollback()
    }

    /// A monotonic counter of mutation opportunities on the history document —
    /// the cache key for anything derived from it. See [`crate::history::History::revision`].
    pub fn history_revision(&self) -> u64 {
        self.history.revision()
    }

    pub fn feature_type_at(&self, index: usize) -> Option<String> {
        self.history.feature_type(index)
    }

    pub fn feature_id_at(&self, index: usize) -> Option<String> {
        self.history.feature_id(index)
    }

    /// The `inputParams` document of feature `index` (`"null"` if none) — the
    /// dialog's editing-buffer source.
    pub fn feature_params_json(&self, index: usize) -> String {
        self.history
            .feature_params(index)
            .map(|v| v.to_string())
            .unwrap_or_else(|| "null".to_string())
    }

    /// Mint the id for a NEW feature: `{base}{N}` where `base` is the feature's
    /// shortName ([`crate::features::feature_short_name`]) and `N` is the part
    /// history's persistent GLOBAL counter (monotonic, never reused, round-trips
    /// save/load — see [`History::next_feature_id`]). `&mut` because the counter
    /// advances; if the caller's `add_feature` then fails the number is simply
    /// skipped (monotonic-with-gaps is the contract, not an error).
    pub fn next_feature_id(&mut self, base: &str) -> String {
        self.history.next_feature_id(base)
    }

    /// Adopt an edited document as one undo step and rebuild through the normal
    /// runner, preserving the tab's scene settings and history stack.
    ///
    /// Callers edit what [`Self::history_request_json`] gave them, which carries
    /// the session's `workbench` and `thumbnail`. Those are lifted off, as a load
    /// lifts them ([`Self::set_history_json`]): a copy kept inside the history
    /// goes stale at the next workbench switch or render and reads as an unsaved
    /// change of the document (and a stamped thumbnail made a freshly refreshed
    /// tab read dirty, which hid a reload that threw the refresh away).
    pub fn edit_document_json(&mut self, document: &str) -> Result<String, String> {
        let value: serde_json::Value = serde_json::from_str(document).map_err(|e| e.to_string())?;
        self.edit_document(value)
    }

    /// [`Self::edit_document_json`] for a caller that holds the document as a
    /// value: nothing is printed or parsed again (at 500 parts the library's
    /// text round trips were most of an Update Components commit).
    pub fn edit_document(&mut self, value: serde_json::Value) -> Result<String, String> {
        self.edit_document_at(value, false)
    }

    /// Commit a staged insertion and run through the new last feature. The
    /// previous rollback position stays in the undo snapshot.
    pub fn edit_document_through_end(&mut self, value: serde_json::Value) -> Result<String, String> {
        self.edit_document_at(value, true)
    }

    fn edit_document_at(&mut self, mut value: serde_json::Value, through_end: bool) -> Result<String, String> {
        use serde::Deserialize;
        // A library that cannot be read is carried through as it is, and has
        // nothing for the store.
        let library = value.get("partsLibrary").filter(|block| block.is_object()).map(brep_kernel::PartsLibraryMap::deserialize)
            .transpose().map_err(|e| format!("parts library: {e}"))?;
        if let Some(object) = value.as_object_mut() {
            object.remove("workbench");
            object.remove("thumbnail");
        }
        // Instructions taking a new state of their assembly re-target in the
        // same undo step (refused while one waits for approval).
        let retargeted = self.is_instructions() && self.instructions_fold_retarget(&mut value)?;
        self.history.adopt_document_value_checkpointed(value)?;
        if through_end {
            self.history.set_rollback(self.history.len().saturating_sub(1));
        }
        if retargeted {
            self.instructions_views_pending = true;
        }
        // The runner's library channel reads the resident store. Updating only
        // History left it serving the old snapshot after Update Components.
        if let Some(library) = library {
            brep_kernel::install_parts_library(&library);
        }
        Ok(self.rerun_history())
    }

    /// Publish derived changes folded into the current user edit, without adding
    /// another undo step (for example PCB placement and its assembly pose).
    pub fn rebuild_current_history(&mut self) -> String {
        self.rerun_history()
    }

    /// Roll the model to feature `index`: re-run `features[0..=index]`.
    pub fn roll_to(&mut self, index: usize) -> String {
        self.history.set_rollback(index);
        self.rerun_history()
    }

    /// Replace feature `id`'s input params and re-run at the current rollback →
    /// the viewport updates live.
    pub fn update_feature_params(
        &mut self,
        id: &str,
        input_params_json: &str,
    ) -> Result<String, String> {
        let mut params: serde_json::Value = serde_json::from_str(input_params_json)
            .map_err(|e| format!("feature params parse: {e}"))?;
        let index = self
            .history
            .index_of(id)
            .ok_or_else(|| format!("no feature with id '{id}'"))?;
        brep_kernel::feature_pipeline::validate_literal_feature_params(&self.feature_type_at(index).unwrap_or_default(), &params)?;
        self.stamp_face_transform_pivot(index, &mut params);
        self.stamp_tube_whole_sketch(index, &mut params, false);
        let face_map = self.sketch_face_map_edit(index, &params);
        self.history.set_feature_params(index, params);
        if let Some(face_map) = face_map {
            // Same coalesce key as the param write: one undo step for both.
            self.history.set_feature_persistent_field_coalesced(index, "faceMap", face_map, Some(&format!("param:{index}")));
        }
        Ok(self.rerun_history())
    }

    /// Owner 2026-12-07: a sketch placed DIRECTLY on a curved face is drawn on
    /// the face's unrolled chart (or refused when the face cannot be unrolled);
    /// a sketch tangent to a curved face needs a Plane placed tangent to it.
    /// The kernel dispatches on `persistentData.faceMap` alone, so the mark is
    /// written here, when a sketch's `sketchPlane` is SET: `{"mode":
    /// "unrolled"}` for a non-planar display face, cleared (`null`) for a
    /// planar face or a datum. A sketch whose plane is not being changed is
    /// never touched, so a saved document keeps its bytes and an older sketch
    /// on a cylinder keeps its tangent plane.
    fn sketch_face_map_for(&self, plane: Option<&serde_json::Value>, current: Option<&serde_json::Value>) -> Option<serde_json::Value> {
        let name = brep_kernel::reference_names(plane).into_iter().next();
        let curved = name.as_deref().is_some_and(|name| {
            self.scene.solids().iter().any(|solid| solid.faces.iter().any(|face| face.name == name))
                && !self.scene.face_is_planar(name)
        });
        let marked = current.is_some_and(serde_json::Value::is_object);
        match (curved, marked) {
            (true, false) => Some(serde_json::json!({ "mode": "unrolled" })),
            (false, true) => Some(serde_json::Value::Null),
            _ => None,
        }
    }

    /// [`Self::sketch_face_map_for`] for an edit of the feature at `index`:
    /// only when it is a sketch and the edit changes its `sketchPlane`.
    pub(super) fn sketch_face_map_edit(&self, index: usize, params: &serde_json::Value) -> Option<serde_json::Value> {
        self.sketch_face_map_edit_in(&self.history, index, params)
    }

    /// [`Self::sketch_face_map_edit`] against `history`, which may be a staged
    /// copy (a plugin's document commands run on one).
    pub(super) fn sketch_face_map_edit_in(&self, history: &crate::history::History, index: usize, params: &serde_json::Value) -> Option<serde_json::Value> {
        if history.feature_type(index).as_deref() != Some("S") {
            return None;
        }
        let previous = history.feature_params(index);
        let plane = params.get("sketchPlane");
        if previous.as_ref().and_then(|p| p.get("sketchPlane")) == plane {
            return None;
        }
        let persistent = history.feature_persistent_data(index);
        self.sketch_face_map_for(plane, persistent.as_ref().and_then(|p| p.get("faceMap")))
    }

    /// Screen a feature coming IN (automation, plugins, generators) for the
    /// retired 3D point flag `fixed: true` ([`brep_kernel::ground_incoming_fixed_flags`]):
    /// a ground on an unconstrained point, else dropped with a warning notice.
    pub(super) fn screen_incoming_fixed_flags(&mut self, feature: &mut serde_json::Value) {
        let ty = feature.get("type").and_then(serde_json::Value::as_str).unwrap_or("").to_string();
        let id = feature.pointer("/inputParams/id").and_then(serde_json::Value::as_str).unwrap_or("").to_string();
        let key = if ty == brep_kernel::SKETCH3D_FEATURE_TYPE { "sketch3d" } else { "sketch" };
        let Some(value) = feature.get_mut("persistentData").and_then(|p| p.get_mut(key)) else { return };
        self.screen_incoming_persistent(&id, &ty, key, value);
    }

    /// The same screen for one `persistentData` key arriving on its own (the
    /// automation `feature_set_persistent`): a 3D sketch's `sketch3d`
    /// ([`brep_kernel::ground_incoming_fixed_flags`]) or a planar sketch's
    /// `sketch` ([`brep_kernel::ground_incoming_sketch_fixed_flags`]).
    pub fn screen_incoming_persistent(&mut self, id: &str, feature_type: &str, key: &str, value: &mut serde_json::Value) {
        let notices = match (feature_type, key) {
            (t, "sketch3d") if t == brep_kernel::SKETCH3D_FEATURE_TYPE => brep_kernel::ground_incoming_fixed_flags(value),
            ("S", "sketch") => brep_kernel::ground_incoming_sketch_fixed_flags(value),
            _ => return,
        };
        for notice in notices {
            self.push_notice_as(super::NoticeSeverity::Warning, format!("{id}: {notice}"));
        }
    }

    /// [`Self::sketch_face_map_for`] for a sketch being appended.
    pub(super) fn stamp_new_sketch_face_map(&self, feature: &mut serde_json::Value) {
        if feature.get("type").and_then(serde_json::Value::as_str) != Some("S") {
            return;
        }
        let plane = feature.get("inputParams").and_then(|p| p.get("sketchPlane")).cloned();
        let current = feature.get("persistentData").and_then(|p| p.get("faceMap")).cloned();
        if let Some(face_map) = self.sketch_face_map_for(plane.as_ref(), current.as_ref()) {
            if !feature.get("persistentData").is_some_and(serde_json::Value::is_object) {
                feature["persistentData"] = serde_json::json!({});
            }
            feature["persistentData"]["faceMap"] = face_map;
        }
    }

    /// The pattern instance `name` (a copy solid, or a face/edge of one)
    /// belongs to: `(pattern feature id, instance number)`. For a part Pattern
    /// the numbers are the kernel's copy suffixes (`PAT1_3` is instance 3; the
    /// source is 1); for a Pattern Component, the instance component's own
    /// number (`APAT1.ACOMP3.i3:Part`, or the bare component id).
    pub fn pattern_instance_of(&self, name: &str) -> Option<(String, i64)> {
        let component = name.split(':').next().unwrap_or(name);
        if let Some((pattern, _seed, n)) = brep_kernel::pattern_component_instance(component) {
            return Some((pattern, n));
        }
        let (id, ty) = self.creating_feature(name)?;
        if ty != "PATTERN" {
            return None;
        }
        let tag = format!("{id}_");
        let number = name
            .strip_prefix(&tag)
            .or_else(|| name.rsplit_once(&format!("::{tag}")).map(|(_, rest)| rest))?;
        let digits: String = number.chars().take_while(char::is_ascii_digit).collect();
        digits.parse().ok().map(|n| (id, n))
    }

    /// The Pattern feature `id`'s suppressed instance numbers.
    pub fn pattern_suppressed(&self, id: &str) -> Vec<i64> {
        let params = self.history.index_of(id).and_then(|index| self.history.feature_params(index));
        brep_kernel::pattern_parse_suppressed(params.as_ref().and_then(|p| p.get("suppressed")))
    }

    /// Suppress (or unsuppress) instance `number` of the Pattern feature `id`:
    /// one parameter edit, one undo step. `None` for `number` with
    /// `suppressed == false` unsuppresses every instance.
    pub fn pattern_set_suppressed(&mut self, id: &str, number: Option<i64>, suppressed: bool) -> Result<(), String> {
        let index = self.history.index_of(id).ok_or_else(|| format!("no feature with id '{id}'"))?;
        if number == Some(1) && suppressed {
            return Err(format!(
                "instance 1 of {id} is its source (for a Pattern Component, the seed): hide or suppress the source instead"
            ));
        }
        let mut list = self.pattern_suppressed(id);
        match (number, suppressed) {
            (Some(n), true) if !list.contains(&n) => list.push(n),
            (Some(n), false) => list.retain(|&m| m != n),
            (None, false) => list.clear(),
            _ => return Ok(()),
        }
        list.sort_unstable();
        let mut params = self.history.feature_params(index).unwrap_or_else(|| serde_json::json!({}));
        let text = list.iter().map(i64::to_string).collect::<Vec<_>>().join(", ");
        params["suppressed"] = serde_json::Value::String(text);
        self.update_feature_params(id, &params.to_string()).map(|_| ())
    }

    /// Replace the `inputParams` of MANY features as ONE model edit — the
    /// [`Self::update_feature_params`] batch sibling ([`Self::add_features`] is
    /// the append-only one). ONE undo checkpoint and ONE history re-run for the
    /// whole set.
    ///
    /// The lane that needs it: a PACKED BOM row rolls up every occurrence whose
    /// occurrence data matches, so editing one of its cells writes the same key
    /// into N ACOMP features. Looping `update_feature_params` would cost N
    /// re-runs and — worse — N undo entries, so taking back one visible edit
    /// would need N presses of undo.
    ///
    /// Unknown ids are reported (the whole batch is refused before anything is
    /// written, so a typo can never half-apply); an empty batch is a no-op that
    /// neither checkpoints nor runs.
    pub fn update_many_feature_params(
        &mut self,
        edits: &[(String, serde_json::Value)],
    ) -> Result<String, String> {
        if edits.is_empty() {
            return Ok(self.history_report.clone());
        }
        let mut resolved: Vec<(usize, serde_json::Value)> = Vec::with_capacity(edits.len());
        for (id, params) in edits {
            let index = self
                .history
                .index_of(id)
                .ok_or_else(|| format!("no feature with id '{id}'"))?;
            let mut params = params.clone();
            brep_kernel::feature_pipeline::validate_literal_feature_params(&self.feature_type_at(index).unwrap_or_default(), &params)?;
            self.stamp_face_transform_pivot(index, &mut params);
            resolved.push((index, params));
        }
        let face_maps: Vec<(usize, serde_json::Value)> = resolved
            .iter()
            .filter_map(|(index, params)| self.sketch_face_map_edit(*index, params).map(|map| (*index, map)))
            .collect();
        self.history.set_many_feature_params(&resolved);
        for (index, face_map) in face_maps {
            self.history.set_feature_persistent_field_coalesced(index, "faceMap", face_map, Some("faceMap:batch"));
        }
        Ok(self.rerun_history())
    }

    /// Whether `features` can be added: a component names a part of the
    /// library, so none can be placed while the library cannot be read.
    pub(super) fn placeable(&self, features: &[serde_json::Value]) -> Result<(), String> {
        if features.iter().any(|f| matches!(f["type"].as_str(), Some("ACOMP" | "ASSEMBLY COMPONENT"))) {
            self.history.block_readable(crate::unreadable::PARTS_LIBRARY)?;
        }
        Ok(())
    }

    /// Append a feature (a full `{type, inputParams, …}` descriptor) and roll to
    /// it. The caller assigns a unique `id` (see [`Self::next_feature_id`]).
    pub fn add_feature(&mut self, feature_json: &str) -> Result<String, String> {
        let mut feature: serde_json::Value =
            serde_json::from_str(feature_json).map_err(|e| format!("feature parse: {e}"))?;
        brep_kernel::feature_pipeline::validate_literal_feature_params(feature["type"].as_str().unwrap_or_default(), &feature["inputParams"])?;
        self.placeable(std::slice::from_ref(&feature))?;
        self.stamp_new_sketch_face_map(&mut feature);
        self.screen_incoming_fixed_flags(&mut feature);
        self.refuse_duplicate_ids(std::slice::from_ref(&feature))?;
        if !self.append_plugin_features(std::slice::from_ref(&feature))? {
            self.history.push_feature(feature);
        }
        let last = self.history.len().saturating_sub(1);
        self.history.set_rollback(last);
        Ok(self.rerun_history())
    }

    /// Append MANY features and roll to the last — [`Self::add_feature`]'s batch
    /// sibling, and the reason it exists: `add_feature` re-runs the WHOLE history
    /// per call, so a lane that appends N features by looping it costs N rebuilds
    /// (O(N²) work on an N-part STEP-assembly import). This pushes all of them,
    /// then re-runs ONCE — one rebuild, one undo checkpoint, one
    /// [`applied_generation`](Self::applied_generation) bump.
    ///
    /// Deliberately NOT [`Self::set_history_json`]: that is the document-SWITCH
    /// path (it clears the kernel history cache and resets the runner's delta
    /// baseline, forcing a full cold rebuild), which is the wrong mechanism for an
    /// append onto the live document.
    ///
    /// An empty batch is a no-op — no checkpoint, no run, no generation bump —
    /// and returns the standing report. The caller assigns each feature's unique
    /// `id` (see [`Self::next_feature_id`]).
    pub fn add_features(&mut self, features: &[serde_json::Value]) -> String {
        if features.is_empty() {
            return self.history_report.clone();
        }
        for feature in features {
            if let Err(error) = brep_kernel::feature_pipeline::validate_literal_feature_params(feature["type"].as_str().unwrap_or_default(), &feature["inputParams"]) {
                return serde_json::json!({"error":error}).to_string();
            }
        }
        if let Err(error) = self.refuse_duplicate_ids(features) {
            return serde_json::json!({"error":error}).to_string();
        }
        let mut features = features.to_vec();
        for feature in &mut features {
            self.stamp_new_sketch_face_map(feature);
            self.screen_incoming_fixed_flags(feature);
        }
        let features = &features[..];
        match self.append_plugin_features(features) {
            Ok(true) => {},
            Ok(false) => self.history.push_features(features.to_vec()),
            Err(error) => return serde_json::json!({"error":error}).to_string(),
        }
        let last = self.history.len().saturating_sub(1);
        self.history.set_rollback(last);
        self.rerun_history()
    }

    /// A feature id names its solid, its faces and every reference to it, so it
    /// is unique in the history: an appended feature whose `inputParams.id` is
    /// already used — by the history or by an earlier feature of the same
    /// append — is refused, naming the id. (Two features sharing an id made the
    /// name resolve to one solid in the kernel and to the other in the display
    /// and the measurements, depending on which run produced it.)
    pub(super) fn refuse_duplicate_ids(&self, features: &[serde_json::Value]) -> Result<(), String> {
        let mut seen: Vec<&str> = Vec::new();
        for feature in features {
            let Some(id) = feature.get("inputParams").and_then(|p| p.get("id")).and_then(serde_json::Value::as_str) else {
                continue;
            };
            if id.is_empty() {
                continue;
            }
            if let Some(index) = self.history.index_of(id) {
                return Err(format!("feature id `{id}` is already used by feature {index}; choose another id (or omit it to have one assigned)"));
            }
            if seen.contains(&id) {
                return Err(format!("feature id `{id}` is given twice in one append"));
            }
            seen.push(id);
        }
        Ok(())
    }

    /// Delete the feature with id `id` (no-op if absent) and re-run, clamping the
    /// rolled-to step.
    pub fn delete_feature(&mut self, id: &str) -> String {
        match self.history.index_of(id) {
            Some(index) => self.delete_feature_at(index),
            None => self.rerun_history(),
        }
    }

    /// Delete the feature at `index` (no-op when out of range) and re-run,
    /// clamping the rolled-to step.
    ///
    /// The POSITIONAL twin of [`Self::delete_feature`], and the only way to
    /// remove a feature whose `inputParams` carry no `id` — a shape a hand-built
    /// history JSON can still contain, and one an id-keyed delete can never
    /// address.
    pub fn delete_feature_at(&mut self, index: usize) -> String {
        if index < self.history.len() {
            if let Some(refusal) = self.repeated_sheet_removal_refusal(index) {
                self.push_notice(refusal);
                return self.history_report_json();
            }
            self.history.remove_feature(index);
            let step = self
                .history
                .rollback()
                .min(self.history.len().saturating_sub(1));
            self.history.set_rollback(step);
        }
        self.rerun_history()
    }

    fn repeated_sheet_removal_refusal(&self, index: usize) -> Option<String> {
        let block = self.history.pcb_block()?;
        block.get("repeated_hierarchy")?;
        let id = self.feature_id_at(index)?;
        let board = brep_ecad_core::Document::from_value(block.clone()).ok()?;
        let component = board.components.iter().find(|component| {
            component.part.as_ref().and_then(|part| part.instance.as_deref()) == Some(id.as_str())
        })?;
        board.repeated_component_removal_refusal(component.id)
    }

    /// Move feature `index` one slot up/down (reorder), keeping it selected.
    pub fn reorder_feature(&mut self, index: usize, up: bool) -> String {
        let len = self.history.len();
        if len >= 2 {
            let target = if up {
                index.checked_sub(1)
            } else if index + 1 < len {
                Some(index + 1)
            } else {
                None
            };
            if let Some(target) = target {
                self.history.swap(index, target);
                self.history.set_rollback(target);
            }
        }
        self.rerun_history()
    }

}

impl EngineState {
    /// Whether an undo step is available (to enable the toolbar's Undo button).
    pub fn can_undo(&self) -> bool {
        self.history.can_undo()
    }

    /// Whether a redo step is available.
    pub fn can_redo(&self) -> bool {
        self.history.can_redo()
    }

    /// Undo the last model mutation: restore the previous document + rolled-to
    /// step, then re-run + reconcile the scene. Returns the build report; a no-op
    /// (empty undo stack) returns the last report unchanged.
    pub fn undo(&mut self) -> String {
        if self.history.undo() {
            self.reinstall_rewound_parts_library();
            self.rerun_history()
        } else {
            self.history_report.clone()
        }
    }

    /// Open an undo group on this document's history: every edit until
    /// [`Self::history_group_end`] is one undo step (a script's run).
    pub fn history_group_begin(&mut self) -> u64 {
        self.history.group_begin()
    }

    /// Close undo group `token`; with `rollback`, restore the document as it
    /// was when the group opened and re-run. Whether it rolled back.
    pub fn history_group_end(&mut self, token: u64, rollback: bool) -> Result<bool, String> {
        let rolled = self.history.group_end(token, rollback)?;
        if rolled {
            self.reinstall_rewound_parts_library();
            self.rerun_history();
        }
        Ok(rolled)
    }

    /// [`Self::undo`] without its run, for a caller that edits the document
    /// straight after (the Work part replacing a coalesced step): that edit's
    /// run is the one the document needs, and an undo run before it would be
    /// executed and thrown away. Whether there was a step to undo.
    pub fn undo_before_edit(&mut self) -> bool {
        let undone = self.history.undo();
        if undone {
            self.reinstall_rewound_parts_library();
        }
        undone
    }

    /// Redo the last undone model mutation (symmetric with [`Self::undo`]).
    pub fn redo(&mut self) -> String {
        if self.history.redo() {
            self.reinstall_rewound_parts_library();
            self.rerun_history()
        } else {
            self.history_report.clone()
        }
    }

    /// Push the just-rewound `partsLibrary` block back into the kernel's
    /// main-side store, so time travel moves the LIBRARY with the document.
    ///
    /// Without this, undo only half-works on anything that edits a library
    /// entry. The undo snapshot carries the block (`History::Snapshot`), but the
    /// block is a MIRROR: the per-run request does not carry it
    /// ([`History::prefix_request`] omits it) and a run that heals or GCs the
    /// store writes its result back over the block (`apply_run_output`). So a
    /// rewound block that was never pushed into the store is simply overwritten
    /// again, and the undo silently does nothing — which is what
    /// [`Self::set_part_attribute`](crate::engine_state::EngineState::set_part_attribute)
    /// would hit on its first undo.
    ///
    /// `install_parts_library` matches the store to the block BY CONTENT
    /// IDENTITY: an identical entry is kept verbatim (so a heal this side
    /// derived is not clobbered), a changed one is replaced and marked dirty
    /// (so the ACOMP self-heal re-derives every instance), and one absent from
    /// the block is dropped. An unchanged block is therefore a no-op, which is
    /// the overwhelmingly common undo.
    pub(super) fn reinstall_rewound_parts_library(&mut self) {
        let library = serde_json::from_value(self.history.resident_parts_library())
            .unwrap_or_default();
        brep_kernel::install_parts_library(&library);
        // Every time-travel path comes through here: a rename crossed moves
        // the name-keyed records held outside the document with it.
        self.apply_travel_rename();
    }

    // --- Selection (Esc clears / viewport click selects) ------------------

}

/// Stamp per-loop ids onto every SKETCH feature's geometries in a history
/// document, in place.
///
/// The persistence half of per-loop face naming. The kernel DERIVES a loop's id
/// the same way every run, so this renames nothing; what it adds is durability —
/// a stored id survives deleting the edge it was originally derived from, which
/// derivation alone cannot. Running it on document LOAD (not only on sketch
/// commit) means a model built by a script, an import, or any other path that
/// never opens the sketch editor still gets its ids written down.
///
/// Assemblies: a parts-library entry embeds a FULL sub-part history
/// (`partsLibrary[*].document`), whose features can include sketches of its own,
/// so the walk recurses into each one. Without that, a sketch inside an imported
/// assembly part would derive correct names but carry no stored ids — exactly the
/// case (deleting the edge an id came from) that persisting exists to cover.
/// Depth is bounded: a sub-document's own library is seeded from the kernel store
/// rather than nested inside the entry, so one level of recursion reaches all of
/// them, and `MAX_LIBRARY_DEPTH` stops a malformed self-referential document.
///
/// Malformed features are skipped rather than rejected: this is a best-effort
/// enrichment on the way to the kernel, which validates the document itself.
pub(super) fn stamp_sketch_loop_ids(document: &mut serde_json::Value) {
    /// Depth cap for the embedded sub-document walk — a guard against a
    /// hand-edited or corrupt document that nests libraries into each other.
    const MAX_LIBRARY_DEPTH: usize = 8;
    stamp_sketch_loop_ids_to_depth(document, MAX_LIBRARY_DEPTH);
}

/// [`stamp_sketch_loop_ids`] with the remaining recursion budget.
fn stamp_sketch_loop_ids_to_depth(document: &mut serde_json::Value, depth: usize) {
    if let Some(features) = document
        .get_mut("features")
        .and_then(serde_json::Value::as_array_mut)
    {
        for feature in features {
            if feature.get("type").and_then(serde_json::Value::as_str) != Some("S") {
                continue;
            }
            let Some(sketch) = feature
                .get_mut("persistentData")
                .and_then(|data| data.get_mut("sketch"))
            else {
                continue;
            };
            brep_kernel::assign_sketch_loop_ids(sketch);
        }
    }
    if depth == 0 {
        return;
    }
    // Each library entry's embedded sub-part history gets the same treatment.
    let Some(library) = document
        .get_mut("partsLibrary")
        .and_then(serde_json::Value::as_object_mut)
    else {
        return;
    };
    for (_, entry) in library.iter_mut() {
        let Some(embedded) = entry.get_mut("document") else {
            continue;
        };
        stamp_sketch_loop_ids_to_depth(embedded, depth - 1);
    }
}

impl EngineState {
    /// Load a whole model document (a saved `.nbrep` recipe) and FRAME it:
    /// [`set_history_json`](Self::set_history_json) (which rolls to the last
    /// feature) followed by [`zoom_to_fit`](Self::zoom_to_fit). The one call the
    /// file panel's **Open** needs — the model IS the engine-owned history, so
    /// opening a file is loading its request JSON and reframing. Returns the
    /// build-report JSON.
    pub fn load_model_and_fit(&mut self, request_json: &str) -> Result<String, String> {
        // Frame once the run lands, not now: under a background runner (native
        // thread / wasm worker) the freshly loaded model is not resident yet when
        // `set_history_json` returns, so an immediate `zoom_to_fit` would frame the
        // OLD scene. Set BEFORE the submit so the Inline runner's in-call `pump`
        // still frames synchronously. See [`EngineState::pending_fit`].
        self.pending_fit = true;
        let result = self.set_history_json(request_json);
        if result.is_err() {
            // A rejected document submits no run, so the armed fit would otherwise
            // fire on the OLD scene next frame — disarm it.
            self.pending_fit = false;
        }
        result
    }
}






/// A tolerance as a person writes it: `2e-6`, `2.5e-6`, never `2.000e-6`.
fn short_number(value: f64) -> String {
    let text = format!("{value:.2e}");
    match text.split_once('e') {
        Some((mantissa, exponent)) => {
            let mantissa = mantissa.trim_end_matches('0').trim_end_matches('.');
            format!("{mantissa}e{exponent}")
        }
        None => text,
    }
}

/// The run report's `featureRefusals` object, added only when a feature failed
/// with a TYPED refusal: feature id → the kernel's refusal as it serializes
/// (`class` and its payload, `stage`, `message` — the text `featureErrors`
/// carries for the same feature) plus `step`, the motion step that refused,
/// when the feature records one (Transform Face: `rotation` / `translation`).
/// Absent otherwise, so a report with no typed refusal is byte-for-byte what it
/// was before this key existed.
fn with_refusals(
    mut value: serde_json::Value,
    report: &crate::pipeline::SceneBuildReport,
) -> serde_json::Value {
    if report.feature_refusals.is_empty() {
        return value;
    }
    let refusals: serde_json::Map<String, serde_json::Value> = report
        .feature_refusals
        .iter()
        .map(|(id, refusal, step)| {
            let mut value = serde_json::to_value(refusal).unwrap_or(serde_json::Value::Null);
            if let (Some(step), serde_json::Value::Object(object)) = (step, &mut value) {
                object.insert("step".into(), serde_json::Value::String(step.clone()));
            }
            (id.clone(), value)
        })
        .collect();
    if let serde_json::Value::Object(object) = &mut value {
        object.insert("featureRefusals".into(), serde_json::Value::Object(refusals));
    }
    value
}

/// The run report's `featureApproximations` object, added only when a feature
/// SUCCEEDED carrying a MEASURED approximation: feature id → the kernel's
/// approximations as they serialize (`code`, `body`, `measured`, `bar`,
/// `volume_bound`, `edges[{edge_id, curve_ref, face_ref, surface_ref,
/// off_carrier_mm, origin}]`, `message`), each plus a one-line `summary` the
/// history tree shows as the feature's leaf. Absent otherwise, so a report with
/// no approximation is byte-for-byte what it was before this key existed — the
/// same contract as `featureRefusals`. Distinct from `featureRefusals` (the
/// result does not stand) and `featureFulfilment` (what was done of what was
/// asked): an approximation's result stands, and this says by how much it is
/// not exact.
fn with_approximations(
    mut value: serde_json::Value,
    report: &crate::pipeline::SceneBuildReport,
) -> serde_json::Value {
    if report.feature_approximations.is_empty() {
        return value;
    }
    let approximations: serde_json::Map<String, serde_json::Value> = report
        .feature_approximations
        .iter()
        .map(|(id, approximations)| {
            let entries: Vec<serde_json::Value> = approximations
                .iter()
                .map(|approximation| {
                    let mut value =
                        serde_json::to_value(approximation).unwrap_or(serde_json::Value::Null);
                    if let serde_json::Value::Object(object) = &mut value {
                        object.insert(
                            "summary".into(),
                            serde_json::Value::String(approximation_summary(approximation)),
                        );
                    }
                    value
                })
                .collect();
            (id.clone(), serde_json::Value::Array(entries))
        })
        .collect();
    if let serde_json::Value::Object(object) = &mut value {
        object.insert("featureApproximations".into(), serde_json::Value::Object(approximations));
    }
    value
}

/// The run report's `featureAutoTargets` object, added only when a feature's
/// boolean named no target and ran into the part's ONLY solid: feature id → that
/// solid's name. Absent otherwise, so a report with no implicit target is
/// byte-for-byte what it was before this key existed (the `featureRefusals`
/// contract). The feature panel labels the boolean's target field with it.
/// The run report's `featureSuppressed` object: feature id -> the FIRST
/// suppressed feature that made it make nothing (itself, when its own
/// `suppress` field holds). Absent when nothing is suppressed, so such a
/// report is byte-for-byte what it was before this key existed.
fn with_suppressed(mut value: serde_json::Value, report: &crate::pipeline::SceneBuildReport) -> serde_json::Value {
    if report.feature_suppressed.is_empty() {
        return value;
    }
    let causes: serde_json::Map<String, serde_json::Value> = report
        .feature_suppressed
        .iter()
        .map(|(id, cause)| (id.clone(), serde_json::Value::String(cause.clone())))
        .collect();
    if let serde_json::Value::Object(object) = &mut value {
        object.insert("featureSuppressed".into(), serde_json::Value::Object(causes));
    }
    value
}

fn with_auto_targets(
    mut value: serde_json::Value,
    report: &crate::pipeline::SceneBuildReport,
) -> serde_json::Value {
    if report.feature_auto_targets.is_empty() {
        return value;
    }
    let targets: serde_json::Map<String, serde_json::Value> = report
        .feature_auto_targets
        .iter()
        .map(|(id, name)| (id.clone(), serde_json::Value::String(name.clone())))
        .collect();
    if let serde_json::Value::Object(object) = &mut value {
        object.insert("featureAutoTargets".into(), serde_json::Value::Object(targets));
    }
    value
}

/// One line for an approximation, for the history tree's leaf: the marker
/// word, the code, the body, the measurement against its bar and the volume
/// bound when the code implies one. Code-agnostic on purpose — the units of
/// `measured` are the code's (mm² for `import.shell_closure`), so only the
/// volume bound, which every code states in mm³, carries a unit here; the
/// kernel's `message` has the full text with units, faces and edges.
pub fn approximation_summary(approximation: &brep_kernel::Approximation) -> String {
    // A fillet wall that met its fit tolerance: the tolerance it met and how
    // far it stands from the exact rolling ball, both from the record.
    if let ("blend.wall_model", Some(tolerance)) = (approximation.code.as_str(), approximation.fit_tolerance) {
        return format!(
            "within the fit tolerance ({}), measured {:.3e} against the exact rolling ball",
            short_number(tolerance),
            approximation.measured
        );
    }
    let ratio = if approximation.bar > 0.0 {
        format!(" ({:.1}x)", approximation.measured / approximation.bar)
    } else {
        String::new()
    };
    // A copy its placement stretches: the measurement is of the body before
    // that, the volume bound of the copy.
    let (as_defined, copy) = if approximation.code.ends_with(brep_kernel::APPROXIMATION_AS_DEFINED) {
        (" as defined, before its placement stretches it,", " of this copy")
    } else {
        ("", "")
    };
    let part = approximation.part.as_ref().map_or(String::new(), |part| match part.copies {
        1 => format!(" (part {})", part.name),
        copies => format!(" (part {}, alike in {copies} copies)", part.name),
    });
    let bound = approximation
        .volume_bound
        .map(|bound| format!("; volume{copy} determined to ±{bound:.3e} mm³"))
        .unwrap_or_default();
    format!(
        "approximate ({}): {}{part}{as_defined} measured {:.3e} against a bar of {:.3e}{ratio}{bound}",
        approximation.code, approximation.body, approximation.measured, approximation.bar
    )
}

/// The run report's `featureFulfilment` object: feature id → the typed
/// fulfilment (`requested`, `applied`, `rejected[{name, kind, reason}]`) plus a
/// one-line `summary` the tree and the automation report show verbatim. Only the
/// features that reported one appear, so an absent key means "did everything".
fn fulfilment_map(report: &crate::pipeline::SceneBuildReport) -> serde_json::Map<String, serde_json::Value> {
    report
        .feature_fulfilment
        .iter()
        .map(|(id, fulfilment)| {
            let mut value = serde_json::to_value(fulfilment).unwrap_or(serde_json::Value::Null);
            if let serde_json::Value::Object(object) = &mut value {
                object.insert("summary".into(), serde_json::Value::String(fulfilment.summary()));
            }
            (id.clone(), value)
        })
        .collect()
}

impl EngineState {
    /// Adopt one solver pose write-back without an undo entry: a component's
    /// pose into its ACOMP `transform` (unless expressions drive it); a
    /// flexible sub-assembly occurrence's (`ACOMP1:ACOMP2`, part-local) into
    /// its instance's `flexiblePoses`, never the child document.
    pub(crate) fn fold_assembly_fixed(&mut self, id: &str, fixed: bool) {
        let Some((owner, path)) = id.split_once(':') else {
            self.history.fold_param_no_undo(id, "isFixed", serde_json::Value::Bool(fixed));
            return;
        };
        let Some(index) = self.history.index_of(owner) else { return };
        let mut overrides = self
            .history
            .feature_params(index)
            .and_then(|params| params.get("flexibleFixed").cloned())
            .filter(serde_json::Value::is_object)
            .unwrap_or_else(|| serde_json::json!({}));
        overrides[path] = serde_json::Value::Bool(fixed);
        self.history.fold_param_no_undo(owner, "flexibleFixed", overrides);
    }

    pub(crate) fn fold_assembly_pose(&mut self, id: &str, pose: serde_json::Value) {
        if let Some((owner, path)) = id.split_once(':') {
            let Some(index) = self.history.index_of(owner) else { return };
            let mut poses = self
                .history
                .feature_params(index)
                .and_then(|params| params.get("flexiblePoses").cloned())
                .filter(serde_json::Value::is_object)
                .unwrap_or_else(|| serde_json::json!({}));
            poses[path] = pose;
            self.history.fold_param_no_undo(owner, "flexiblePoses", poses);
            return;
        }
        let expression_driven = self.history.index_of(id).and_then(|i| self.history.feature_params(i))
            .is_some_and(|p| super::batch::contains_expression(&p["transform"]));
        if !expression_driven { self.history.fold_param_no_undo(id, "transform", pose); }
    }
}


/// Remove every assembly constraint's `open` flag (`assembly.constraints[*].open`)
/// from a document: the flag says which constraint's dialog is up, which is the
/// session's state. Applied when a document is loaded, so it opens on the tree,
/// and to the saved form, so files stop carrying it. A missing flag reads closed.
pub fn strip_constraint_open_flags(document: &mut serde_json::Value) {
    if let Some(rows) = document
        .get_mut("assembly")
        .and_then(|assembly| assembly.get_mut("constraints"))
        .and_then(serde_json::Value::as_array_mut)
    {
        for row in rows {
            if let Some(row) = row.as_object_mut() {
                row.remove("open");
            }
        }
    }
}
