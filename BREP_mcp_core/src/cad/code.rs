//! Code mode: a restricted JavaScript program — a plain script body with
//! top-level `await` and `return`, its returned value the result — run on Boa
//! in a WORKER PROCESS of its own (`brep_script_core::worker`), talking to the
//! CAD service only by message passing.
//!
//! The worker is the host's OWN executable started with a hidden flag
//! ([`WORKER_FLAG`], [`worker_entry`]), so a shipped app — one binary — needs
//! nothing beside it. The host that starts the worker owns it. It sends the
//! start message `{names, limits, source}`: the `<namespace>.<action>` names
//! the program was granted ([`CadService::script_names`]) and no SDK source;
//! the worker builds the global `sdk` from them. It relays each
//! `{call, method, body}` to the service ([`CadService::script_call`]) and the
//! answer back as `{call, ok, value}` or `{call, ok: false, error}`, and it
//! KILLS the worker on an agent's halt, on the CPU budget (the worker's own
//! CPU time — it sleeps while it waits on the host), on the memory limit (its
//! resident set) or on the wall deadline. A kill stops any script however it
//! loops; nothing of the host is reachable from it. Accepted operations
//! belong to the service: an execution that ends, throws, hits a limit or is
//! halted detaches from them and lists them; it never cancels them.
use super::keys::{self, Purpose};
use super::ops::{Caller, Grants};
use super::wire::{self, ApiError, Effects};
use super::{canon, CadService};
use serde_json::{json, Value};
use std::collections::HashMap;
use std::io::{BufRead, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Mutex, Weak};
use std::time::{Duration, Instant};

pub const MAX_ACTIVE: usize = 4;
pub const MAX_ACTIVE_PER_SCOPE: usize = 2;
pub const MAX_RETAINED: usize = 128;
/// A running program with no call into the app started or finished for this
/// long is stalled: when a new program would be refused for capacity, stalled
/// ones are halted to free their slots (their calls may never return, e.g. a
/// capture of a window that draws no frames, and the wall limit is minutes).
pub const STALL_RECLAIM: Duration = Duration::from_secs(5 * 60);

/// The §12 limits, as configured for one execution.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limits {
    pub source_bytes: u64,
    pub input_bytes: u64,
    pub bridge_bytes: u64,
    pub js_cpu_ms: u64,
    pub js_heap_bytes: u64,
    pub wall_ms: u64,
    pub outstanding_host_calls: u64,
    pub log_bytes: u64,
    pub result_bytes: u64,
    pub artifact_count: u64,
    pub artifact_bytes: u64,
}

impl Default for Limits {
    fn default() -> Self {
        Limits {
            source_bytes: 256 << 10,
            input_bytes: 1 << 20,
            bridge_bytes: 16 << 20,
            js_cpu_ms: 5_000,
            js_heap_bytes: 64 << 20,
            wall_ms: 15 * 60 * 1000,
            outstanding_host_calls: 8,
            log_bytes: 64 << 10,
            result_bytes: 64 << 10,
            artifact_count: 16,
            artifact_bytes: 128 << 20,
        }
    }
}

const LIMIT_KEYS: &[&str] = &[
    "sourceBytes", "inputBytes", "bridgeBytes", "jsCpuMs", "jsHeapBytes", "wallMs",
    "outstandingHostCalls", "logBytes", "resultBytes", "artifactCount", "artifactBytes",
];

impl Limits {
    fn fields(&mut self) -> [&mut u64; 11] {
        [
            &mut self.source_bytes, &mut self.input_bytes, &mut self.bridge_bytes,
            &mut self.js_cpu_ms, &mut self.js_heap_bytes, &mut self.wall_ms, &mut self.outstanding_host_calls, &mut self.log_bytes,
            &mut self.result_bytes, &mut self.artifact_count, &mut self.artifact_bytes,
        ]
    }

    /// Requested limits may LOWER the defaults; raising one needs host policy,
    /// which this server does not grant.
    pub fn lowered(requested: Option<&Value>) -> Result<Limits, ApiError> {
        let mut limits = Limits::default();
        let Some(req) = requested.filter(|v| !v.is_null()) else { return Ok(limits) };
        let obj = req.as_object().ok_or_else(|| ApiError::new("invalid_arguments", "validation", "limits must be an object"))?;
        if let Some(k) = obj.keys().find(|k| !LIMIT_KEYS.contains(&k.as_str())) {
            return Err(ApiError::new("invalid_arguments", "validation", format!("unknown limit `{k}`")));
        }
        for (key, slot) in LIMIT_KEYS.iter().zip(limits.fields()) {
            if let Some(v) = obj.get(*key) {
                let n = v.as_u64().filter(|n| *n > 0 && *n <= (1 << 53)).ok_or_else(|| ApiError::new("invalid_arguments", "validation", format!("{key} must be a positive safe integer")))?;
                if n > *slot {
                    return Err(ApiError::new("capability_denied", "authorization", format!("raising {key} above {} needs host policy", *slot)));
                }
                *slot = n;
            }
        }
        Ok(limits)
    }

    pub fn to_json(&self) -> Value {
        let mut copy = *self;
        let mut out = serde_json::Map::new();
        for (key, v) in LIMIT_KEYS.iter().zip(copy.fields()) {
            out.insert(key.to_string(), json!(*v));
        }
        Value::Object(out)
    }
}

/// The host policy for code mode: what an execution may be granted at most.
/// `document.*` / `cad.*` / `artifact.*` are bounded to the documents and
/// artifacts the execution creates (or explicitly names); record controls are
/// `own` only. No filesystem, network, process, environment or plugin
/// capability exists to request.
fn effective_grants(requested: &Value, initial: &[(String, String)]) -> Result<(Grants, Value), ApiError> {
    const ALLOWED: &[&str] = &[
        "catalogue.read", "document.create", "document.read", "document.write", "document.close", "artifact.read", "artifact.write",
        "cad.export", "cad.import", "operation.read", "operation.cancel",
    ];
    let list = requested.as_array().ok_or_else(|| ApiError::new("invalid_arguments", "validation", "requestedCapabilities must be an array"))?;
    let mut names = Vec::new();
    let mut effective = Vec::new();
    let mut documents: Vec<String> = Vec::new();
    let mut document_grants = HashMap::<String, Vec<String>>::new();
    let mut created_capabilities = Vec::new();
    for grant in list {
        let obj = grant.as_object().ok_or_else(|| ApiError::new("invalid_arguments", "validation", "a capability grant must be an object"))?;
        const FIELDS: &[&str] = &["name", "documentIds", "allowCreatedDocuments", "allowExecutionArtifacts", "formats", "maxBytes", "controlScope"];
        if let Some(k) = obj.keys().find(|k| !FIELDS.contains(&k.as_str())) {
            return Err(ApiError::new("invalid_arguments", "validation", format!("unknown grant field `{k}`")));
        }
        let name = obj.get("name").and_then(Value::as_str).ok_or_else(|| ApiError::new("invalid_arguments", "validation", "a grant needs a name"))?;
        if !super::ops::CAPABILITIES.contains(&name) {
            return Err(ApiError::new("invalid_arguments", "validation", format!("unknown capability `{name}`")));
        }
        let attributes: &[&str] = match name {
            "document.read" | "document.write" | "document.close" => &["name", "documentIds", "allowCreatedDocuments"],
            "cad.import" | "cad.export" => &["name", "documentIds", "allowCreatedDocuments", "formats", "maxBytes"],
            "artifact.read" | "artifact.write" => &["name", "allowExecutionArtifacts", "maxBytes"],
            "operation.read" | "operation.cancel" => &["name", "controlScope"],
            _ => &["name"],
        };
        if let Some(key) = obj.keys().find(|k| !attributes.contains(&k.as_str())) {
            return Err(ApiError::new("invalid_arguments", "validation", format!("{key} is not an attribute of {name}")));
        }
        if name.starts_with("operation.") && obj.get("controlScope").is_some_and(|v| v.as_str() != Some("own")) {
            return Err(ApiError::new("capability_denied", "authorization", "code mode grants only `own` record control"));
        }
        if !ALLOWED.contains(&name) {
            // execution.*, code.execute and view.* are not grantable to a program:
            // it cannot inspect other executions or start new ones.
            return Err(ApiError::new("capability_denied", "authorization", format!("`{name}` cannot be granted to a code-mode program")));
        }
        if obj.get("formats").is_some_and(|v| *v != json!(["step"])) || obj.get("maxBytes").is_some_and(|v| v.as_u64() != Some(super::artifacts::MAX_ARTIFACT as u64)) {
            return Err(ApiError::new("capability_denied", "authorization", "only STEP with the fixed per-artifact byte limit is currently supported; use execution artifact limits to lower the budget"));
        }
        if obj.get("allowExecutionArtifacts").is_some_and(|v| *v != json!(true)) {
            return Err(ApiError::new("capability_denied", "authorization", "artifact capabilities require allowExecutionArtifacts=true"));
        }
        if obj.get("allowCreatedDocuments").is_some_and(|v| !v.is_boolean()) || obj.get("documentIds").is_some_and(|v| !v.is_array()) {
            return Err(ApiError::new("invalid_arguments", "validation", "invalid document grant"));
        }
        if obj.get("allowCreatedDocuments") == Some(&json!(true)) { created_capabilities.push(name.to_string()); }
        if let Some(ids) = obj.get("documentIds").and_then(Value::as_array) {
            for id in ids {
                let id = id.as_str().ok_or_else(|| ApiError::new("invalid_arguments", "validation", "documentIds holds strings"))?;
                // An existing document is granted only if the submission named it.
                if !initial.iter().any(|(d, _)| d == id) {
                    return Err(ApiError::new("capability_denied", "authorization", "a granted document must be one of initialDocuments"));
                }
                documents.push(id.to_string());
                document_grants.entry(name.to_string()).or_default().push(id.to_string());
            }
        }
        if !names.iter().any(|n| n == name) {
            names.push(name.to_string());
        }
        effective.push(grant.clone());
    }
    let grants = Grants { names, documents: Some(Arc::new(Mutex::new(documents))), created_documents: !created_capabilities.is_empty(), document_grants: Some(Arc::new(Mutex::new(document_grants))), created_capabilities };
    Ok((grants, Value::Array(effective)))
}

/// A host call the worker made: `sdk.<method>(body)`, owned JSON both ways.
struct BridgeCall {
    call: u64,
    method: String,
    body: Value,
}

enum Wake {
    Reply { call: u64, body: Result<String, String> },
    Stop,
    /// A line the worker wrote.
    Line(String),
    /// The worker's stdout closed.
    Eof,
}

struct Exec {
    id: String,
    scope: String,
    actor: String,
    envelope: String,
    manifest: Value,
    accepted_at: Instant,
    updated_at: Instant,
    key_deadline: Instant,
    state: &'static str,
    sequence: u64,
    capabilities: Value,
    /// Snapshot of the originating request; never changed by another client.
    task_form_supported: bool,
    effects_possible: bool,
    input: Option<InputWaiter>,
    limits: Limits,
    cancel: Arc<AtomicBool>,
    wake: Option<mpsc::SyncSender<Wake>>,
    result: Option<Value>,
    retain_until: Option<Instant>,
    /// When a call into the app last started or finished (or the program was accepted).
    last_activity: Instant,
    /// The calls into the app now outstanding: (call id, `<namespace>.<action>`).
    open_calls: Vec<(u64, String)>,
}

struct InputWaiter {
    form: super::inputs::PendingExport,
    reply: tokio::sync::oneshot::Sender<super::inputs::Resolution>,
}

impl Exec {
    fn terminal(&self) -> bool {
        matches!(self.state, "succeeded" | "failed" | "cancelled")
    }
    fn status(&self, ops: &[Value]) -> Value {
        let pending: Vec<&Value> = ops.iter().filter(|o| !matches!(o["state"].as_str(), Some("succeeded" | "failed" | "cancelled"))).map(|o| &o["operationId"]).collect();
        json!({
            "executionId": self.id,
            "manifest": self.manifest,
            "acceptedAt": wire::timestamp(self.accepted_at),
            "updatedAt": wire::timestamp(self.updated_at),
            "state": self.state,
            "sequence": self.sequence.to_string(),
            "effectiveCapabilities": self.capabilities,
            "effectiveLimits": self.limits.to_json(),
            "cancellationRequested": self.cancel.load(Ordering::Relaxed),
            "acceptedOperations": ops.iter().map(|o| &o["operationId"]).collect::<Vec<_>>(),
            "pendingOperations": pending,
            "retainUntil": self.retain_until.map(wire::timestamp),
        })
    }
}

#[derive(Default)]
struct State {
    execs: HashMap<String, Exec>,
    bindings: HashMap<(String, String), String>,
    journal: Option<super::journal::Journal>,
}

pub struct Executions {
    service: Weak<CadService>,
    state: Mutex<State>,
    /// Each key scope's finished programs, for `sdk.runs.*` (MCP-049).
    /// In memory only. Locked after `state` when both are held.
    log: Mutex<crate::session_log::SessionLog>,
    /// Whether each called name writes, as the surface said the first time:
    /// a name's annotations do not change, and the surface is costly to build
    /// once per host call (a gate script makes thousands).
    writes: Mutex<HashMap<String, bool>>,
}

fn reject_unknown(req: &Value, allowed: &[&str]) -> Result<(), ApiError> {
    let obj = req.as_object().ok_or_else(|| ApiError::new("invalid_arguments", "validation", "the request must be an object"))?;
    if let Some(k) = obj.keys().find(|k| !allowed.contains(&k.as_str())) {
        return Err(ApiError::new("invalid_arguments", "validation", format!("unknown field `{k}`")));
    }
    Ok(())
}

impl Executions {
    pub fn new(service: Weak<CadService>) -> Self {
        Executions { service, state: Mutex::new(State::default()), log: Mutex::new(crate::session_log::SessionLog::new()), writes: Mutex::new(HashMap::new()) }
    }

    /// Opt in before serving requests. Reopening never starts a worker: an
    /// incomplete admission becomes a terminal reconciliation failure.
    pub fn configure_persistence(&self, directory: &std::path::Path) -> Result<(), String> {
        let mut state = self.state.lock().unwrap();
        if state.journal.is_some() || !state.execs.is_empty() { return Err("configure persistence before admitting executions".into()); }
        let mut journal = super::journal::Journal::open(directory)?;
        for admission in journal.unfinished() {
            let id = &admission.execution_id;
            let error = ApiError::new("reconciliation_required", "recovery", "the server stopped before recording a terminal outcome; inspect document and external state before submitting new work")
                .effects(Effects::unknown()).exec(id);
            let mut recovery = journal.by_id(id, &admission.scope, &admission.actor).unwrap().recovery_evidence();
            recovery["interrupted"] = json!(true);
            journal.finish(id, json!({
                "executionId":id,"state":"failed","sequence":"2","finishedAt":wire::timestamp(Instant::now()),
                "output":null,"error":error.to_json(),
                "operations":[],"pendingOperationIds":[],"artifacts":[],"logArtifact":null,"retainUntil":null,
                "recovery":recovery
            }))?;
        }
        state.journal = Some(journal);
        Ok(())
    }

    fn start_host_call(&self, caller: &Caller, call_id: u64, method: &str) -> Result<bool, String> {
        let mut state = self.state.lock().unwrap();
        if state.journal.is_none() { return Ok(false); }
        let id = caller.execution.as_deref().ok_or("bridge call without execution")?;
        // The dispatcher owns caller identity. Re-check cancellation while
        // holding the same lock used by cancellation and terminal completion.
        let execution = state.execs.get(id).ok_or("execution no longer active")?;
        if execution.terminal() || execution.cancel.load(Ordering::Relaxed) { return Err("execution stopped before call admission".into()); }
        let intent = state.journal.as_mut().unwrap().start_call(id, call_id, method)?;
        // The intent's sync runs with the lock released: another execution's
        // admission, call or status read does not wait on this disk write.
        drop(state);
        if let Err(error) = intent.sync() {
            if let Some(journal) = self.state.lock().unwrap().journal.as_mut() {
                journal.poison();
            }
            return Err(error);
        }
        Ok(true)
    }

    fn finish_host_call(&self, caller: &Caller, call_id: u64, completion: super::journal::CallCompletion) -> Result<(), String> {
        let mut state = self.state.lock().unwrap();
        let id = caller.execution.as_deref().ok_or("bridge call without execution")?;
        state.journal.as_mut().ok_or("execution journal unavailable")?.finish_call(id, call_id, completion)
    }

    pub fn persistent(&self) -> bool { self.state.lock().unwrap().journal.is_some() }

    /// `sdk.runs.<action>`: the caller's key scope's finished programs.
    pub fn runs(&self, caller: &Caller, action: &str, req: &Value) -> Result<Value, ApiError> {
        caller.require(&[crate::session_log::GRANT])?;
        self.log.lock().unwrap().answer(&caller.key_scope, action, req).map_err(|message| {
            let code = if message.starts_with("no finished") || message.contains("has not finished") { "execution_unknown" } else { "invalid_arguments" };
            ApiError::new(code, "lookup", message)
        })
    }

    /// The `session` block of the caller's `sdk({})` (its key scope's last
    /// executions), or `None` without the log grant or any execution.
    pub fn hot(&self, caller: &Caller) -> Option<Value> {
        if !caller.grants.has(crate::session_log::GRANT) { return None; }
        let mut block = self.log.lock().unwrap().hot(&caller.key_scope);
        // Every program running in the app, whoever started it: two run at a
        // time, so a stuck one blocks everyone, and this is how to find it.
        let running = self.running();
        if !running.is_empty() {
            let block = block.get_or_insert_with(|| json!({ "runs": [], "read": crate::session_log::HOT_READ }));
            block["running"] = Value::Array(running);
            block["halt"] = json!("run({executionId, halt: true}) stops a running program; one with no call into the app for 5 minutes is halted when a new program needs its slot");
        }
        block
    }

    /// One host call of execution `caller.execution`, for its ledger.
    fn note_call(&self, caller: &Caller, call: crate::session_log::Call) {
        if let Some(id) = caller.execution.as_deref() { self.log.lock().unwrap().call(id, call); }
    }

    fn envelope(req: &Value, trusted: bool) -> Result<String, ApiError> {
        if req.to_string().len() > (1 << 20) + (256 << 10) {
            return Err(ApiError::new("resource_limit", "validation", "the submission is larger than the source and input limits"));
        }
        canon::canonical(&json!({
            "manifest":req.get("manifest"),"source":req.get("source"),
            "initialDocuments":req.get("initialDocuments"),"requestedCapabilities":req.get("requestedCapabilities"),
            "limits":req.get("limits"),"trusted":trusted,
        })).map_err(|e| ApiError::new("invalid_arguments", "validation", e))
    }

    /// A client's retry key binds within its key scope: `front-door` for the
    /// local scope (stdio and the app, so a journal written before key scopes
    /// still replays), `front-door/<key scope>` for any other.
    fn durable_binding(caller: &Caller, issued: &str, retry: Option<&str>) -> String {
        let namespace = match retry {
            None => "issued".to_string(),
            Some(_) if caller.key_scope == "local" => "front-door".to_string(),
            Some(_) => format!("front-door/{}", caller.key_scope),
        };
        super::journal::Journal::binding(&caller.scope, &caller.actor, &namespace, retry.unwrap_or(issued))
    }

    /// Whether an issued key a client's retry key stands for (ephemeral mode,
    /// no journal) is free to replace: its execution finished more than
    /// [`keys::RETRY_KEY_LIFETIME`] ago or is gone, or it never started one
    /// and its first-admission window has closed.
    pub fn issued_key_lapsed(&self, caller: &Caller, issued: &str) -> bool {
        let Ok(key) = keys::verify(issued, &caller.scope, Purpose::Execution) else { return true };
        let st = self.state.lock().unwrap();
        match st.bindings.get(&(caller.scope.clone(), key.nonce.clone())).and_then(|id| st.execs.get(id)) {
            Some(e) => e.terminal() && e.updated_at.elapsed() >= keys::RETRY_KEY_LIFETIME,
            None => key.expired() || st.bindings.contains_key(&(caller.scope.clone(), key.nonce)),
        }
    }

    fn stored_status(record: &super::journal::Record) -> Value {
        let mut status = record.admission.status.clone();
        if let Some(outcome) = &record.outcome {
            status["state"] = outcome["state"].clone();
            status["sequence"] = outcome["sequence"].clone();
            status["updatedAt"] = outcome["finishedAt"].clone();
            status["pendingOperations"] = outcome["pendingOperationIds"].clone();
            status["acceptedOperations"] = outcome["operations"].as_array().into_iter().flatten().map(|op| op["operationId"].clone()).collect();
            status["retainUntil"] = Value::Null;
        }
        status["persistence"] = json!({"durable":true,"automaticReplay":false});
        status
    }

    fn stored_result(record: &super::journal::Record) -> Result<Value, ApiError> {
        let mut result = record.outcome.clone().ok_or_else(|| ApiError::new("reconciliation_required", "recovery", "durable admission has no terminal outcome").effects(Effects::unknown()))?;
        // Result JSON survives. Artifacts and app handles do not become durable
        // merely because their references occur in a durable result.
        result["hostCallEvidence"] = record.recovery_evidence();
        result["persistence"] = json!({"durable":true,"referencedArtifactsAndHandlesMayBeUnavailable":true,"automaticReplay":false});
        Ok(result)
    }

    fn durable_record<'a>(state: &'a State, caller: &Caller, id: &str) -> Result<Option<&'a super::journal::Record>, ApiError> {
        caller.require(&["execution.read"])?;
        if caller.execution.is_some() { return Ok(None); }
        Ok(state.journal.as_ref().and_then(|journal| journal.by_id(id, &caller.scope, &caller.actor)))
    }

    /// Check durable retries before starting an app session. Admission repeats
    /// this check under its lock, so simultaneous retries cannot race it.
    pub fn replay(&self, caller: &Caller, req: &Value, trusted: bool, retry: Option<&str>) -> Result<Option<Value>, ApiError> {
        let envelope = Self::envelope(req, trusted)?;
        let binding = Self::durable_binding(caller, req["idempotencyKey"].as_str().unwrap_or(""), retry);
        let state = self.state.lock().unwrap();
        self.replay_locked(&state, caller, &binding, &envelope)
    }

    fn replay_locked(&self, state: &State, caller: &Caller, binding: &str, envelope: &str) -> Result<Option<Value>, ApiError> {
        let Some(journal) = &state.journal else { return Ok(None) };
        caller.require(&["execution.read"])?;
        if caller.execution.is_some() { return Err(ApiError::new("capability_denied", "authorization", "programs cannot inspect executions")); }
        let record = journal.by_binding(binding, &canon::sha256_hex(envelope.as_bytes()))
            .map_err(|e| ApiError::new("idempotency_conflict", "admission", if e == "idempotency_conflict" { KEY_REUSED.to_string() } else { e }))?;
        let Some(record) = record else { return Ok(None) };
        if let Some(exec) = state.execs.get(&record.admission.execution_id) {
            let service = self.service.upgrade().ok_or_else(|| ApiError::new("host_stopping", "lookup", "the service is stopping"))?;
            return Ok(Some(exec.status(&service.ops.of_execution(&exec.id))));
        }
        Ok(Some(Self::stored_status(record)))
    }

    pub async fn shutdown(&self) {
        {
            for execution in self.state.lock().unwrap().execs.values() {
                if !execution.terminal() {
                    execution.cancel.store(true, Ordering::Relaxed);
                    if let Some(wake) = &execution.wake { let _ = wake.try_send(Wake::Stop); }
                }
            }
        }
        // Let supervisors reap their child processes before the CLI runtime
        // exits; merely setting a flag can otherwise orphan a computing worker.
        let deadline = Instant::now() + Duration::from_secs(5);
        while Instant::now() < deadline {
            if self.state.lock().unwrap().execs.values().all(Exec::terminal) { break; }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    }

    fn sweep(st: &mut State) {
        let now = Instant::now();
        let gone: Vec<String> = st.execs.values().filter(|e| e.retain_until.is_some_and(|t| t <= now)).map(|e| e.id.clone()).collect();
        for id in &gone {
            st.execs.remove(id);
        }
        st.bindings.retain(|_, e| !gone.contains(e));
    }

    pub fn submit(&self, caller: &Caller, req: &Value) -> Result<Value, ApiError> {
        self.submit_as(caller, req, false)
    }

    /// `trusted`: the MCP's own `run` — the program gets the local
    /// caller's whole authority over documents and every app tool, but never
    /// the right to start or inspect executions. Otherwise the requested
    /// grants are intersected with code mode's policy.
    pub fn submit_as(&self, caller: &Caller, req: &Value, trusted: bool) -> Result<Value, ApiError> {
        self.admit(caller, req, trusted, None, None)
    }

    /// The host's own policy: a trusted submission whose limits the HOST sets
    /// (they may exceed the defaults a client can only lower). The test-mcp
    /// runner's script mode, whose gate scripts run up to an hour and drive
    /// hundreds of tool calls.
    pub fn submit_with_limits(&self, caller: &Caller, req: &Value, limits: Limits) -> Result<Value, ApiError> {
        self.admit(caller, req, true, Some(limits), None)
    }

    /// Drop a terminal execution now instead of at its retention deadline,
    /// with the artifacts it made: a host that has read the result and plays
    /// hundreds of programs in one process (the test-mcp runner) would
    /// otherwise reach `MAX_RETAINED`.
    pub fn forget(&self, id: &str) {
        let mut st = self.state.lock().unwrap();
        if st.execs.get(id).is_some_and(Exec::terminal) {
            st.execs.remove(id);
            st.bindings.retain(|_, e| e != id);
            if let Some(service) = self.service.upgrade() {
                service.artifacts.drop_execution(id);
            }
        }
    }

    pub fn submit_with_retry(&self, caller: &Caller, req: &Value, trusted: bool, retry: Option<&str>) -> Result<Value, ApiError> {
        self.admit(caller, req, trusted, None, retry)
    }

    fn admit(&self, caller: &Caller, req: &Value, trusted: bool, host_limits: Option<Limits>, retry: Option<&str>) -> Result<Value, ApiError> {
        // A program is JavaScript and nothing else: the field that once chose
        // a language is refused by name, before a key is bound.
        if req.get("language").is_some() {
            return Err(ApiError::new("invalid_arguments", "validation", "`language` is no longer a field: a program is JavaScript, a plain script body"));
        }
        reject_unknown(req, &["manifest", "source", "initialDocuments", "requestedCapabilities", "limits", "idempotencyKey"])?;
        let key_text = req.get("idempotencyKey").and_then(Value::as_str).ok_or_else(|| ApiError::new("invalid_arguments", "validation", "idempotencyKey is required (cad_issue_key with purpose execution)"))?;
        let envelope = Self::envelope(req, trusted)?;
        let service = self.service.upgrade().ok_or_else(|| ApiError::new("host_stopping", "admission", "the service is stopping"))?;
        let mut st = self.state.lock().unwrap();
        Self::sweep(&mut st);
        let durable_binding = Self::durable_binding(caller, key_text, retry);
        if let Some(status) = self.replay_locked(&st, caller, &durable_binding, &envelope)? { return Ok(status); }
        let key = keys::verify(key_text, &caller.scope, Purpose::Execution)?;
        let binding = (caller.scope.clone(), key.nonce.clone());
        if let Some(id) = st.bindings.get(&binding).cloned() {
            caller.require(&["execution.read"])?;
            let e = &st.execs[&id];
            if e.envelope != envelope {
                return Err(ApiError::new("idempotency_conflict", "admission", KEY_REUSED).exec(&id));
            }
            let ops = service.ops.of_execution(&id);
            return Ok(e.status(&ops));
        }
        if key.expired() {
            return Err(ApiError::new("idempotency_expired", "admission", "the key's first-admission window has closed").effects(Effects::unknown()));
        }
        caller.require(&["code.execute", "execution.read"])?;
        let manifest = req.get("manifest").cloned().unwrap_or(Value::Null);
        service.catalogue.check_manifest(&manifest)?;
        let limits = match host_limits {
            Some(limits) => limits,
            None => Limits::lowered(req.get("limits"))?,
        };
        if req.get("initialDocuments").map_or(0, |v| v.to_string().len()) as u64 > limits.input_bytes {
            return Err(ApiError::new("resource_limit", "validation", "initialDocuments exceeds inputBytes"));
        }
        let source = req.get("source").and_then(Value::as_str).ok_or_else(|| ApiError::new("invalid_arguments", "validation", "source is required"))?.to_string();
        if source.len() as u64 > limits.source_bytes {
            return Err(ApiError::new("resource_limit", "validation", format!("source is larger than {} bytes", limits.source_bytes)));
        }
        let mut initial = Vec::new();
        for c in req.get("initialDocuments").and_then(Value::as_array).cloned().unwrap_or_default() {
            initial.push(wire::document_context(&c)?);
        }
        let (grants, capabilities) = if trusted {
            let names: Vec<String> = super::ops::CAPABILITIES
                .iter()
                .filter(|n| !matches!(**n, "code.execute" | "execution.read" | "execution.cancel"))
                .map(|n| n.to_string())
                .collect();
            let listed = Value::Array(names.iter().map(|n| json!({ "name": n })).collect());
            (Grants { names, documents: None, created_documents: true, document_grants: None, created_capabilities: vec![] }, listed)
        } else {
            effective_grants(req.get("requestedCapabilities").unwrap_or(&json!([])), &initial)?
        };
        let active = st.execs.values().filter(|e| !e.terminal());
        let (total, scoped) = active.fold((0, 0), |(t, s), e| (t + 1, s + usize::from(e.scope == caller.scope)));
        if total >= MAX_ACTIVE || scoped >= MAX_ACTIVE_PER_SCOPE || st.execs.len() >= MAX_RETAINED {
            // Stalled programs hold slots they will not give back for minutes:
            // halt them, and the retry this refusal asks for finds the slots free.
            let halted = self.service.upgrade().map(|service| Self::halt_stalled(&mut st, &service)).unwrap_or_default();
            let message = if halted.is_empty() {
                "too many executions are running; retry the same key shortly".to_string()
            } else {
                format!("too many executions are running; halted {} stalled (no call into the app for {} s): {}; retry the same key shortly",
                    halted.len(), STALL_RECLAIM.as_secs(), halted.join(", "))
            };
            return Err(ApiError::new("overloaded", "admission", message));
        }
        let id = wire::mint("exec");
        let cancel = Arc::new(AtomicBool::new(false));
        let (wake_tx, wake_rx) = mpsc::sync_channel(32);
        let exec = Exec {
            effects_possible: false,
            id: id.clone(),
            scope: caller.scope.clone(),
            actor: caller.actor.clone(),
            envelope: envelope.clone(),
            manifest: manifest.clone(),
            accepted_at: Instant::now(),
            updated_at: Instant::now(),
            key_deadline: key.deadline,
            state: "queued",
            sequence: 1,
            capabilities,
            task_form_supported: trusted && super::inputs::task_form_supported(),
            input: None,
            limits,
            cancel: cancel.clone(),
            wake: Some(wake_tx.clone()),
            result: None,
            retain_until: None,
            last_activity: Instant::now(),
            open_calls: Vec::new(),
        };
        let status = exec.status(&[]);
        if let Some(journal) = &mut st.journal {
            journal.admit(super::journal::Admission { binding: durable_binding, submission: canon::sha256_hex(envelope.as_bytes()),
                execution_id:id.clone(),scope:caller.scope.clone(),actor:caller.actor.clone(),status:status.clone(),bridge_evidence:true,
                key_scope:(caller.key_scope != "local").then(|| caller.key_scope.clone()) })
                .map_err(|e| ApiError::new("persistence_failed", "admission", e).exec(&id).effects(Effects::unknown()))?;
        }
        service.artifacts.set_execution_budget(&id, limits.artifact_count, limits.artifact_bytes);
        st.execs.insert(id.clone(), exec);
        st.bindings.insert(binding, id.clone());
        drop(st);
        self.log.lock().unwrap().begin(&caller.key_scope, &id, &source, &wire::timestamp(Instant::now()));

        let program_caller = Caller { scope: caller.scope.clone(), actor: caller.actor.clone(), execution: Some(id.clone()), grants, key_scope: caller.key_scope.clone() };
        // The granted names are all a worker is told of the SDK.
        let names = service.script_names(&program_caller);
        let about = service.script_about(&program_caller);
        let runtime = tokio::runtime::Handle::current();
        let (bridge_tx, bridge_rx) = tokio::sync::mpsc::channel::<BridgeCall>(limits.outstanding_host_calls as usize);
        runtime.spawn(dispatch(service.clone(), program_caller, bridge_rx, wake_tx.clone()));
        let svc = service.clone();
        let exec_id = id.clone();
        let spawned = std::thread::Builder::new()
            .name(format!("brep-code-{}", &id[id.len() - 6..]))
            .spawn(move || {
                let outcome = realm(&svc, &exec_id, names, about, source, limits, cancel, bridge_tx, wake_tx, wake_rx);
                svc.code.finish(&svc, &exec_id, outcome);
            });
        if let Err(error) = spawned {
            self.finish(&service, &id, Outcome { result: Err(ApiError::new("internal_error", "admission", error.to_string())), logs: vec![] });
            return Err(ApiError::new("internal_error", "admission", error.to_string()).exec(&id));
        }
        Ok(status)
    }

    fn set_state(&self, id: &str, state: &'static str) {
        if let Some(e) = self.state.lock().unwrap().execs.get_mut(id) {
            let state = if e.input.is_some() { "input_required" } else { state };
            if !e.terminal() && e.state != state {
                e.state = state;
                e.updated_at = Instant::now();
                e.sequence += 1;
            }
        }
    }

    fn finish(&self, service: &CadService, id: &str, outcome: Outcome) {
        let ops = service.ops.of_execution(id);
        let pending: Vec<Value> = ops.iter().filter(|o| !matches!(o["state"].as_str(), Some("succeeded" | "failed" | "cancelled"))).map(|o| o["operationId"].clone()).collect();
        let (state, output, mut error) = match outcome.result {
            Ok(v) => ("succeeded", Some(v), None),
            Err(e) => (if e.code == "cancelled" { "cancelled" } else { "failed" }, None, Some(e)),
        };
        // Success requires every accepted operation to be terminal: unawaited
        // work is a failed execution that names it, never a hidden success.
        let (mut state, mut output) = if state == "succeeded" && !pending.is_empty() {
            error = Some(ApiError::new("invalid_arguments", "execution", format!("the program returned with {} accepted operation(s) still running; await them (sdk.operations.result with wait_ms)", pending.len())));
            ("failed", None)
        } else {
            (state, output)
        };
        let mut st = self.state.lock().unwrap();
        let Some(e) = st.execs.get_mut(id) else { return };
        if let Some(input) = e.input.take() {
            let _ = input.reply.send(super::inputs::Resolution::Cancelled);
            if state == "succeeded" {
                state = "failed"; output = None;
                error = Some(ApiError::new("invalid_arguments", "execution", "the program returned with an input request still pending; await sdk.inputs.exportOptions"));
            }
        }
        // Script failure is not a rollback. Raw tool calls and accepted operations
        // may have committed before the worker failed or lost its reply.
        if e.effects_possible {
            if let Some(error) = &mut error { error.effects = Effects::unknown(); error.retry = "inspect_then_new_submission"; }
        }
        service.event("execution_terminal", Some(id), Some(state), error.as_ref().map(|e| e.code), None);
        let now = Instant::now();
        e.state = state;
        e.updated_at = now;
        e.sequence += 1;
        e.wake = None;
        e.retain_until = Some((now + super::ops::RETENTION).max(e.key_deadline));
        let log = if outcome.logs.is_empty() {
            Value::Null
        } else {
            service
                .artifacts
                .create(super::artifacts::Owner { scope: e.scope.clone(), execution: Some(id.to_string()) }, "text/plain", outcome.logs.join("\n").into_bytes())
                .unwrap_or(Value::Null)
        };
        e.result = Some(json!({
            "executionId": id,
            "state": state,
            "sequence": e.sequence.to_string(),
            "finishedAt": wire::timestamp(now),
            "output": output,
            "error": error.map(|x| x.exec(id).to_json()),
            "operations": ops,
            "pendingOperationIds": pending,
            "artifacts": service.artifacts.owned_by(&e.scope, id),
            "logArtifact": log,
            "retainUntil": e.retain_until.map(wire::timestamp),
        }));
        {
            // The session log keeps the finished program; a failed one's
            // reply lists the writes it completed, so an agent repeats only
            // what is not there (MCP-049).
            let mut log = self.log.lock().unwrap();
            let result = e.result.as_mut().unwrap();
            if state != "succeeded" {
                let writes = log.writes(id);
                if !writes.is_empty() { result["writes"] = Value::Array(writes); }
            }
            log.finish(id, state, &result["output"], &result["error"], &outcome.logs.join("\n"), result["finishedAt"].as_str().unwrap_or_default());
        }
        let result = e.result.clone().unwrap();
        if let Some(journal) = &mut st.journal {
            if let Err(error) = journal.finish(id, result) {
                let e = st.execs.get_mut(id).unwrap();
                e.state = "failed";
                let result = e.result.as_mut().unwrap();
                result["state"] = json!("failed");
                result["error"] = ApiError::new("persistence_failed", "completion", error).effects(Effects::unknown()).exec(id).to_json();
                result["output"] = Value::Null;
            }
        }
    }

    fn lookup<'a>(st: &'a mut State, caller: &Caller, id: &str) -> Result<&'a mut Exec, ApiError> {
        caller.require(&["execution.read"])?;
        match wire::handle_shape("exec", id) {
            wire::HandleShape::Current => {}
            wire::HandleShape::OtherEpoch => return Err(ApiError::new("handle_epoch_mismatch", "lookup", "the execution is from an earlier run of the server").effects(Effects::unknown())),
            wire::HandleShape::Malformed => return Err(ApiError::new("invalid_arguments", "validation", "executionId is not an execution handle")),
        }
        Self::sweep(st);
        let unknown = || ApiError::new("execution_unknown", "lookup", "no retained execution has that id").effects(Effects::unknown());
        let e = st.execs.get_mut(id).ok_or_else(unknown)?;
        if e.scope != caller.scope || e.actor != caller.actor || caller.execution.is_some() {
            return Err(unknown());
        }
        Ok(e)
    }

    /// Halt every running program stalled for [`STALL_RECLAIM`]; their ids.
    fn halt_stalled(st: &mut State, service: &CadService) -> Vec<String> {
        let now = Instant::now();
        let mut halted = Vec::new();
        for e in st.execs.values_mut() {
            if e.terminal() || e.cancel.load(Ordering::Relaxed) || now.duration_since(e.last_activity) < STALL_RECLAIM {
                continue;
            }
            Self::request_stop(e, service);
            halted.push(e.id.clone());
        }
        halted
    }

    /// Ask a running program to stop (`run`'s halt; the admission reclaim).
    fn request_stop(e: &mut Exec, service: &CadService) {
        if e.cancel.swap(true, Ordering::Relaxed) {
            return;
        }
        if let Some(mut input) = e.input.take() {
            let resolution = input.form.cancel(Instant::now()).clone();
            let _ = input.reply.send(resolution);
        }
        e.updated_at = Instant::now();
        e.sequence += 1;
        service.event("cancel_requested", Some(e.id.as_str()), Some(e.state), None, Some(e.sequence));
        if let Some(w) = &e.wake {
            let _ = w.try_send(Wake::Stop); // the atomic flag remains authoritative when the mailbox is full
        }
    }

    /// A call of execution `caller.execution` into the app began.
    fn call_began(&self, caller: &Caller, call: u64, path: &str) {
        let Some(id) = caller.execution.as_deref() else { return };
        if let Some(e) = self.state.lock().unwrap().execs.get_mut(id) {
            e.last_activity = Instant::now();
            e.open_calls.push((call, path.to_string()));
        }
    }

    /// A call of execution `caller.execution` into the app answered.
    fn call_ended(&self, caller: &Caller, call: u64) {
        let Some(id) = caller.execution.as_deref() else { return };
        if let Some(e) = self.state.lock().unwrap().execs.get_mut(id) {
            e.last_activity = Instant::now();
            e.open_calls.retain(|(c, _)| *c != call);
        }
    }

    /// Every program running in this server, whoever started it: the probe
    /// for a stuck one (halt it with `run({executionId, halt: true})`).
    pub fn running(&self) -> Vec<Value> {
        let now = Instant::now();
        let st = self.state.lock().unwrap();
        let mut rows: Vec<&Exec> = st.execs.values().filter(|e| !e.terminal()).collect();
        rows.sort_by_key(|e| e.accepted_at);
        rows.into_iter().map(|e| json!({
            "executionId": e.id,
            "state": e.state,
            "runningMs": now.duration_since(e.accepted_at).as_millis() as u64,
            "idleMs": now.duration_since(e.last_activity).as_millis() as u64,
            "waitingOn": e.open_calls.iter().map(|(_, path)| path.clone()).collect::<Vec<_>>(),
            "haltRequested": e.cancel.load(Ordering::Relaxed),
        })).collect()
    }

    pub fn status(&self, caller: &Caller, req: &Value) -> Result<Value, ApiError> {
        reject_unknown(req, &["executionId"])?;
        let id = req.get("executionId").and_then(Value::as_str).unwrap_or_default();
        let service = self.service.upgrade().ok_or_else(|| ApiError::new("host_stopping", "lookup", "the service is stopping"))?;
        let mut st = self.state.lock().unwrap();
        Self::sweep(&mut st);
        if !st.execs.contains_key(id) {
            if let Some(record) = Self::durable_record(&st, caller, id)? { return Ok(Self::stored_status(record)); }
        }
        let e = Self::lookup(&mut st, caller, id)?;
        // A terminal status is the immutable snapshot taken when it ended.
        if let Some(r) = &e.result {
            let mut s = e.status(r["operations"].as_array().map(Vec::as_slice).unwrap_or(&[]));
            s["pendingOperations"] = r["pendingOperationIds"].clone();
            return Ok(s);
        }
        let ops = service.ops.of_execution(id);
        Ok(e.status(&ops))
    }

    pub fn result(&self, caller: &Caller, req: &Value) -> Result<Value, ApiError> {
        reject_unknown(req, &["executionId"])?;
        let id = req.get("executionId").and_then(Value::as_str).unwrap_or_default();
        let mut st = self.state.lock().unwrap();
        Self::sweep(&mut st);
        if !st.execs.contains_key(id) {
            if let Some(record) = Self::durable_record(&st, caller, id)? { return Self::stored_result(record); }
        }
        let e = Self::lookup(&mut st, caller, id)?;
        e.result.clone().ok_or_else(|| ApiError::new("not_ready", "lookup", format!("the execution is {}", e.state)).exec(id))
    }

    /// Execution-only cancellation: closes the bridge and stops the program
    /// at its next interrupt check. It never cancels accepted operations.
    pub fn cancel(&self, caller: &Caller, req: &Value) -> Result<Value, ApiError> {
        reject_unknown(req, &["executionId"])?;
        caller.require(&["execution.cancel"])?;
        let id = req.get("executionId").and_then(Value::as_str).unwrap_or_default();
        let service = self.service.upgrade().ok_or_else(|| ApiError::new("host_stopping", "lookup", "the service is stopping"))?;
        let mut st = self.state.lock().unwrap();
        Self::sweep(&mut st);
        if !st.execs.contains_key(id) {
            if let Some(record) = Self::durable_record(&st, caller, id)? { return Ok(Self::stored_status(record)); }
        }
        let e = Self::lookup(&mut st, caller, id)?;
        if e.terminal() {
            drop(st);
            return self.status(caller, req);
        }
        Self::request_stop(e, &service);
        let ops = service.ops.of_execution(id);
        Ok(e.status(&ops))
    }

    /// Exposes only the requests owned by an externally addressable execution.
    pub(crate) fn input_requests(&self, caller: &Caller, id: &str) -> Result<rmcp::model::InputRequests, ApiError> {
        let mut state = self.state.lock().unwrap();
        let e = Self::lookup(&mut state, caller, id)?;
        Self::expire_input(e, Instant::now());
        match &mut e.input {
            Some(input) => input.form.input_requests(Instant::now()).map_err(|message| ApiError::new("internal_error", "input", message)),
            None => Ok(Default::default()),
        }
    }

    fn expire_input(e: &mut Exec, now: Instant) {
        let resolved = e.input.as_mut().and_then(|input| input.form.resolution(now).cloned());
        if let Some(resolved) = resolved {
            let input = e.input.take().unwrap();
            let _ = input.reply.send(resolved);
            e.state = "waiting"; e.updated_at = now; e.sequence += 1;
        }
    }

    pub(crate) fn update_input(&self, caller: &Caller, id: &str, responses: &rmcp::model::InputResponses) -> Result<(), ApiError> {
        let mut state = self.state.lock().unwrap();
        let e = Self::lookup(&mut state, caller, id)?;
        Self::expire_input(e, Instant::now());
        if e.cancel.load(Ordering::Relaxed) || e.terminal() || responses.len() != 1 {
            return Err(ApiError::new("invalid_arguments", "input", "update requires exactly one outstanding input request on a live execution"));
        }
        let input = e.input.as_mut().ok_or_else(|| ApiError::new("invalid_arguments", "input", "execution has no outstanding input request"))?;
        let (request_id, response) = responses.iter().next().unwrap();
        let resolved = input.form.respond(request_id, response, Instant::now())
            .map_err(|message| ApiError::new("invalid_arguments", "input", message))?.clone();
        let input = e.input.take().unwrap();
        let _ = input.reply.send(resolved);
        e.state = "waiting"; e.updated_at = Instant::now(); e.sequence += 1;
        Ok(())
    }

    pub(crate) async fn export_options(&self, caller: &Caller, request: &Value) -> Result<Value, ApiError> {
        use super::inputs::{ExportForm, PendingExport, Resolution};
        let invalid = |message| ApiError::new("invalid_arguments", "input", message);
        let service = self.service.upgrade().ok_or_else(|| invalid("service is stopping".into()))?;
        let descriptor = service.describe(&["document.export".into()]).await?;
        let formats = descriptor["methods"][0]["inputSchema"]["properties"]["format"]["enum"].as_array()
            .ok_or_else(|| invalid("export format catalogue is unavailable".into()))?
            .iter().map(|value| value.as_str().map(str::to_owned).ok_or_else(|| invalid("invalid export format catalogue".into())))
            .collect::<Result<Vec<_>, _>>()?;
        let form = ExportForm::new(request, formats).map_err(invalid)?;
        if let Some(options) = form.complete() { return Ok(json!({"format":options.format,"path":options.path})); }
        let id = caller.execution.as_deref().ok_or_else(|| invalid("exportOptions requires a script execution".into()))?;
        let (mut receiver, deadline) = {
            let mut state = self.state.lock().unwrap();
            let e = state.execs.get_mut(id).filter(|e| e.scope == caller.scope && e.actor == caller.actor)
                .ok_or_else(|| invalid("execution is unavailable".into()))?;
            if !e.task_form_supported {
                return Err(ApiError::new("input_required", "input", "Supply format and path explicitly, or start the program with wait_ms: 0 from a client supporting modern Tasks and form elicitation to request missing export options"));
            }
            if e.terminal() || e.cancel.load(Ordering::Relaxed) || e.input.is_some() {
                return Err(invalid("execution is terminal, cancelled or already waiting for input".into()));
            }
            let now = Instant::now();
            let pending = PendingExport::new(wire::mint("input"), form, now, e.accepted_at + Duration::from_millis(e.limits.wall_ms)).map_err(invalid)?;
            let deadline = pending.deadline();
            let (reply, receiver) = tokio::sync::oneshot::channel();
            e.input = Some(InputWaiter { form: pending, reply });
            e.state = "input_required"; e.updated_at = now; e.sequence += 1;
            (receiver, deadline)
        };
        let result = tokio::select! {
            result = &mut receiver => result,
            _ = tokio::time::sleep_until(tokio::time::Instant::from_std(deadline)) => {
                {
                    let mut state = self.state.lock().unwrap();
                    if let Some(e) = state.execs.get_mut(id) { Self::expire_input(e, Instant::now()); }
                }
                receiver.await
            }
        };
        match result.unwrap_or(Resolution::Cancelled) {
            Resolution::Accepted(options) => Ok(json!({"format":options.format,"path":options.path})),
            Resolution::Declined => Err(ApiError::new("input_declined", "input", "export choices were declined; no export was performed")),
            Resolution::Cancelled => Err(ApiError::new("cancelled", "input", "export input was cancelled; no export was performed")),
            Resolution::Expired => Err(ApiError::new("input_expired", "input", "export input expired; supply format and path explicitly or start a new request")),
        }
    }
}

/// What the realm thread hands back.
struct Outcome {
    result: Result<Value, ApiError>,
    logs: Vec<String>,
}

/// The bridge's host side: each call is served on the tokio runtime under
/// the execution's narrowed caller, and its reply is posted to the realm's
/// mailbox as owned JSON.
async fn dispatch(service: Arc<CadService>, caller: Caller, mut rx: tokio::sync::mpsc::Receiver<BridgeCall>, wake: mpsc::SyncSender<Wake>) {
    while let Some(call) = rx.recv().await {
        let service = service.clone();
        let caller = caller.clone();
        let wake = wake.clone();
        // The execution is the client: its calls keep their order in the
        // app's queue, and another execution's need not wait behind them.
        let client = caller.execution.as_deref().map(crate::host::client_of);
        tokio::spawn(crate::host::with_client(client, async move {
            let id = call.call;
            // The ledger keeps the call's path and bounded arguments, taken
            // before the body moves into the call.
            let path: String = call.method.chars().take(128).collect();
            let args = crate::session_log::bounded(&call.body, crate::session_log::CALL_ARGS);
            service.code.call_began(&caller, id, &path);
            let body = serve_recorded(service.clone(), caller.clone(), call).await;
            service.code.call_ended(&caller, id);
            let known = service.code.writes.lock().unwrap().get(&path).copied();
            let write = match known {
                Some(write) => write,
                None => match service.script_writes(&path).await {
                    Some(write) => {
                        let mut memo = service.code.writes.lock().unwrap();
                        if memo.len() < 4096 { memo.insert(path.clone(), write); }
                        write
                    }
                    None => false,
                },
            };
            // A large reply (a mesh, a scene) is a read: the ledger needs only
            // whether it succeeded, not a second parse of megabytes.
            let reply = match body.as_ref() {
                Ok(s) if s.len() > 256 << 10 => json!({ "ok": s.starts_with("{\"ok\":true") }),
                Ok(s) => serde_json::from_str::<Value>(s).unwrap_or_else(|_| json!({ "ok": false })),
                Err(_) => json!({ "ok": false, "error": { "code": "host_call_failed" } }),
            };
            service.code.note_call(&caller, crate::session_log::Call::observed(&path, &args, &reply, write));
            // A realm that has gone away simply never reads this.
            let mut reply = Wake::Reply { call: id, body };
            loop {
                match wake.try_send(reply) {
                    Ok(()) => break,
                    Err(mpsc::TrySendError::Full(value)) => {
                        reply = value;
                        tokio::time::sleep(Duration::from_millis(5)).await;
                    }
                    Err(mpsc::TrySendError::Disconnected(_)) => {
                        service.event("late_reply_discarded", None, None, None, None);
                        break;
                    }
                }
            }
        }));
    }
}

/// Journal IO runs off the async executor. Once admitted, a host call may
/// finish after cancellation; its reply is still recorded as an observation.
async fn serve_recorded(service: Arc<CadService>, caller: Caller, call: BridgeCall) -> Result<String, String> {
    if !service.code.persistent() {
        return serve(&service, &caller, &call.method, call.body).await;
    }
    // Persist only a name this caller may call, never arbitrary worker-controlled text.
    let method = if service.script_known(&caller, &call.method).await { call.method.clone() } else { "unknown".into() };
    let recording_service = service.clone(); let recording_caller = caller.clone(); let call_id = call.call;
    tokio::task::spawn_blocking(move || recording_service.code.start_host_call(&recording_caller, call_id, &method))
        .await.map_err(|_| "host-call admission recorder failed")??;
    let body = serve(&service, &caller, &call.method, call.body).await;
    let completion = call_observation(&body);
    tokio::task::spawn_blocking(move || service.code.finish_host_call(&caller, call_id, completion))
        .await.map_err(|_| "host-call completion recorder failed; effects unknown")??;
    body
}

fn call_observation(body: &Result<String, String>) -> super::journal::CallCompletion {
    let value = body.as_ref().ok().and_then(|s| serde_json::from_str::<Value>(s).ok());
    let ok = value.as_ref().and_then(|v| v["ok"].as_bool());
    let operation = value.as_ref().and_then(|v| {
        let observation = if ok == Some(true) { &v["value"] } else { &v["error"] };
        let id = observation["operationId"].as_str()?;
        if !id.is_ascii() || wire::handle_shape("op", id) == wire::HandleShape::Malformed { return None; }
        let state = observation["state"].as_str().filter(|s| matches!(*s, "queued" | "running" | "evaluating" | "committing" | "succeeded" | "failed" | "cancelled")).map(str::to_owned);
        let effects = observation["effects"]["disposition"].as_str().filter(|s| matches!(*s, "none" | "committed" | "unknown" | "partial")).map(str::to_owned);
        Some(super::journal::OperationObservation { operation_id:id.into(),state,effects })
    });
    let code = value.as_ref().filter(|_| ok == Some(false)).and_then(|v| v["error"]["code"].as_str())
        .filter(|c| super::journal::error_code_shape(c)).map(str::to_owned);
    super::journal::CallCompletion {reply_received:body.is_ok(),ok,operation,code}
}

/// One script call, `sdk.<method>(body)`: a registry tool's own handler or a
/// service function (`cad::surface`), under the execution's narrowed caller.
/// The answer is the service's `{ok, value}` or `{ok: false, error}` record
/// as JSON text, which the worker's host relays as the call's reply.
async fn serve(service: &CadService, caller: &Caller, method: &str, body: Value) -> Result<String, String> {
    Ok(wire::respond(service.script_call(caller, method, body).await).to_string())
}

/// A retry key sent again with different code. Agents reuse descriptive
/// keys (`bracket-inspect-1`) across tasks; the benchmark's baseline saw 12
/// such refusals whose whole message was the code (MCP-048, 2026-12-02).
pub const KEY_REUSED: &str = "this key was already used with a different program. A key names ONE program, so that sending the same code with it again recovers that program's result (until 10 minutes after it finishes). Send this program with a fresh random key such as a UUID, or with no key";

/// The hidden argument a host binary starts ITSELF with to be a code
/// worker: every shipped app is one executable, so it is its own worker.
pub const WORKER_FLAG: &str = "--brep-code-worker";

static SELF_WORKER: AtomicBool = AtomicBool::new(false);

/// Call first thing in a host binary's `main`. Started with [`WORKER_FLAG`],
/// this process IS a code worker: it runs the execution and answers true
/// (return from `main`). Otherwise it registers this executable as the
/// worker the code-mode host spawns, and answers false.
pub fn worker_entry() -> bool {
    if std::env::args().nth(1).as_deref() == Some(WORKER_FLAG) {
        brep_script_core::worker::main();
        return true;
    }
    SELF_WORKER.store(true, Ordering::Relaxed);
    false
}

/// The executable a code worker is spawned from (with [`WORKER_FLAG`]):
/// `BREP_CODE_WORKER` (any binary that calls [`worker_entry`]), else this
/// process's own executable when its `main` called [`worker_entry`].
fn worker_path() -> Option<std::path::PathBuf> {
    if let Some(p) = std::env::var_os("BREP_CODE_WORKER").map(std::path::PathBuf::from).filter(|p| p.is_file()) {
        return Some(p);
    }
    if SELF_WORKER.load(Ordering::Relaxed) {
        return std::env::current_exe().ok();
    }
    None
}

/// The worker's CPU time and resident memory, from `/proc` (Linux).
/// `None` where the platform does not say — then only the halt and the wall
/// deadline bound the worker.
fn usage(pid: u32) -> Option<(Duration, u64)> {
    let stat = std::fs::read_to_string(format!("/proc/{pid}/stat")).ok()?;
    let fields: Vec<&str> = stat.rsplit(')').next()?.split_whitespace().collect();
    let ticks = |i: usize| fields.get(i).and_then(|v| v.parse::<u64>().ok());
    let cpu = Duration::from_millis((ticks(11)? + ticks(12)?) * 10);
    let status = std::fs::read_to_string(format!("/proc/{pid}/status")).ok()?;
    let rss = status.lines().find(|l| l.starts_with("VmRSS:"))?.split_whitespace().nth(1)?.parse::<u64>().ok()? * 1024;
    Some((cpu, rss))
}

/// A host call's reply on the wire, `{call, ok, value}` or `{call, ok: false,
/// error}`: the service's `{ok, …}` record (JSON object text) with the call's
/// id in front, spliced rather than parsed again (a reply can be megabytes).
fn reply_line(call: u64, response: &str) -> String {
    match response.strip_prefix('{') {
        Some(rest) if rest.len() > 1 => format!("{{\"call\":{call},{rest}"),
        _ => format!("{{\"call\":{call},\"ok\":false,\"error\":{}}}", ApiError::new("internal_error", "execution", "the host's reply was not a response record").to_json()),
    }
}

#[allow(clippy::too_many_arguments)]
fn realm(
    service: &CadService,
    id: &str,
    names: Vec<String>,
    about: Value,
    source: String,
    limits: Limits,
    cancel: Arc<AtomicBool>,
    bridge: tokio::sync::mpsc::Sender<BridgeCall>,
    wake_tx: mpsc::SyncSender<Wake>,
    wake: mpsc::Receiver<Wake>,
) -> Outcome {
    let wall_deadline = Instant::now() + Duration::from_millis(limits.wall_ms);
    let fail = |e: ApiError| Outcome { result: Err(e), logs: vec![] };
    let Some(exe) = worker_path() else {
        return fail(ApiError::new("internal_error", "execution", "this host cannot start a code worker: its main did not call cad::code::worker_entry (or set BREP_CODE_WORKER)"));
    };
    let mut child = match std::process::Command::new(&exe)
        .arg(WORKER_FLAG)
        .env_clear()
        .stdin(std::process::Stdio::piped())
        .stdout(std::process::Stdio::piped())
        .stderr(std::process::Stdio::null())
        .spawn()
    {
        Ok(c) => c,
        Err(e) => return fail(ApiError::new("internal_error", "execution", format!("the code worker did not start: {e}"))),
    };
    let pid = child.id();
    let mut stdin = child.stdin.take().expect("piped");
    let stdout = child.stdout.take().expect("piped");
    // Pipe writes must never run on the supervisor: a worker doing compute
    // need not read stdin, but its deadline and halt must still be enforced.
    let (write_tx, write_rx) = mpsc::sync_channel::<String>(8);
    let writer = std::thread::spawn(move || {
        while let Ok(line) = write_rx.recv() {
            if writeln!(stdin, "{line}").and_then(|()| stdin.flush()).is_err() { break; }
        }
    });
    let reader = {
        let tx = wake_tx.clone();
        std::thread::spawn(move || {
            let mut input = std::io::BufReader::new(stdout);
            loop {
                let mut line = String::new();
                let read = std::io::Read::take(&mut input, (2 << 20) + 1).read_line(&mut line);
                if !matches!(read, Ok(n) if n > 0) { break; }
                if line.len() > 2 << 20 || !line.ends_with('\n') { break; }
                if tx.send(Wake::Line(line)).is_err() { break; }
            }
            let _ = tx.send(Wake::Eof);
        })
    };
    // All a worker is told: the names it may call (with what each does, for
    // its "did you mean"), its limits, the program.
    let start = json!({ "names": names, "about": about, "limits": limits.to_json(), "source": source });
    if write_tx.try_send(start.to_string()).is_err() {
        let _ = child.kill();
        let _ = child.wait();
        return fail(ApiError::new("internal_error", "execution", "the code worker closed its input"));
    }
    service.code.set_state(id, "running");

    let mut logs: Vec<String> = Vec::new();
    let (mut log_bytes, mut truncated) = (0usize, false);
    let mut outstanding: HashMap<u64, usize> = HashMap::new();
    let mut in_flight_bytes = 0u64;
    let kill = |child: &mut std::process::Child| {
        let _ = child.kill();
        let _ = child.wait();
    };
    let result = loop {
        let w = match wake.recv_timeout(Duration::from_millis(20)) {
            Ok(w) => Some(w),
            Err(mpsc::RecvTimeoutError::Timeout) => None,
            Err(mpsc::RecvTimeoutError::Disconnected) => break Err(ApiError::new("internal_error", "execution", "the host bridge closed")),
        };
        // The host's own checks, every turn: halt, wall, CPU, memory.
        if matches!(w, Some(Wake::Stop)) || cancel.load(Ordering::Relaxed) {
            kill(&mut child);
            break Err(ApiError::new("cancelled", "execution", "the execution was halted; its accepted operations continue"));
        }
        if Instant::now() > wall_deadline {
            kill(&mut child);
            break Err(ApiError::new("deadline_exceeded", "execution", format!("the execution ran longer than {} ms", limits.wall_ms)));
        }
        if let Some((cpu, rss)) = usage(pid) {
            if cpu > Duration::from_millis(limits.js_cpu_ms) {
                kill(&mut child);
                break Err(ApiError::new("resource_limit", "execution", format!("the program used more than {} ms of JS compute", limits.js_cpu_ms)));
            }
            if rss > limits.js_heap_bytes {
                kill(&mut child);
                break Err(ApiError::new("resource_limit", "execution", format!("out of memory: the program's worker passed {} bytes", limits.js_heap_bytes)));
            }
        }
        let Some(w) = w else { continue };
        match w {
            Wake::Line(line) => {
                let Ok(msg) = serde_json::from_str::<Value>(&line) else { continue };
                if let Some(text) = msg.get("log").and_then(Value::as_str) {
                    let text = wire::bounded(text.to_string(), 2048);
                    if log_bytes + text.len() <= limits.log_bytes as usize {
                        log_bytes += text.len();
                        logs.push(text);
                    } else if !truncated {
                        truncated = true;
                        logs.push("[console output truncated at the log limit]".into());
                    }
                } else if let Some(done) = msg.get("done") {
                    let _ = child.wait();
                    break match done.get("ok") {
                        Some(v) if v.to_string().len() as u64 > limits.result_bytes => {
                            Err(ApiError::new("resource_limit", "execution", format!("the program's result is larger than {} bytes", limits.result_bytes)))
                        }
                        Some(v) => Ok(v.clone()),
                        None => {
                            let code = done["error"]["code"].as_str().unwrap_or("script_failed");
                            let code = match code {
                                "compile_failed" => "compile_failed",
                                "invalid_arguments" => "invalid_arguments",
                                "job_failed" => "job_failed",
                                "internal_error" => "internal_error",
                                "resource_limit" => "resource_limit",
                                _ => "script_failed",
                            };
                            let phase = if code == "compile_failed" { "compilation" } else { "execution" };
                            Err(ApiError::new(code, phase, wire::sanitize(done["error"]["message"].as_str().unwrap_or("the program failed"))))
                        }
                    };
                } else if let (Some(call), Some(method)) = (msg.get("call").and_then(Value::as_u64), msg.get("method").and_then(Value::as_str)) {
                    // The bridge's bounds, before the host sees the call. A
                    // call is measured as the message that carried it.
                    let size = line.trim_end().len();
                    let refusal = if size > 1 << 20 {
                        Some("a host message may be at most 1 MiB")
                    } else if in_flight_bytes + size as u64 > limits.bridge_bytes {
                        Some("the bridge's resident payload limit is reached")
                    } else if outstanding.len() as u64 >= limits.outstanding_host_calls {
                        Some("too many host calls are outstanding")
                    } else {
                        None
                    };
                    let refused = match refusal {
                        Some(why) => Some(ApiError::new("resource_limit", "execution", why)),
                        None => match bridge.try_send(BridgeCall { call, method: method.to_string(), body: msg.get("body").cloned().unwrap_or_else(|| json!({})) }) {
                            Ok(()) => {
                                // Mark before consuming a terminal worker message: queued
                                // host work can outlive that worker and its response.
                                if super::surface::effects_possible(method) {
                                    if let Some(execution) = service.code.state.lock().unwrap().execs.get_mut(id) {
                                        execution.effects_possible = true;
                                    }
                                }
                                outstanding.insert(call, size);
                                in_flight_bytes += size as u64;
                                None
                            }
                            Err(_) => Some(ApiError::new("resource_limit", "execution", "the host bridge is full")),
                        },
                    };
                    if let Some(error) = refused {
                        if write_tx.try_send(reply_line(call, &wire::fail(&error).to_string())).is_err() {
                            break Err(ApiError::new("resource_limit", "execution", "worker reply queue is full"));
                        }
                    } else if outstanding.len() == 1 {
                        service.code.set_state(id, "waiting");
                    }
                }
            }
            Wake::Reply { call, body } => {
                if let Some(sent) = outstanding.remove(&call) {
                    in_flight_bytes = in_flight_bytes.saturating_sub(sent as u64);
                }
                let body = body.unwrap_or_else(|e| wire::fail(&ApiError::new("internal_error", "execution", e)).to_string());
                if body.len() as u64 > limits.bridge_bytes || write_tx.try_send(reply_line(call, &body)).is_err() {
                    break Err(ApiError::new("resource_limit", "execution", "worker reply exceeds the bridge budget or its queue is full"));
                }
                service.code.set_state(id, "running");
            }
            Wake::Eof => {
                let status = child.wait().ok();
                break Err(ApiError::new("internal_error", "execution", format!("the code worker ended without an answer ({status:?})")));
            }
            Wake::Stop => unreachable!("handled above"),
        }
    };
    // The bridge closes first: unaccepted calls are dropped, accepted
    // operations stay the service's; a late reply lands in a mailbox nobody reads.
    drop(bridge);
    kill(&mut child);
    drop(write_tx);
    drop(wake);
    let _ = writer.join();
    let _ = reader.join();
    Outcome { result, logs }
}

