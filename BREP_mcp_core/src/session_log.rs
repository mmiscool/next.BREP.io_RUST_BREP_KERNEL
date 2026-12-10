//! The session log a program can read (MCP-049): each finished `run` of a
//! caller's key scope, verbatim and bounded, with a ledger of its host calls.
//! In memory only (D1(a)): nothing here reaches the disk, and it is gone with
//! the process (natively) or the page (WebMCP). The opt-in disk log (D1(b))
//! is not built.
//!
//! The boundary is the key scope ([`crate::cad::ops::Caller::key_scope`] on
//! the native server, the page load in WebMCP): an agent with its own token
//! reads only its own programs. A program reads FINISHED executions only; it
//! never sees one still running, its own included.
//!
//! Shared by the native server and the page, so it holds no clock: hosts
//! pass their own timestamps.
use crate::script_sdk::ServiceEntry;
use crate::sdk_search::{self, Doc, Field};
use serde_json::{json, Value};
use std::collections::{HashMap, VecDeque};

/// Finished executions kept per key scope, newest last.
pub const PER_SCOPE: usize = 256;
/// Bytes kept per key scope (records as JSON), oldest dropped first.
pub const SCOPE_BYTES: usize = 16 << 20;
/// Key scopes kept at once: a legacy session id is the client's choice, so
/// scopes are bounded too; the least recently written goes first.
pub const SCOPES: usize = 64;
/// One call's arguments, as JSON text; larger ones are cut and marked.
pub const CALL_ARGS: usize = 8 << 10;
/// An execution's output, error and log, each as JSON text.
pub const RESULT_BYTES: usize = 64 << 10;
/// Calls kept per execution; later ones are counted, not kept.
pub const CALLS: usize = 1024;

/// How to read the programs `sdk({})`'s session block lists.
pub const HOT_READ: &str = "a finished run's code, calls and result: sdk.runs.read({executionId}) in a program; a running one: run({executionId}); older runs: sdk.runs.list";

/// One host call of an execution.
#[derive(Debug, Clone)]
pub struct Call {
    /// `<namespace>.<action>`, as the program called it.
    pub path: String,
    pub args: Value,
    pub ok: bool,
    /// A failed call's error class.
    pub code: Option<String>,
    pub operation_id: Option<String>,
    /// Whether the action can change a document or a file (not read-only).
    pub write: bool,
    /// The documents it named or changed: `{documentId, beforeRevision?,
    /// afterRevision?}` as its reply's effects say, else as its context named.
    pub documents: Vec<Value>,
    /// The features a successful `features.*` or `history.*` write named:
    /// the `id` it was given or answered, a rename's `new`, each committed
    /// item of a batch. What links a feature to the program that made or
    /// changed it (`sdk.runs.list({feature})`).
    pub features: Vec<String>,
}

/// Executions in the `sdk({})` overview's `session` block, and the documents
/// each line names.
pub const HOT: usize = 5;
const HOT_DOCUMENTS: usize = 4;

/// Feature ids kept per call, and the longest one kept.
pub const FEATURES: usize = 64;
const FEATURE_CHARS: usize = 128;

fn named_features(path: &str, args: &Value, value: &Value) -> Vec<String> {
    let mut ids: Vec<String> = Vec::new();
    if !(path.starts_with("features.") || path.starts_with("history.")) { return ids; }
    // A batch answers `items` (each with `committed`) once it has run, and
    // always `ids`, the ids it gave; those count only when nothing says the
    // batch failed or was rolled back.
    let committed: Vec<&Value> = match value["items"].as_array() {
        Some(items) => items.iter().filter(|i| i["committed"].as_bool() != Some(false)).map(|i| &i["id"]).collect(),
        None if value["success"] != false && value["rolledBack"] != true => value["ids"].as_array().into_iter().flatten().collect(),
        None => Vec::new(),
    };
    for id in [&args["id"], &args["new"], &value["id"]].into_iter().chain(committed).filter_map(Value::as_str) {
        if id.is_empty() || id.chars().count() > FEATURE_CHARS || ids.len() >= FEATURES { continue; }
        if !ids.iter().any(|x| x == id) { ids.push(id.to_string()); }
    }
    ids
}

impl Call {
    /// A call as a host saw it: `reply` is the service's `{ok, value}` or
    /// `{ok: false, error}`.
    pub fn observed(path: &str, args: &Value, reply: &Value, write: bool) -> Call {
        let ok = reply["ok"].as_bool() == Some(true);
        let body = if ok { &reply["value"] } else { &reply["error"] };
        let code = (!ok).then(|| body["code"].as_str().unwrap_or("unknown").to_string());
        let operation_id = body["operationId"].as_str().map(str::to_string);
        let mut documents: Vec<Value> = body["effects"]["documents"].as_array().cloned().unwrap_or_default();
        if documents.is_empty() {
            for context in [&args["context"], &body["context"]] {
                if let Some(id) = context["documentId"].as_str() {
                    if !documents.iter().any(|d| d["documentId"] == id) {
                        documents.push(json!({ "documentId": id, "beforeRevision": context["expectedRevision"] }));
                    }
                }
            }
        }
        let features = if ok && write { named_features(path, args, body) } else { Vec::new() };
        Call { path: path.to_string(), args: bounded(args, CALL_ARGS), ok, code, operation_id, write, documents, features }
    }

    fn to_json(&self, index: usize) -> Value {
        json!({ "call": index, "path": self.path, "args": self.args, "ok": self.ok, "code": self.code, "operationId": self.operation_id, "write": self.write, "documents": self.documents, "features": self.features })
    }
}

/// `value` as is when its JSON text fits `max` bytes, else
/// `{truncated: true, bytes, text}` with the text cut on a char boundary.
pub fn bounded(value: &Value, max: usize) -> Value {
    let text = value.to_string();
    if text.len() <= max { return value.clone(); }
    let mut end = max;
    while !text.is_char_boundary(end) { end -= 1; }
    json!({ "truncated": true, "bytes": text.len(), "text": &text[..end] })
}

fn bounded_text(text: &str, max: usize) -> String {
    if text.len() <= max { return text.to_string(); }
    let mut end = max;
    while !text.is_char_boundary(end) { end -= 1; }
    format!("{}… [cut: {} bytes]", &text[..end], text.len())
}

#[derive(Debug, Clone)]
struct Record {
    execution_id: String,
    state: String,
    source: String,
    started_at: String,
    finished_at: String,
    output: Value,
    error: Value,
    log: String,
    calls: Vec<Call>,
    calls_dropped: usize,
    bytes: usize,
}

impl Record {
    fn first_error(&self) -> Option<&str> {
        self.error["code"].as_str().or_else(|| self.calls.iter().find_map(|c| c.code.as_deref()))
    }
    fn documents(&self) -> Vec<String> {
        let mut ids: Vec<String> = Vec::new();
        for id in self.calls.iter().flat_map(|c| c.documents.iter().filter_map(|d| d["documentId"].as_str())) {
            if !ids.iter().any(|x| x == id) { ids.push(id.to_string()); }
        }
        ids
    }
    fn features(&self) -> Vec<&str> {
        let mut ids: Vec<&str> = Vec::new();
        for id in self.calls.iter().flat_map(|c| c.features.iter()) {
            if ids.len() < FEATURES && !ids.contains(&id.as_str()) { ids.push(id); }
        }
        ids
    }
    /// The `sdk({})` overview's one line: what happened and where, no output
    /// (a result read here instead of from the document is how a stale
    /// answer gets trusted).
    fn hot_line(&self) -> Value {
        let mut documents = self.documents();
        documents.truncate(HOT_DOCUMENTS);
        json!({ "executionId": self.execution_id, "state": self.state, "firstErrorCode": self.first_error(), "documents": documents })
    }
    fn line(&self) -> Value {
        json!({
            "executionId": self.execution_id, "state": self.state, "startedAt": self.started_at, "finishedAt": self.finished_at,
            "firstErrorCode": self.first_error(), "documents": self.documents(), "features": self.features(),
            "calls": self.calls.len() + self.calls_dropped, "writes": self.calls.iter().filter(|c| c.write && c.ok).count(),
        })
    }
}

struct Running {
    scope: String,
    record: Record,
}

#[derive(Default)]
struct Scope {
    records: VecDeque<Record>,
    bytes: usize,
    touched: u64,
}

/// Every key scope's finished executions, and the ones still running.
#[derive(Default)]
pub struct SessionLog {
    scopes: HashMap<String, Scope>,
    running: HashMap<String, Running>,
    clock: u64,
}

impl SessionLog {
    pub fn new() -> Self { Self::default() }

    /// Execution `id` of key scope `scope` was admitted with `source`.
    pub fn begin(&mut self, scope: &str, id: &str, source: &str, at: &str) {
        let record = Record {
            execution_id: id.into(), state: "running".into(), source: bounded_text(source, RESULT_BYTES), started_at: at.into(),
            finished_at: String::new(), output: Value::Null, error: Value::Null, log: String::new(), calls: Vec::new(), calls_dropped: 0, bytes: 0,
        };
        // A host that never finishes executions must not grow this forever.
        if self.running.len() >= SCOPES * 4 {
            if let Some(old) = self.running.iter().min_by(|a, b| a.1.record.started_at.cmp(&b.1.record.started_at)).map(|(k, _)| k.clone()) {
                self.running.remove(&old);
            }
        }
        self.running.insert(id.into(), Running { scope: scope.into(), record });
    }

    /// One host call of running execution `id`.
    pub fn call(&mut self, id: &str, call: Call) {
        if let Some(r) = self.running.get_mut(id) {
            if r.record.calls.len() < CALLS { r.record.calls.push(call) } else { r.record.calls_dropped += 1 }
        }
    }

    /// The writes running or finished execution `id` completed: `{call,
    /// path, operationId, documents}`, what a failed `run` reply lists so an
    /// agent repeats only what was not committed.
    pub fn writes(&self, id: &str) -> Vec<Value> {
        let record = self.running.get(id).map(|r| &r.record).or_else(|| self.scopes.values().flat_map(|s| s.records.iter()).find(|r| r.execution_id == id));
        record.map_or_else(Vec::new, |r| {
            r.calls.iter().enumerate().filter(|(_, c)| c.write && c.ok)
                .map(|(i, c)| json!({ "call": i, "path": c.path, "operationId": c.operation_id, "documents": c.documents })).collect()
        })
    }

    /// Execution `id` ended in `state`; it becomes readable by its scope.
    pub fn finish(&mut self, id: &str, state: &str, output: &Value, error: &Value, log: &str, at: &str) {
        let Some(Running { scope, mut record }) = self.running.remove(id) else { return };
        record.state = state.into();
        record.finished_at = at.into();
        record.output = bounded(output, RESULT_BYTES);
        record.error = bounded(error, RESULT_BYTES);
        record.log = bounded_text(log, RESULT_BYTES);
        record.bytes = record.source.len() + record.log.len() + record.output.to_string().len() + record.error.to_string().len()
            + record.calls.iter().map(|c| c.path.len() + c.args.to_string().len() + 128).sum::<usize>();
        self.clock += 1;
        if !self.scopes.contains_key(&scope) && self.scopes.len() >= SCOPES {
            if let Some(old) = self.scopes.iter().min_by_key(|(_, s)| s.touched).map(|(k, _)| k.clone()) {
                self.scopes.remove(&old);
            }
        }
        let s = self.scopes.entry(scope).or_default();
        s.touched = self.clock;
        s.bytes += record.bytes;
        s.records.push_back(record);
        while s.records.len() > PER_SCOPE || (s.bytes > SCOPE_BYTES && s.records.len() > 1) {
            let old = s.records.pop_front().unwrap();
            s.bytes -= old.bytes;
        }
    }

    fn records(&self, scope: &str) -> impl DoubleEndedIterator<Item = &Record> {
        self.scopes.get(scope).into_iter().flat_map(|s| s.records.iter())
    }

    /// The `session` block of `sdk({})` for `scope`: its last [`HOT`]
    /// executions, the running ones first, then the finished newest first;
    /// `None` when it has none. Nothing here is another scope's.
    pub fn hot(&self, scope: &str) -> Option<Value> {
        let mut running: Vec<&Record> = self.running.values().filter(|r| r.scope == scope).map(|r| &r.record).collect();
        running.sort_by(|a, b| b.started_at.cmp(&a.started_at));
        let runs: Vec<Value> = running.into_iter().chain(self.records(scope).rev()).take(HOT).map(Record::hot_line).collect();
        (!runs.is_empty()).then(|| json!({
            "runs": runs,
            "read": HOT_READ,
        }))
    }

    /// `sdk.runs.list({limit?, cursor?, state?, feature?})`: newest first.
    pub fn executions(&self, scope: &str, args: &Value) -> Result<Value, String> {
        only(args, &["limit", "cursor", "state", "feature"])?;
        let limit = args.get("limit").map_or(Ok(20), |v| v.as_u64().filter(|n| (1..=100).contains(n)).ok_or("limit is 1 to 100"))? as usize;
        let skip = match args.get("cursor") {
            None | Some(Value::Null) => 0,
            Some(c) => c.as_str().and_then(|c| c.parse::<usize>().ok()).ok_or("cursor is a nextCursor this function answered")?,
        };
        let state = match args.get("state") {
            None | Some(Value::Null) => None,
            Some(s) => Some(s.as_str().filter(|s| matches!(*s, "succeeded" | "failed" | "cancelled")).ok_or("state is succeeded, failed or cancelled")?),
        };
        let feature = match args.get("feature") {
            None | Some(Value::Null) => None,
            Some(f) => Some(f.as_str().filter(|f| !f.is_empty()).ok_or("feature is a feature id, such as E3")?),
        };
        let all: Vec<&Record> = self.records(scope).rev()
            .filter(|r| state.is_none_or(|s| r.state == s))
            .filter(|r| feature.is_none_or(|f| r.calls.iter().any(|c| c.features.iter().any(|x| x == f))))
            .collect();
        let page: Vec<Value> = all.iter().skip(skip).take(limit).map(|r| r.line()).collect();
        let next = (skip + limit < all.len()).then(|| (skip + limit).to_string());
        Ok(json!({ "runs": page, "nextCursor": next }))
    }

    /// `sdk.runs.read({executionId, calls?})`: the full record; `calls:
    /// false` leaves the ledger out.
    pub fn read(&self, scope: &str, args: &Value) -> Result<Value, String> {
        only(args, &["executionId", "calls"])?;
        let id = args.get("executionId").and_then(Value::as_str).ok_or("executionId is required")?;
        let with_calls = args.get("calls").map_or(Ok(true), |v| v.as_bool().ok_or("calls is true or false"))?;
        let Some(r) = self.records(scope).find(|r| r.execution_id == id) else {
            let running = self.running.get(id).is_some_and(|x| x.scope == scope);
            return Err(if running {
                format!("{id} has not finished; the session log holds finished executions only")
            } else {
                format!("no finished execution {id} in this session's log (it holds this caller's last {PER_SCOPE}; list them with sdk.runs.list)")
            });
        };
        let mut value = r.line();
        value["source"] = json!(r.source);
        value["output"] = r.output.clone();
        value["error"] = r.error.clone();
        value["logText"] = json!(r.log);
        value["callsDropped"] = json!(r.calls_dropped);
        value["writes"] = json!(r.calls.iter().enumerate().filter(|(_, c)| c.write && c.ok).map(|(i, _)| i).collect::<Vec<_>>());
        if with_calls { value["ledger"] = Value::Array(r.calls.iter().enumerate().map(|(i, c)| c.to_json(i)).collect()); }
        Ok(value)
    }

    /// `sdk.runs.search({query, limit?})`: the `sdk` search's ranking over
    /// each execution's call paths, error and source, with a snippet.
    pub fn search(&self, scope: &str, args: &Value) -> Result<Value, String> {
        only(args, &["query", "limit"])?;
        let query = args.get("query").and_then(Value::as_str).filter(|q| !q.trim().is_empty()).ok_or("query is required")?;
        let limit = args.get("limit").map_or(Ok(10), |v| v.as_u64().filter(|n| (1..=50).contains(n)).ok_or("limit is 1 to 50"))? as usize;
        let records: Vec<&Record> = self.records(scope).collect();
        let errors: Vec<String> = records.iter().map(|r| {
            let mut text = r.error["message"].as_str().map(str::to_string).unwrap_or_else(|| if r.error.is_null() { String::new() } else { r.error.to_string() });
            for c in r.calls.iter().filter(|c| !c.ok) { text.push(' '); text.push_str(c.code.as_deref().unwrap_or_default()); }
            text
        }).collect();
        let docs: Vec<Doc> = records.iter().zip(&errors).map(|(r, error)| Doc { fields: vec![
            (Field::Path, r.calls.iter().map(|c| c.path.as_str()).collect::<Vec<_>>().join(" ").into()),
            (Field::Summary, error.as_str().into()),
            (Field::Description, r.source.as_str().into()),
        ] }).collect();
        let hits: Vec<Value> = sdk_search::rank(&docs, query).into_iter().take(limit).map(|hit| {
            let r = records[hit.doc];
            let (text, call): (&str, Option<usize>) = match hit.field {
                Field::Path => {
                    let call = r.calls.iter().position(|c| sdk_search::snippet(&c.path, query, 80).is_some());
                    (call.map_or("", |i| r.calls[i].path.as_str()), call)
                }
                Field::Summary => (errors[hit.doc].as_str(), r.calls.iter().position(|c| !c.ok)),
                _ => (r.source.as_str(), None),
            };
            let field = match hit.field { Field::Path => "calls", Field::Summary => "error", _ => "source" };
            json!({ "executionId": r.execution_id, "state": r.state, "finishedAt": r.finished_at, "field": field, "call": call, "snippet": sdk_search::snippet(text, query, 120) })
        }).collect();
        Ok(json!({ "hits": hits }))
    }

    /// One `sdk.runs.<action>` for key scope `scope`.
    pub fn answer(&self, scope: &str, action: &str, args: &Value) -> Result<Value, String> {
        match action {
            "list" => self.executions(scope, args),
            "read" => self.read(scope, args),
            "search" => self.search(scope, args),
            _ => Err(format!("sdk.runs.{action} does not exist")),
        }
    }
}

fn only(args: &Value, allowed: &[&str]) -> Result<(), String> {
    let obj = args.as_object().ok_or("the argument is an object")?;
    match obj.keys().find(|k| !allowed.contains(&k.as_str())) {
        Some(k) => Err(format!("unknown field `{k}`; it takes {{{}}}", allowed.join(", "))),
        None => Ok(()),
    }
}

/// The capability a program needs to read its session's log.
pub const GRANT: &str = "runs.read";

/// The `sdk.runs.*` functions, as both hosts list them. `method` is
/// `session.<action>`.
pub fn entries() -> Vec<ServiceEntry> {
    let text = || json!({ "type": "string" });
    let nullable = |s: Value| json!({ "anyOf": [s, { "type": "null" }] });
    let line = json!({ "type": "object", "properties": {
        "executionId": text(), "state": { "enum": ["succeeded", "failed", "cancelled"] }, "startedAt": text(), "finishedAt": text(),
        "firstErrorCode": nullable(text()), "documents": { "type": "array", "items": text() },
        "features": { "type": "array", "items": text(), "maxItems": FEATURES },
        "calls": { "type": "integer", "minimum": 0 }, "writes": { "type": "integer", "minimum": 0 } },
        "required": ["executionId", "state", "startedAt", "finishedAt", "firstErrorCode", "documents", "features", "calls", "writes"] });
    let call = json!({ "type": "object", "properties": {
        "call": { "type": "integer", "minimum": 0 }, "path": text(), "args": {}, "ok": { "type": "boolean" }, "code": nullable(text()),
        "operationId": nullable(text()), "write": { "type": "boolean" }, "documents": { "type": "array", "items": { "type": "object" } },
        "features": { "type": "array", "items": text(), "maxItems": FEATURES } },
        "required": ["call", "path", "args", "ok", "code", "operationId", "write", "documents", "features"] });
    let mut record = line.clone();
    for (k, v) in [("source", text()), ("output", json!({})), ("error", json!({})), ("logText", text()),
        ("callsDropped", json!({ "type": "integer", "minimum": 0 })), ("writes", json!({ "type": "array", "items": { "type": "integer" } })),
        ("ledger", json!({ "type": "array", "items": call }))] {
        record["properties"][k] = v;
    }
    record["required"] = json!(["executionId", "state", "startedAt", "finishedAt", "firstErrorCode", "documents", "features", "calls", "source", "output", "error", "logText", "callsDropped", "writes"]);
    let entry = |action: &'static str, method: &'static str, doc: &str, input: Value, output: Value| ServiceEntry {
        namespace: "runs", action, method, doc: doc.into(), input_schema: input, output_schema: output, grants: vec![GRANT], read_only: true, destructive: false,
    };
    vec![
        entry("list", "runs.list",
            "List this caller's finished programs (`run` executions), newest first: id, state, first error code, documents touched, features written (added, changed, renamed or deleted by a features.* or history.* call), call and write counts. Only finished ones; this program itself is not listed. `state` filters; `feature` (an id from history.listing, such as E3) answers the programs that wrote that feature; page with `nextCursor`.",
            json!({ "type": "object", "properties": { "limit": { "type": "integer", "minimum": 1, "maximum": 100 }, "cursor": text(), "state": { "enum": ["succeeded", "failed", "cancelled"] }, "feature": text() }, "additionalProperties": false }),
            json!({ "type": "object", "properties": { "runs": { "type": "array", "items": line }, "nextCursor": nullable(text()) }, "required": ["runs", "nextCursor"] })),
        entry("read", "runs.read",
            "Read one of this caller's finished programs: its source, output or error, log, and the ledger of every sdk call it made (path, arguments, ok, error code, operationId, documents, features). `writes` lists the calls that changed something and succeeded: after a failure, repeat only what is not there. `calls: false` leaves the ledger out.",
            json!({ "type": "object", "properties": { "executionId": text(), "calls": { "type": "boolean" } }, "required": ["executionId"], "additionalProperties": false }),
            record),
        entry("search", "runs.search",
            "Search this caller's finished programs by words in their sdk calls, errors and source (the sdk search's ranking): each hit names the executionId, the field and call that matched, and a snippet. Then read it with sdk.runs.read.",
            json!({ "type": "object", "properties": { "query": text(), "limit": { "type": "integer", "minimum": 1, "maximum": 50 } }, "required": ["query"], "additionalProperties": false }),
            json!({ "type": "object", "properties": { "hits": { "type": "array", "items": { "type": "object", "properties": {
                "executionId": text(), "state": text(), "finishedAt": text(), "field": { "enum": ["calls", "error", "source"] }, "call": nullable(json!({ "type": "integer" })), "snippet": nullable(text()) },
                "required": ["executionId", "state", "finishedAt", "field", "call", "snippet"] } } }, "required": ["hits"] })),
    ]
}

