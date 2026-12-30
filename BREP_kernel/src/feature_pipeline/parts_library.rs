//! The per-document PARTS LIBRARY.
//!
//! Each unique part is stored ONCE per document: `{ sourceKey, sourceSignature,
//! document (the embedded full sub-part history JSON), snapshot (the io/snapshot
//! exact-BREP payload) }`, keyed by a document-unique part name. ACOMP instance
//! features (`features/assembly_component.rs`) reference entries by name and
//! carry NO payload of their own.
//!
//! # Residency and round-trip
//!
//! The library is KERNEL-RESIDENT state (thread-local, like the history cache):
//! it is seeded through [`ingest`] (the `partsLibrary` block of a history
//! request) or [`install_parts_library`] (the app → runner channel), mutated
//! through [`add_part_to_library`] / [`refresh_library_entry`], and serialized
//! for SAVE via [`parts_library_json`] — save must serialize THIS, never echo
//! the loaded block, or healed snapshots and refreshes are lost. It clears
//! with `clear_history_cache` (document-switch semantics).
//!
//! Ingest rule (stale request blocks must never undo kernel-side state): a
//! RESIDENT entry always wins — a request echoing the block the document
//! LOADED with predates any heal/refresh, so the block only FILLS names
//! missing from the store.
//!
//! # Two seeding doors, and why they differ
//!
//! [`ingest`] is fill-only because it is fed by a *possibly stale echo*. The
//! app's history runner runs OFF the caller's thread (a native thread or a
//! browser worker), so it owns a SEPARATE store that must be kept in step with
//! the app's — and re-sending the whole block on every run is what made a
//! large assembly freeze the browser UI (each run stringified megabytes of
//! payload on the main thread). The app therefore sends the library only when
//! it CHANGES, over [`install_parts_library`], which is a *replace by content
//! identity*: it may drop and replace, not merely fill. Two guards keep that
//! safe — [`parts_library_revision`] tells the sender when to re-send, and
//! [`missing_library_parts`] lets the receiver refuse a run whose parts it
//! cannot resolve (the orphan GC below can drop entries the sender still
//! believes are resident).
//!
//! # Orphan GC
//!
//! At the end of every `execute_history` run, entries whose part name is
//! referenced by NO ACOMP feature in the request are dropped — orphaned
//! payloads never accumulate in the file. (The insert flow must therefore add
//! the ACOMP feature to the history before triggering another rebuild.)
//!
//! # Isolated sub-part execution
//!
//! [`rebuild_snapshot`] executes an embedded part document HEADLESSLY to
//! (re)produce its snapshot — the [`add_part_to_library`] insert path and the
//! ACOMP self-heal lane. It deliberately does NOT recurse into
//! `execute_history`: the history cache's `retain(request_ids)` prologue would
//! free every PARENT feature's cached handles mid-run. Instead it walks the
//! sub-document's features through `execute_feature` with a local scene,
//! brackets the scene-metadata store (the sub-part's un-namespaced records must
//! never touch the parent document's), pushes the sub-document's OWN
//! `partsLibrary` as the active library (parent and child libraries are
//! independent), and frees every handle it registered before returning.

use serde::{Deserialize, Serialize};
use std::cell::RefCell;
use std::collections::BTreeMap;

use crate::feature_pipeline::component::NestedConstraint;
use crate::feature_pipeline::{
    scene_metadata, sheet_metal, Env, FeatureDescriptor, HistoryRequest,
    PortRecord, SceneMap,
};
use crate::BrepSolid;
use wasm_bindgen::prelude::*;

// ===========================================================================
// The entry + the resident stores
// ===========================================================================

/// One unique part payload. `dirty` is RESIDENT-ONLY state: set by
/// [`refresh_library_entry`] (edit-in-context / update-components) when the
/// new document builds differently, it forces the ACOMP self-heal lane on the
/// next run even with a readable snapshot, and clears when the heal rewrites
/// the snapshot.
///
/// An entry the app cannot read (a newer shape, or damage) is still an entry:
/// see [`Self::unreadable`]. It never makes the library around it unreadable.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(remote = "Self")]
pub struct PartsLibraryEntry {
    #[serde(rename = "sourceKey", default)]
    pub source_key: String,
    #[serde(rename = "sourceSignature", default)]
    pub source_signature: String,
    /// The embedded full sub-part history JSON — the durable source the
    /// self-heal lane re-executes when the snapshot cache fails.
    #[serde(default)]
    pub document: serde_json::Value,
    /// The evaluated part as an `io/snapshot` payload (the fast lane).
    #[serde(default)]
    pub snapshot: String,
    /// The kernel build that produced `snapshot` ([`kernel_source_stamp`]).
    ///
    /// A snapshot is a CACHE of evaluated geometry, and it is only as current as
    /// the code that evaluated it. Before this stamp an entry was served for as
    /// long as it decoded, so a document kept the geometry of whichever kernel
    /// first inserted the part, whatever the kernel had learned since: the
    /// `AssemblyTest` fixture decoded 1859.122725 where a rebuild of its own
    /// document gives 1859.151146, and the stale body failed the shell
    /// vector-area bar at 4.7x. An entry whose stamp differs from the running
    /// build — including one with no stamp — is rebuilt by the ACOMP lane.
    /// Carried beside the snapshot rather than inside the `BREPSNAP` container,
    /// whose layout is a durable format (see `io/snapshot.rs`).
    #[serde(rename = "snapshotProducer", default, skip_serializing_if = "String::is_empty")]
    pub snapshot_producer: String,
    /// The part's harness ports (part-local id -> record, part-local pose),
    /// captured from the same run as the snapshot. Derived like the snapshot:
    /// an entry whose document declares a PORT but carries none is healed.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub ports: BTreeMap<String, PortRecord>,
    #[serde(skip)]
    pub dirty: bool,
    /// The statuses of the part's own assembly constraints and of every
    /// sub-assembly below it, from the run that made `snapshot` (see
    /// `NestedConstraint`). `None` means no run has happened in this session:
    /// the rows are not saved, so an entry whose document carries constraints
    /// is rebuilt once after a load (`needs_constraint_rows`) — the parent
    /// must report how its sub-assembly's mates ended, not assume they solved.
    #[serde(skip)]
    pub nested_constraints: Option<Vec<NestedConstraint>>,
    /// The solved occurrence poses of the same run, part-local frame (see
    /// [`crate::feature_pipeline::ComponentRecord::nested_poses`]); kept and
    /// cleared with `nested_constraints`.
    #[serde(skip)]
    pub nested_poses: BTreeMap<String, crate::AffineTransform>,
    /// `nested_constraints` and `nested_poses` as SAVED beside the snapshot
    /// (`SavedRows`): a loaded entry adopts them only under the snapshot's
    /// own rule, so reopening a saved assembly takes the snapshot lane instead
    /// of rebuilding every sub-assembly with mates to learn its rows again.
    #[serde(rename = "nestedRows", default, skip_serializing_if = "Option::is_none")]
    pub nested_rows: Option<SavedRows>,
    /// Stable content hash of `document`, precomputed at insert/refresh/ingest
    /// so the per-feature cache hook never re-hashes a large document.
    #[serde(skip)]
    pub doc_hash: u64,
    /// Why this entry could not be read, when it could not. `document` then
    /// holds the WHOLE stored entry as it was, and that is what is written
    /// out again: the store keeps it, its name stays taken, nothing replaces
    /// or collects it, and its instances fail saying why.
    #[serde(skip)]
    pub unreadable: Option<String>,
}

impl Serialize for PartsLibraryEntry {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        if self.unreadable.is_some() {
            return Serialize::serialize(&self.document, serializer);
        }
        // The derived one (`remote = "Self"`): an inherent function.
        Self::serialize(self, serializer)
    }
}

impl<'de> Deserialize<'de> for PartsLibraryEntry {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let stored = <serde_json::Value as Deserialize>::deserialize(deserializer)?;
        if let Some(reason) = unreadable_library_entry(&stored) {
            return Ok(Self { document: stored, unreadable: Some(reason), ..Self::default() });
        }
        Self::deserialize(stored).map_err(serde::de::Error::custom)
    }
}

/// Why `stored`, one value of a saved `partsLibrary`, cannot be read as an
/// entry; `None` when it can. The part's document and snapshot, megabytes in
/// a large assembly, are looked at in place and not copied.
pub fn unreadable_library_entry(stored: &serde_json::Value) -> Option<String> {
    let Some(entry) = stored.as_object() else {
        return Some("it is not a parts-library entry".into());
    };
    // An entry without a document is an old, readable form: its snapshot alone.
    let none = |key: &str| entry.get(key).is_none_or(|value| value.is_null() || value.as_str() == Some(""));
    if none("document") && none("snapshot") {
        return Some("it holds neither a part document nor a snapshot".into());
    }
    if entry.get("document").is_some_and(|document| !document.is_object() && !document.is_null()) {
        return Some("its document is not a part document".into());
    }
    if entry.get("document").and_then(|document| document.get("features")).is_some_and(|features| !features.is_array()) {
        return Some("the features of its document are not a list".into());
    }
    if entry.get("snapshot").is_some_and(|snapshot| !snapshot.is_string()) {
        return Some("its snapshot is not text".into());
    }
    let rest = entry
        .iter()
        .filter(|(key, _)| !matches!(key.as_str(), "document" | "snapshot"))
        .map(|(key, value)| (key.as_str(), value));
    let rest = serde::de::value::MapDeserializer::<_, serde_json::Error>::new(rest);
    PartsLibraryEntry::deserialize(rest).err().map(|error| error.to_string())
}

/// What a person reads where `what` of a model cannot be read.
pub fn unreadable_sentence(what: &str, many: bool) -> String {
    let (was, is, it, kept) = if many { ("were", "are", "them", "They are kept as they are") } else { ("was", "is", "it", "It is kept as it is") };
    format!("{what} of this model {was} made with a newer version of the app (or {is} damaged). {kept}; update the app to change {it}.")
}

/// What a person reads where a part of the library cannot be read.
pub fn unreadable_part_sentence(part_name: &str) -> String {
    format!(
        "The part '{part_name}' of this model was made with a newer version of the app (or is damaged). \
         It is kept as it is; update the app to use it."
    )
}

/// The constraint rows and solved poses of the run that made an entry's
/// snapshot, saved with it. Valid exactly when the snapshot is: the same
/// `producer` (the kernel build that ran it, as `snapshot_producer`) and the
/// same `document` (the stable hash, hex, of the entry's document then). An
/// entry whose document was edited since, or that a different build snapshot,
/// rebuilds as before. Additive and defaulted: an older file has none and
/// rebuilds once, as before; an older build ignores the field.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct SavedRows {
    /// Warnings about stale descendants baked into this same snapshot.
    #[serde(default, rename = "snapshotWarnings", skip_serializing_if = "Vec::is_empty")]
    pub snapshot_warnings: Vec<String>,
    pub producer: String,
    pub document: String,
    #[serde(default)]
    pub constraints: Vec<NestedConstraint>,
    /// Occurrence path -> part-local pose, row-major 4x4, each element as
    /// its IEEE bits in hex: the parse here is not round-trip exact
    /// (`serde_json` without `float_roundtrip` can land a 17-digit value one
    /// ulp off), and a pose must come back bit for bit.
    #[serde(default)]
    pub poses: BTreeMap<String, Vec<String>>,
}

pub(super) fn document_stamp(document: &serde_json::Value) -> String {
    format!("{:016x}", stable_json_hash(document))
}

impl PartsLibraryEntry {
    /// The rows of the run that just made this entry's snapshot, to save.
    pub(super) fn save_rows(&mut self) {
        // A metadata-only refresh keeps the same snapshot and its warnings.
        let warnings = self.nested_rows.take().map(|rows| rows.snapshot_warnings).unwrap_or_default();
        self.save_rebuilt_rows(warnings);
    }

    pub(super) fn save_rebuilt_rows(&mut self, snapshot_warnings: Vec<String>) {
        self.nested_rows = self.nested_constraints.as_ref().map(|constraints| SavedRows {
            snapshot_warnings,
            producer: self.snapshot_producer.clone(),
            document: document_stamp(&self.document),
            constraints: constraints.clone(),
            poses: self
                .nested_poses
                .iter()
                .map(|(path, pose)| (path.clone(), pose.elements.iter().map(|e| format!("{:016x}", e.to_bits())).collect()))
                .collect(),
        });
    }

    /// Take the saved rows of a loaded entry when they are still its
    /// snapshot's: same producer as the snapshot and as this build, and the
    /// document they were taken from.
    fn adopt_saved_rows(&mut self) {
        if self.nested_constraints.is_some() || self.snapshot.is_empty() {
            return;
        }
        let Some(rows) = &self.nested_rows else { return };
        // An unstamped build cannot tell one solver from another: rows it
        // saved are rebuilt rather than trusted.
        let same_build = !rows.producer.is_empty()
            && rows.producer == self.snapshot_producer
            && kernel_source_stamp().is_none_or(|stamp| stamp == rows.producer);
        // `doc_hash` is the stable hash of `document`: every load door sets
        // it just before adopting.
        if !same_build || rows.document != format!("{:016x}", self.doc_hash) {
            return;
        }
        let mut poses = BTreeMap::new();
        for (path, hex) in &rows.poses {
            let bits: Option<Vec<f64>> =
                hex.iter().map(|h| u64::from_str_radix(h, 16).ok().map(f64::from_bits)).collect();
            let Some(Ok(elements)) = bits.map(|b| <[f64; 16]>::try_from(b)) else { return };
            let Ok(pose) = crate::AffineTransform::new(elements) else { return };
            poses.insert(path.clone(), pose);
        }
        self.nested_constraints = Some(rows.constraints.clone());
        self.nested_poses = poses;
    }

    /// Invalidate derived data when the document builds a different part.
    /// `dirty` alone cannot carry this across a save or runner transfer: it is
    /// serde-skipped, and a fresh receiver has no previous document to compare.
    /// A blank snapshot makes that receiver take the self-heal lane too.
    fn invalidate_snapshot(&mut self) {
        self.snapshot.clear();
        self.snapshot_producer.clear();
        self.ports.clear();
        self.dirty = true;
        self.nested_constraints = None;
        self.nested_poses.clear();
        self.nested_rows = None;
    }
}

/// The library map shape as it travels in the history request / save file.
pub type PartsLibraryMap = BTreeMap<String, PartsLibraryEntry>;

/// This build's identity for [`PartsLibraryEntry::snapshot_producer`]: the hash
/// of production source files that `build.rs` computes across the kernel family.
/// Whole files proven private test-only by the exporter do not invalidate saved
/// snapshots or nested rows. All bytes in retained files (including inline tests)
/// and every default-off feature module still contribute. `None` when the build could
/// not compute it, which disables stale-snapshot invalidation rather than
/// making every snapshot look stale on every run.
pub fn kernel_source_stamp() -> Option<&'static str> {
    static STAMP: std::sync::OnceLock<Option<String>> = std::sync::OnceLock::new();
    STAMP.get_or_init(|| crate::combined_source_stamp(crate::KERNEL_SOURCE_HASHES)).as_deref()
}

/// Whether `entry`'s snapshot was made by another kernel build (and its
/// document has not changed since: a dirty entry rebuilds for that reason).
pub(crate) fn snapshot_is_stale(entry: &PartsLibraryEntry) -> bool {
    !entry.dirty && kernel_source_stamp().is_some_and(|stamp| entry.snapshot_producer != stamp)
}

thread_local! {
    /// The run in progress shows a stale part from its stored snapshot
    /// instead of rebuilding it ([`HistoryRequest::defer_stale_parts`]). Set
    /// for a whole top-level run, so the isolated part runs inside it (which
    /// never re-enter `execute_history`) follow the same rule.
    static DEFER_STALE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// The parts the run in progress showed from a stale snapshot.
    static STALE_SHOWN: RefCell<std::collections::BTreeSet<String>> = const { RefCell::new(std::collections::BTreeSet::new()) };
}

/// The deferred-stale mode for one top-level run: set on entry, put back on
/// drop; the parts it showed stale are read by [`Self::finish`].
pub(crate) struct DeferStaleScope {
    previous: bool,
}

impl DeferStaleScope {
    pub(crate) fn enter(defer: bool) -> Self {
        STALE_SHOWN.with(|shown| shown.borrow_mut().clear());
        Self { previous: DEFER_STALE.with(|flag| flag.replace(defer)) }
    }

    /// The parts this run showed from a snapshot of another kernel build.
    pub(crate) fn finish(&self) -> Vec<String> {
        STALE_SHOWN.with(|shown| std::mem::take(&mut *shown.borrow_mut()).into_iter().collect())
    }
}

impl Drop for DeferStaleScope {
    fn drop(&mut self) {
        DEFER_STALE.with(|flag| flag.set(self.previous));
    }
}

/// Whether the run in progress defers stale parts (see [`DeferStaleScope`]).
pub(crate) fn defer_stale() -> bool {
    DEFER_STALE.with(std::cell::Cell::get)
}

/// Record that the run showed `part_name` from a stale snapshot.
pub(crate) fn note_stale_shown(part_name: &str) {
    STALE_SHOWN.with(|shown| {
        shown.borrow_mut().insert(part_name.to_string());
    });
}

/// The constraint rows and poses saved with a stale snapshot, taken although
/// another build made them, when they still describe the entry's document: a
/// stale part shown as it was stored shows the rows stored with it. Empty
/// otherwise (the revalidating run solves them).
pub(crate) fn stale_saved_rows(
    entry: &PartsLibraryEntry,
) -> (Vec<NestedConstraint>, BTreeMap<String, crate::AffineTransform>) {
    let Some(rows) = &entry.nested_rows else { return Default::default() };
    if rows.document != format!("{:016x}", entry.doc_hash) {
        return Default::default();
    }
    let mut poses = BTreeMap::new();
    for (path, hex) in &rows.poses {
        let bits: Option<Vec<f64>> = hex.iter().map(|h| u64::from_str_radix(h, 16).ok().map(f64::from_bits)).collect();
        let Some(Ok(elements)) = bits.map(|b| <[f64; 16]>::try_from(b)) else { return Default::default() };
        let Ok(pose) = crate::AffineTransform::new(elements) else { return Default::default() };
        poses.insert(path.clone(), pose);
    }
    (rows.constraints.clone(), poses)
}

thread_local! {
    /// The open document's library (the ROOT store).
    static ROOT: RefCell<PartsLibraryMap> = RefCell::new(BTreeMap::new());
    /// Active-library stack for isolated sub-document runs: a nested ACOMP
    /// resolves against ITS document's library, never the parent's.
    static STACK: RefCell<Vec<PartsLibraryMap>> = const { RefCell::new(Vec::new()) };
    /// Monotonic REVISION of the ROOT store, bumped by every mutation that
    /// actually CHANGES it (insert, refresh, heal, GC drop, install, clear).
    /// The app polls it to decide whether a background runner's resident copy
    /// is stale — the library no longer rides on every history request, so
    /// this counter is what tells the app when to re-send it. Thread-local
    /// like the store itself: main and each runner count their own store.
    static REVISION: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

/// Record that the ROOT store changed. Call it from EVERY mutation that
/// actually alters content — never speculatively: `ingest` and
/// `gc_after_rebuild` run on every history run, so an unconditional bump there
/// would make the app re-send the whole library every edit, which is the cost
/// this counter exists to avoid.
fn bump_revision() {
    REVISION.with(|revision| revision.set(revision.get().wrapping_add(1)));
}

/// The ROOT store's current revision (see `REVISION`). Two reads that differ
/// mean the library changed in between; two that agree mean it did not.
pub fn parts_library_revision() -> u64 {
    REVISION.with(std::cell::Cell::get)
}

/// Stable content hash of a JSON value: sorted-key walk (never trusts a
/// serializer's map ordering), string leaves verbatim.
pub fn stable_json_hash(value: &serde_json::Value) -> u64 {
    use std::hash::{Hash, Hasher};
    fn walk(value: &serde_json::Value, hasher: &mut impl Hasher) {
        match value {
            serde_json::Value::Null => 0u8.hash(hasher),
            serde_json::Value::Bool(flag) => {
                1u8.hash(hasher);
                flag.hash(hasher);
            }
            serde_json::Value::Number(number) => {
                2u8.hash(hasher);
                number.to_string().hash(hasher);
            }
            serde_json::Value::String(text) => {
                3u8.hash(hasher);
                text.hash(hasher);
            }
            serde_json::Value::Array(items) => {
                4u8.hash(hasher);
                for item in items {
                    walk(item, hasher);
                }
            }
            serde_json::Value::Object(map) => {
                5u8.hash(hasher);
                let mut keys: Vec<&String> = map.keys().collect();
                keys.sort();
                for key in keys {
                    key.hash(hasher);
                    walk(&map[key], hasher);
                }
            }
        }
    }
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    walk(value, &mut hasher);
    hasher.finish()
}

/// Read the entry for a part name from the ACTIVE library: the innermost
/// isolated-run library when one is pushed, else the root store.
pub(crate) fn active_entry(part_name: &str) -> Option<PartsLibraryEntry> {
    STACK.with(|stack| {
        let stack = stack.borrow();
        if let Some(top) = stack.last() {
            return top.get(part_name).cloned();
        }
        ROOT.with(|root| root.borrow().get(part_name).cloned())
    })
}

/// Write a healed snapshot back into the ACTIVE library entry and clear its
/// dirty flag. A heal inside an isolated run updates the pushed (temporary)
/// library only — the parent entry's embedded document is NOT rewritten (its
/// re-snapshot bakes the healed geometry anyway; the stale inner snapshot heals
/// again on the next full sub-document run).
pub(crate) fn heal_entry(part_name: &str, rebuilt: &RebuiltPart) {
    let heal = |map: &mut PartsLibraryMap| {
        if let Some(entry) = map.get_mut(part_name) {
            entry.snapshot = rebuilt.snapshot.clone();
            entry.snapshot_producer = kernel_source_stamp().unwrap_or_default().to_string();
            entry.ports = rebuilt.ports.clone();
            entry.nested_constraints = Some(rebuilt.nested_constraints.clone());
            entry.nested_poses = rebuilt.nested_poses.clone();
            entry.save_rebuilt_rows(rebuilt.snapshot_warnings.clone());
            entry.dirty = false;
        }
    };
    STACK.with(|stack| {
        let mut stack = stack.borrow_mut();
        if let Some(top) = stack.last_mut() {
            heal(top);
        } else {
            ROOT.with(|root| heal(&mut root.borrow_mut()));
            // A heal rewrites a ROOT entry's snapshot, so the store changed.
            // (It does NOT change the entry's content IDENTITY — see
            // `install` — so re-sending a healed library never clobbers a
            // runner's own, independently-derived heal.)
            bump_revision();
        }
    });
}

/// Drop the whole library (document switch — wired into `clear_history_cache`).
pub(crate) fn clear_all() {
    let had_entries = ROOT.with(|root| {
        let mut root = root.borrow_mut();
        let had = !root.is_empty();
        root.clear();
        had
    });
    STACK.with(|stack| stack.borrow_mut().clear());
    if had_entries {
        bump_revision();
    }
}

// ===========================================================================
// execute_history hooks: ingest, cache fingerprint, GC
// ===========================================================================

/// The ACOMP dispatch predicate — shared by the fingerprint hook, the GC scan,
/// and (as adjacent literals) the `execute_feature` match arm, so they can
/// never disagree on what counts as a component instance.
pub(crate) fn is_acomp_type(feature_type: &str) -> bool {
    super::canonical_type(feature_type) == "ACOMP"
}

/// Merge a request's `partsLibrary` block into the root store (start of every
/// `execute_history` run — this is how a LOADED document seeds the library).
/// A RESIDENT entry always wins: mid-session the kernel store is the source of
/// truth (it carries heals, refreshes, and pending-dirty state the request's
/// echo of the loaded block predates); the block only ever FILLS missing names
/// (document load starts from an empty store, cleared by `clear_history_cache`).
pub(crate) fn ingest(request_map: &PartsLibraryMap) {
    if request_map.is_empty() {
        return;
    }
    let seeded = ROOT.with(|root| {
        let mut root = root.borrow_mut();
        let mut seeded = false;
        for (name, incoming) in request_map {
            if root.contains_key(name) {
                continue;
            }
            let mut entry = incoming.clone();
            if entry.unreadable.is_some() {
                entry.doc_hash = stable_json_hash(&entry.document);
                root.insert(name.clone(), entry);
                seeded = true;
                continue;
            }
            // A loaded block's entry gets the same stamp as an inserted one, so a
            // document saved before per-loop ids existed picks them up on open.
            stamp_document_loop_ids(&mut entry.document);
            hold_part(&mut entry.document, &mut entry.nested_rows);
            entry.doc_hash = stable_json_hash(&entry.document);
            // A document saved before parts carried their ports heals once.
            entry.dirty = needs_port_heal(&entry);
            entry.adopt_saved_rows();
            root.insert(name.clone(), entry);
            seeded = true;
        }
        seeded
    });
    if seeded {
        bump_revision();
    }
}

/// Whether an entry must heal to pick up its connection points: its document
/// declares some (at any depth — a nested assembly's parts count) but the entry
/// carries no records, i.e. it was captured before they existed.
fn needs_port_heal(entry: &PartsLibraryEntry) -> bool {
    entry.ports.is_empty() && document_declares_ports(&entry.document)
}

/// Whether an entry must be rebuilt for its constraint rows: its document — or
/// a sub-assembly it embeds — carries assembly constraints, and no run in this
/// session has reported them ([`PartsLibraryEntry::nested_constraints`]).
pub(crate) fn needs_constraint_rows(entry: &PartsLibraryEntry) -> bool {
    entry.nested_constraints.is_none() && document_has_constraints(&entry.document)
}

/// Whether `document`, or a library entry it embeds at any depth, has a
/// non-empty `assembly.constraints` list.
fn document_has_constraints(document: &serde_json::Value) -> bool {
    let own = document
        .get("assembly")
        .and_then(|block| block.get("constraints"))
        .and_then(serde_json::Value::as_array)
        .is_some_and(|constraints| !constraints.is_empty());
    own || document
        .get("partsLibrary")
        .and_then(serde_json::Value::as_object)
        .is_some_and(|library| {
            library
                .values()
                .filter_map(|entry| entry.get("document"))
                .any(document_has_constraints)
        })
}

/// Whether `document` — or a library entry it embeds — declares a connection
/// point or a WAYPOINT, the two things that put a record in `scene.ports`.
fn document_declares_ports(document: &serde_json::Value) -> bool {
    match document {
        serde_json::Value::Object(map) => {
            map.get(crate::feature_pipeline::ports::PORTS_BLOCK)
                .and_then(serde_json::Value::as_array)
                .is_some_and(|block| !block.is_empty())
                || matches!(
                    map.get("type").and_then(serde_json::Value::as_str),
                    Some("WP" | "WAYPOINT")
                )
                || map.values().any(document_declares_ports)
        }
        serde_json::Value::Array(items) => items.iter().any(document_declares_ports),
        _ => false,
    }
}

/// The CONTENT IDENTITY of an entry: what makes two entries the same PART.
/// `snapshot` is deliberately excluded — a heal re-derives the snapshot from
/// the same `document`, so it must not read as a different part. This is the
/// same identity [`mix_descriptor_fingerprint`] mixes into an ACOMP's cache
/// fingerprint, so "install kept the resident entry" and "the instance
/// replayed from cache" can never disagree.
fn identity(entry: &PartsLibraryEntry) -> (&str, &str, u64) {
    (&entry.source_key, &entry.source_signature, entry.doc_hash)
}

/// INSTALL a library wholesale — the app → history-runner channel (the runner
/// owns its own thread-local store, and the per-run request no longer carries
/// the block, so this is how a background thread/worker learns the library).
///
/// Unlike `ingest` (fill-only, resident-wins) this makes the store MATCH
/// `incoming` BY CONTENT IDENTITY, which is what a cache channel needs:
///
/// * a name missing from the store is inserted (stamped + hashed like ingest);
/// * a name whose resident entry has the SAME identity is KEPT VERBATIM — that
///   is what protects a runner-side heal, whose only trace is a rewritten
///   `snapshot`, from being clobbered by a re-send;
/// * a name whose resident entry has a DIFFERENT identity but the SAME build
///   ([`same_build`]: only the symbol, pads or BOM attributes moved) is
///   REPLACED with the resident snapshot and ports carried over — they still
///   describe the part, so nothing is rebuilt;
/// * a name whose resident entry builds DIFFERENTLY is REPLACED and marked
///   `dirty`, so the ACOMP self-heal lane re-derives every instance (`dirty` is
///   `#[serde(skip)]` and cannot ride the wire — it is derived HERE, from the
///   mismatch);
/// * a resident name ABSENT from `incoming` is dropped.
///
/// Returns whether anything changed (and bumps the revision if so).
pub fn install_parts_library(incoming: &PartsLibraryMap) -> bool {
    let mut changed = false;
    ROOT.with(|root| {
        let mut root = root.borrow_mut();
        root.retain(|name, _| {
            let keep = incoming.contains_key(name);
            changed |= !keep;
            keep
        });
        for (name, entry) in incoming {
            let mut document = entry.document.clone();
            let mut nested_rows = entry.nested_rows.clone();
            if entry.unreadable.is_none() {
                stamp_document_loop_ids(&mut document);
                hold_part(&mut document, &mut nested_rows);
            }
            let doc_hash = stable_json_hash(&document);
            // Same part: keep the RESIDENT copy — it may carry a heal this
            // side derived and the sender never saw. Decided on the document
            // alone, so a kept entry is neither cloned nor derived.
            if root.get(name).is_some_and(|resident| {
                resident.unreadable.is_some() == entry.unreadable.is_some()
                    && identity(resident) == (entry.source_key.as_str(), entry.source_signature.as_str(), doc_hash)
            }) {
                continue;
            }
            let mut entry = PartsLibraryEntry { document, doc_hash, nested_rows, ..entry.clone() };
            if entry.unreadable.is_some() {
                root.insert(name.clone(), entry);
                changed = true;
                continue;
            }
            entry.dirty = needs_port_heal(&entry);
            entry.adopt_saved_rows();
            match root.get(name) {
                // A new version that builds the same (a symbol, pads or BOM
                // attribute edit): take its document and signature, but the
                // resident snapshot and ports still describe it — keep them, and
                // any heal they carry, rather than rebuilding the part.
                Some(resident) if resident.unreadable.is_none() && same_stamped_build(&resident.document, &entry.document) => {
                    entry.snapshot = resident.snapshot.clone();
                    entry.snapshot_producer = resident.snapshot_producer.clone();
                    entry.ports = resident.ports.clone();
                    // The resident's rows, else the ones this entry just adopted.
                    if resident.nested_constraints.is_some() {
                        entry.nested_constraints = resident.nested_constraints.clone();
                        entry.nested_poses = resident.nested_poses.clone();
                    }
                    // The same build of a new document: the rows still describe it.
                    entry.save_rows();
                    entry.dirty = resident.dirty || needs_port_heal(&entry);
                }
                // Genuinely different content: replace, and force the self-heal
                // lane so every instance follows the new document.
                Some(_) => entry.invalidate_snapshot(),
                None => {}
            }
            root.insert(name.clone(), entry);
            changed = true;
        }
    });
    if changed {
        bump_revision();
    }
    changed
}

/// Link updates run from an isolated working set. Commit only after every
/// changed definition built successfully, including downstream receivers.
pub(super) fn linked_library() -> Option<PartsLibraryMap> {
    ROOT.with(|root| {
        let root = root.borrow();
        root.values().any(|entry| super::links::has_links(&entry.document)).then(|| root.clone())
    })
}

pub(super) fn preparation_library() -> Option<PartsLibraryMap> {
    ROOT.with(|root| {
        let root = root.borrow();
        root.values().any(|entry| super::links::preparations::is_prepared_part(&entry.document)).then(|| root.clone())
    })
}

pub(super) fn commit_links(updates: PartsLibraryMap) {
    ROOT.with(|root| root.borrow_mut().extend(updates));
    bump_revision();
}

/// A CLONE of the root store — what the app hands a runner through
/// [`install_parts_library`]. (`parts_library_json` is the SAVE door; this is
/// the in-process one, with no JSON round trip on the native paths.)
pub fn parts_library_map() -> PartsLibraryMap {
    ROOT.with(|root| root.borrow().clone())
}

/// The PREFLIGHT for a run: every part name the request's ACOMP features
/// reference that the root store cannot resolve, in request order.
///
/// A background runner calls this BEFORE executing a run and refuses the run
/// when it is non-empty. That is the drift-proof half of the library channel:
/// the orphan GC at the end of every run can legitimately drop entries the
/// sender still believes are resident (undo to zero components GCs the runner's
/// store while the sender's store, which never ran, keeps them), and no
/// revision bookkeeping can see that. Missing CONTENT is observable; that is
/// what this checks.
pub fn missing_library_parts(request: &HistoryRequest) -> Vec<String> {
    let mut missing = Vec::new();
    ROOT.with(|root| {
        let root = root.borrow();
        for descriptor in &request.features {
            if !is_acomp_type(&descriptor.feature_type) {
                continue;
            }
            let Some(name) = descriptor
                .input_params
                .get("partName")
                .and_then(|value| value.as_str())
                .map(str::trim)
                .filter(|name| !name.is_empty())
            else {
                continue;
            };
            if !root.contains_key(name) && !missing.iter().any(|seen| seen == name) {
                missing.push(name.to_string());
            }
        }
    });
    missing
}

/// The history-cache hook for one descriptor: mix the referenced library
/// entry's CONTENT identity (source key/signature/document hash — snapshot
/// deliberately excluded, a heal must not dirty the instance) into the
/// feature fingerprint, and report whether a DIRTY entry forces re-execution.
/// Non-ACOMP descriptors pass through untouched.
pub(crate) fn mix_descriptor_fingerprint(
    descriptor: &FeatureDescriptor,
    fingerprint: u64,
) -> (u64, bool) {
    if !is_acomp_type(&descriptor.feature_type) {
        return (fingerprint, false);
    }
    use std::hash::{Hash, Hasher};
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    fingerprint.hash(&mut hasher);
    let part_name = descriptor
        .input_params
        .get("partName")
        .and_then(|value| value.as_str())
        .unwrap_or("");
    part_name.hash(&mut hasher);
    let mut force_dirty = false;
    match active_entry(part_name) {
        Some(entry) => {
            1u8.hash(&mut hasher);
            entry.source_key.hash(&mut hasher);
            entry.source_signature.hash(&mut hasher);
            entry.doc_hash.hash(&mut hasher);
            force_dirty = entry.dirty || super::extension::document_uses_extensions(&entry.document);
            // A stale part shown from its snapshot is not what a rebuild
            // makes: the run that revalidates it must not replay this entry.
            // Mixed only then (an entry with no snapshot is rebuilt in this
            // very run), so every other fingerprint is unchanged.
            if defer_stale() && snapshot_is_stale(&entry) && !entry.snapshot.is_empty() {
                "stale-shown".hash(&mut hasher);
            }
        }
        None => 0u8.hash(&mut hasher),
    }
    (hasher.finish(), force_dirty)
}

/// Orphan GC (end of every `execute_history` run): retain only entries some
/// ACOMP feature in the REQUEST references (the request always carries the full
/// feature list — editor stop points truncate execution, not the list).
pub(crate) fn gc_after_rebuild(request: &HistoryRequest) {
    let referenced: std::collections::BTreeSet<String> = request
        .features
        .iter()
        .filter(|descriptor| is_acomp_type(&descriptor.feature_type))
        .filter_map(|descriptor| {
            descriptor
                .input_params
                .get("partName")
                .and_then(|value| value.as_str())
                .map(|name| name.trim().to_string())
        })
        .collect();
    let dropped = ROOT.with(|root| {
        let mut root = root.borrow_mut();
        let before = root.len();
        root.retain(|name, entry| referenced.contains(name) || entry.unreadable.is_some() || super::links::preparations::is_prepared_part(&entry.document));
        before != root.len()
    });
    if dropped {
        bump_revision();
    }
}

/// The document of the part `name` that a component of `document` is made of,
/// as the build finds it ([`run_inspected_document`]): in the document's own
/// `partsLibrary`, never in that of a document it is a part of.
pub(super) fn own_part<'a>(document: &'a serde_json::Value, name: &str) -> Option<&'a serde_json::Value> {
    document.get("partsLibrary")?.get(name)?.get("document")
}

// ===========================================================================
// Isolated sub-part execution (the self-heal / insert lane)
// ===========================================================================

/// Execute an embedded part document headlessly and return its surviving
/// solids as PART-LOCAL `(scene name, owned BREP)` pairs in history order.
/// Never touches the history cache or the parent scene; every handle it
/// registers is freed before returning. See the module doc for why this must
/// not recurse into `execute_history`.
fn run_isolated_document(
    document: &serde_json::Value,
    pmi: Option<&mut Option<crate::feature_pipeline::pmi::PmiReport>>,
) -> Result<IsolatedRun, String> {
    run_inspected_document(document, pmi, None)
}

/// Read exact entities while their temporary handles are still live. The
/// visitor returns owned data and never moves handles across the boundary.
pub(super) fn inspect_part<T>(document: &serde_json::Value, mut read: impl FnMut(&SceneMap) -> Result<T,String>) -> Result<T,String> {
    let saved = scene_metadata::take_store();
    let mut result = None;
    let outcome = run_inspected_document(document, None, Some(&mut |scene| result = Some(read(scene))));
    scene_metadata::restore_store(saved);
    outcome?;
    result.ok_or("Source part did not build")?
}

fn run_inspected_document(
    document: &serde_json::Value,
    pmi: Option<&mut Option<crate::feature_pipeline::pmi::PmiReport>>,
    visitor: Option<&mut dyn FnMut(&SceneMap)>,
) -> Result<IsolatedRun, String> {
    let mut request: HistoryRequest = super::request_of(document)
        .map_err(|error| format!("embedded part document does not parse: {error}"))?;
    // A stale editor stop point saved into a library part must not silently
    // truncate the part on every heal.
    request.stop_at_id = None;
    request.stop_before_id = None;

    // The sub-document's own library is the active one for this run (a nested
    // assembly's ACOMPs resolve against it; missing entries are clean errors,
    // never a fallback to the parent's library). Its entries arrive raw from
    // the JSON, so the port heal is decided here as `ingest` decides it for a
    // loaded document — an inner part saved before parts carried their ports
    // must not take the fast lane and publish none.
    STACK.with(|stack| {
        let mut library = std::mem::take(&mut request.parts_library);
        for entry in library.values_mut() {
            entry.dirty = needs_port_heal(entry);
        }
        stack.borrow_mut().push(library);
    });
    let electronics_part = ["symbol", "pads"]
        .iter()
        .any(|key| document.get(*key).is_some_and(serde_json::Value::is_object))
        || !request.ports.is_empty();
    // The names the part's saved document colours itself: those beat the
    // part's Colour fields when its field colours are baked in.
    let saved_colours: std::collections::HashSet<String> = document
        .get("metadata")
        .and_then(serde_json::Value::as_object)
        .into_iter()
        .flatten()
        .filter(|(_, record)| record.get("color").and_then(serde_json::Value::as_str).is_some_and(|color| !color.trim().is_empty()))
        .map(|(name, _)| name.clone())
        .collect();
    let outcome = run_isolated_features(
        &request,
        pmi,
        electronics_part || visitor.is_some() || super::links::has_links(document),
        visitor,
        crate::feature_pipeline::ports::document_is_boundary(document),
        &saved_colours,
    );
    STACK.with(|stack| {
        stack.borrow_mut().pop();
    });
    outcome
}

/// The feature walk of [`run_isolated_document`], separated so the library
/// stack push/pop brackets every exit path.
/// What an isolated part run yields: the surviving solids (part-local names,
/// history order), the part's ports (part-local ids, part-local pose) and the
/// statuses of its assembly constraints (part-local ids, every level below
/// included) and the solved pose of every occurrence it places, at any depth
/// (part-local frame).
type IsolatedRun = (
    Vec<(String, BrepSolid)>,
    BTreeMap<String, PortRecord>,
    Vec<NestedConstraint>,
    BTreeMap<String, crate::AffineTransform>,
    Option<crate::feature_pipeline::ports::PortsReport>,
    Vec<super::MemberCut>,
    Vec<String>,
);

fn run_isolated_features(
    request: &HistoryRequest,
    pmi: Option<&mut Option<crate::feature_pipeline::pmi::PmiReport>>,
    allow_empty: bool,
    visitor: Option<&mut dyn FnMut(&SceneMap)>,
    boundary: bool,
    saved_colours: &std::collections::HashSet<String>,
) -> Result<IsolatedRun, String> {
    let _plugin_scope = super::extension::enter(&request.plugins);
    // The part's own marked Split Face and Emboss features, as `execute_history` sets them.
    let _kept_pieces = crate::face_merge::KeptProducersScope::enter(super::kept_piece_producers(&request.features));
    let env = Env::build(&request.expressions, &request.configurator).unwrap_or_else(Env::poisoned);
    let mut scene = SceneMap::default();
    // The same pre-walk seed `execute_history` does (see `ports.rs`): a part's
    // own spline must attach to its own connection point on this lane too.
    // Nothing here caches, so the versions are dropped.
    crate::feature_pipeline::ports::seed_history_run(request, &mut scene, &env);
    let mut results = Vec::with_capacity(request.features.len());
    let mut all_handles: Vec<u32> = Vec::new();
    let mut error: Option<String> = None;
    let later = super::later_features::LaterFeatures::of(request);
    for (index, descriptor) in request.features.iter().enumerate() {
        let mut result = super::execute_feature_with_later(descriptor, &env, &scene, None, later.rejoin_in_a_part(index), super::rim_halves::of(request, descriptor));
        if later.unknown(index) && super::later_features::builds_by_followers(descriptor) {
            result.snapshot_warnings.push(format!("{}: {}", result.id, super::later_features::UNKNOWN_IN_A_PART));
        }
        scene.apply(&result);
        all_handles.extend(result.added.iter().map(|added| added.handle));
        // Replicate the loop's producer stamp so the snapshot carries the same
        // topology metadata a real history run would have written.
        if !result.id.is_empty() {
            let mut seed = serde_json::Map::new();
            seed.insert(
                "sourceFeatureId".into(),
                serde_json::Value::String(result.id.clone()),
            );
            for added in &result.added {
                for (_, face_name) in &added.face_names {
                    scene_metadata::merge_record(face_name, &seed, false);
                }
                for (_, edge_name) in &added.edge_names {
                    scene_metadata::merge_record(edge_name, &seed, false);
                }
            }
        }
        if let Some(message) = &result.error {
            error = Some(format!("feature '{}': {message}", result.id));
            break;
        }
        results.push(result);
    }

    // A sub-assembly is RIGID to its parent: its own constraints solve here,
    // inside its own run, so the snapshot bakes the solved poses and the
    // parent's mates then place it as one body.
    // Same lifecycle `execute_history` runs, NOT its `finish_history_run`,
    // which would replace the live assembly session in the middle of the
    // parent's run. It re-poses members under their existing handles, so it
    // has to run before the survivors are cloned out of the registry, and
    // before the ports tail so the declared points follow the solved poses.
    let mut nested_constraints = Vec::new();
    let mut nested_poses = BTreeMap::new();
    if error.is_none() {
        if let Some(state) = request.assembly.as_ref().filter(|state| !state.constraints.is_empty()) {
            let weld_poses = super::capture_weld_poses(request, &results, &scene);
            let mut state = state.clone();
            crate::feature_pipeline::assembly::lifecycle::run_constraints(&mut state, &mut scene, &env);
            // A weld rebuilt after the solve frees its old bead and owns a new
            // one: the free loop below must follow the swap.
            let weld_handles = |results: &[super::FeatureResult]| -> Vec<u32> {
                results.iter().filter(|result| super::features::weld::is_weld_type(&result.feature_type))
                    .flat_map(|result| result.added.iter().map(|added| added.handle)).collect()
            };
            let before = weld_handles(&results);
            super::pose_weld_outputs(request, &env, &mut results, &mut scene, weld_poses);
            let after = weld_handles(&results);
            all_handles.retain(|handle| !before.contains(handle) || after.contains(handle));
            all_handles.extend(after.iter().filter(|handle| !before.contains(handle)));
            if let Some(failed) = results.iter().find(|result| result.error.is_some()) {
                error = Some(format!("feature '{}': {}", failed.id, failed.error.as_deref().unwrap()));
            }
            nested_constraints.extend(state.constraints.iter().map(NestedConstraint::from_entry));
        }
        // Every level below arrives on the component records, namespaced by
        // the ACOMP that placed it.
        for record in scene.components.values() {
            nested_constraints.extend(record.nested_constraints.iter().cloned());
            // Where every occurrence ended up, in THIS document's frame: the
            // solved record pose, and each deeper occurrence composed onto it.
            nested_poses.insert(record.id.clone(), record.transform);
            // (No `?`: the registered handles are freed below on every path;
            // both poses are rigid, so the compose cannot fail.)
            for (path, pose) in &record.nested_poses {
                if let Ok(posed) = crate::feature_pipeline::component::compose(&record.transform, pose) {
                    nested_poses.insert(crate::feature_pipeline::component::namespaced(&record.id, path), posed);
                }
            }
        }
    }

    // Survivors: added solids still scene-resident under their own name, in
    // history order (a consumed/superseded solid's name no longer maps to it).
    let mut members = Vec::new();
    if error.is_none() {
        for result in &results {
            for added in &result.added {
                if scene.resolve_solid(&added.name) == Some(added.handle) {
                    let solid =
                        crate::with_registered_solid_str(added.handle, |solid| Ok(solid.clone()))?;
                    members.push((added.name.clone(), solid));
                }
            }
        }
    }
    // The part's Colour fields, baked into the (isolated) store the snapshot
    // captures, so a component of the part shows them (a recolour changes
    // the part's document, so its entry is rebuilt).
    if error.is_none() {
        let fields = super::colour::field_colour_map(request, &env, &mut results);
        if !fields.is_empty() {
            let names: Vec<String> = members.iter().map(|(name, _)| name.clone()).collect();
            super::colour::stamp_part_field_colours(&fields, &names, saved_colours);
        }
    }
    // The document's own PMI, resolved while its solids are still RESIDENT —
    // every reference resolves through the registry, so the tail has to run
    // before the free loop below. Plugin annotations must also resolve during
    // snapshot rebuild: unavailable providers cannot silently pass as fresh parts.
    let has_plugin_annotations = request.pmi.as_ref().is_some_and(|state|
        state.views.iter().flat_map(|v| &v.annotations).any(|a| a.enabled && a.kind.contains('/')));
    if pmi.is_some() || has_plugin_annotations {
        let report = crate::feature_pipeline::pmi::finish_history_run(request, &scene, &env);
        if let Some(row) = report.as_ref().into_iter().flat_map(|r| &r.views)
            .flat_map(|v| &v.annotations)
            .find(|a| a.enabled && a.kind.contains('/') && a.status == crate::feature_pipeline::pmi::PmiStatus::Error)
        {
            if error.is_none() { error = Some(format!("annotation '{}': {}", row.id, row.message)); }
        }
        if let Some(out) = pmi { *out = report; }
    }
    // The document's own declared ports, resolved here for the same reason the
    // PMI is: a point may reference the part's geometry, and the geometry is
    // only resident until the free loop below. This is the one place a part's
    // connection points are captured, so the tail HAS to run on this lane too —
    // without it every placed part would arrive with an empty port map.
    let ports_report = crate::feature_pipeline::ports::finish_history_run(request, &mut scene, &env).report;
    let declared: Vec<String> = ports_report
        .as_ref()
        .map(|report| report.points.iter().map(|row| row.address.clone()).collect())
        .unwrap_or_default();
    if error.is_none() {
        if let Some(read) = visitor { read(&scene); }
    }
    for handle in all_handles {
        sheet_metal::remove_tree(handle);
        crate::free_registered_solid(handle);
    }
    // The part's connection points: every record the run left in the scene (a
    // nested assembly's component points are already namespaced by its ACOMPs),
    // through the ENCAPSULATION filter. A boundary part — a PCB, or anything
    // flagged one — exports only what it declares itself, so a parent can reach
    // its connectors and nothing inside it. See `ports::export_ports`.
    let scene_ports: BTreeMap<String, PortRecord> = scene
        .ports
        .iter()
        .map(|(id, port)| (id.clone(), port.clone()))
        .collect();
    let ports = crate::feature_pipeline::ports::export_ports(&scene_ports, &declared, boundary);
    match error {
        Some(message) => Err(message),
        // An electronics part may have a symbol and ports before a 3D model is
        // available. Keep the occurrence and its endpoints without inventing a
        // solid. A generic empty modeling document remains an error.
        None if members.is_empty() && !allow_empty =>
            Err("embedded part document produced no solids".into()),
        None => Ok((members, ports, nested_constraints, nested_poses, ports_report,
            results.iter_mut().filter_map(|r| r.member_cut.take()).collect(),
            results.into_iter().flat_map(|r| r.snapshot_warnings).collect())),
    }
}

/// Execute an embedded part document and snapshot the result — the ONE
/// snapshot-(re)build lane ([`add_part_to_library`] insert + ACOMP self-heal).
/// The scene-metadata store is bracketed around the run: the sub-part's
/// un-namespaced records feed the snapshot capture and are then discarded, so
/// the parent document's store is byte-identical afterwards on every path.
pub(crate) fn rebuild_snapshot(
    document: &serde_json::Value,
) -> Result<(String, BTreeMap<String, PortRecord>), String> {
    rebuild_part(document).map(|rebuilt| (rebuilt.snapshot, rebuilt.ports))
}

/// What [`rebuild_part`] makes of a part document: the snapshot, the ports and
/// the constraint rows of the one run, which the library entry keeps together.
#[derive(Debug, Clone)]
pub(crate) struct RebuiltPart {
    pub snapshot_warnings: Vec<String>,
    pub member_cuts: Vec<super::MemberCut>,
    pub snapshot: String,
    pub ports: BTreeMap<String, PortRecord>,
    pub nested_constraints: Vec<NestedConstraint>,
    pub nested_poses: BTreeMap<String, crate::AffineTransform>,
}

/// How many rebuilt documents [`rebuild_part`] keeps.
const REBUILT_MEMO_LEN: usize = 32;

thread_local! {
    /// Documents [`rebuild_part`] executed on this thread, most recent first,
    /// with what they built: `(content hash, the document, the result)`. One
    /// definition placed by several sub-assemblies (on l500 every module
    /// places the same cells) is a copy per placing library, identical in
    /// content: an edit used to rebuild it once per copy. A hit needs the
    /// SAME document, compared in full, so a stale hit is impossible; the
    /// isolated run reads nothing else (its own library rides inside the
    /// document, and the scene-metadata store is bracketed around it). The
    /// one outside input is the plugin provider, so a document that uses
    /// extensions is never kept: it replays against the active provider.
    static REBUILT: RefCell<Vec<(u64, serde_json::Value, RebuiltPart)>> = const { RefCell::new(Vec::new()) };
}


/// Forget every memoized rebuild (with the history cache).
pub(crate) fn clear_rebuilt_memo() {
    REBUILT.with(|memo| memo.borrow_mut().clear());
}

/// [`rebuild_snapshot`] with the run's constraint rows and solved poses.
pub(crate) fn rebuild_part(document: &serde_json::Value) -> Result<RebuiltPart, String> {
    let hash = stable_json_hash(document);
    let memoized = !super::extension::document_uses_extensions(document);
    let hit = REBUILT.with(|memo| {
        let mut memo = memo.borrow_mut();
        let index = memo.iter().position(|(h, d, _)| memoized && *h == hash && d == document)?;
        let entry = memo.remove(index);
        let rebuilt = entry.2.clone();
        memo.insert(0, entry);
        Some(rebuilt)
    });
    if let Some(rebuilt) = hit {
        return Ok(rebuilt);
    }
    let outcome = rebuild_part_uncached(document);
    match &outcome {
        Ok(rebuilt) if memoized => REBUILT.with(|memo| {
            let mut memo = memo.borrow_mut();
            memo.insert(0, (hash, document.clone(), rebuilt.clone()));
            memo.truncate(REBUILT_MEMO_LEN);
        }),
        _ => {}
    }
    outcome
}

fn rebuild_part_uncached(document: &serde_json::Value) -> Result<RebuiltPart, String> {
    let saved = scene_metadata::take_store();
    let outcome = run_isolated_document(document, None).and_then(|(members, ports, nested_constraints, nested_poses, _, member_cuts, snapshot_warnings)| {
        // A Pattern or Mirror copy among the part's solids carries what it
        // copies in its snapshot record (the store here is the isolated run's,
        // put back below), so a component of the part shows the copy in its
        // source's colour as the part does (`stamp_part_metadata`).
        for (name, _) in &members {
            // The source may be a name a template renamed away: its colour is
            // still keyed by that name in the part's document.
            if let Some((source, tag)) = scene_metadata::copy_source_of(name) {
                let mut record = scene_metadata::own_record(name).unwrap_or_default();
                record.insert(scene_metadata::COPY_OF_KEY.into(), serde_json::Value::String(source));
                record.insert(scene_metadata::COPY_TAG_KEY.into(), serde_json::Value::String(tag));
                scene_metadata::set_record(name, record);
            }
        }
        let refs: Vec<(&str, &BrepSolid)> = members
            .iter()
            .map(|(name, solid)| (name.as_str(), solid))
            .collect();
        crate::snapshot_solids(&refs).map(|snapshot| RebuiltPart {
            member_cuts,
            snapshot_warnings,
            snapshot,
            ports,
            nested_constraints,
            nested_poses,
        })
    });
    scene_metadata::restore_store(saved);
    outcome
}

/// Whether an isolated part run is in progress (a library is pushed). Its
/// component ids are the SUB-document's, and collide with the parent's.
pub(crate) fn in_isolated_run() -> bool {
    STACK.with(|stack| !stack.borrow().is_empty())
}

/// A part document's own solids, meshed for display, and its declared ports
/// as the ports tail resolved them: what a board needs to check where a
/// part's pins land on its pads without opening the part
/// (`brep_ecad_core::seat_check`). The part runs ISOLATED, exactly as a
/// library entry's snapshot is rebuilt, so the caller's history cache and
/// scene-metadata store are untouched; `lod_factor` is the display chord
/// scale the app's viewport meshes with (1.0 = Normal).
pub struct PartPinGeometry {
    /// Each surviving solid by name, with its display payload.
    pub solids: Vec<(String, crate::DisplaySolidPayload)>,
    /// The ports report (`None` when the document declares no ports).
    pub ports: Option<crate::feature_pipeline::ports::PortsReport>,
}

/// See [`PartPinGeometry`].
pub fn part_pin_geometry(document: &serde_json::Value, lod_factor: f64) -> Result<PartPinGeometry, String> {
    let saved = scene_metadata::take_store();
    let outcome = run_isolated_document(document, None);
    scene_metadata::restore_store(saved);
    let (members, _, _, _, ports, _, _) = outcome?;
    let solids = members
        .iter()
        .map(|(name, solid)| crate::display_payload_of_solid(solid, lod_factor).map(|payload| (name.clone(), payload)))
        .collect::<Result<Vec<_>, String>>()?;
    Ok(PartPinGeometry { solids, ports })
}

/// An embedded part document's OWN PMI, resolved against the geometry the
/// document builds — the pair the STEP writer needs to put a part's
/// annotations into the part's own `PRODUCT` rather than into the assembly
/// that places it (`io/step/assembly.rs`).
///
/// `None` when the document carries no PMI block, when it does not run, or
/// when nothing resolved. The scene-metadata store is bracketed exactly as
/// [`rebuild_snapshot`] brackets it, so the caller's store is byte-identical
/// afterwards on every path.
pub(crate) fn document_pmi(
    document: &serde_json::Value,
) -> Option<(crate::feature_pipeline::pmi::PmiState, crate::feature_pipeline::pmi::PmiReport)> {
    let state: crate::feature_pipeline::pmi::PmiState = serde_json::from_value(document.get("pmi")?.clone()).ok()?;
    if state.views.is_empty() {
        return None;
    }
    let saved = scene_metadata::take_store();
    let mut report = None;
    let outcome = run_isolated_document(document, Some(&mut report));
    scene_metadata::restore_store(saved);
    outcome.ok()?;
    report.map(|report| (state, report))
}

// ===========================================================================
// The app-facing insert / update / save surface
// ===========================================================================

/// A part name not yet used in the root store: `requested`, else
/// `requested-2`, `requested-3`, …
fn unique_name(root: &PartsLibraryMap, requested: &str) -> String {
    if !root.contains_key(requested) {
        return requested.to_string();
    }
    for counter in 2.. {
        let candidate = format!("{requested}-{counter}");
        if !root.contains_key(&candidate) {
            return candidate;
        }
    }
    unreachable!("counter loop is unbounded")
}

/// Stamp per-loop sketch ids onto an entry's document, in place — run at EVERY
/// door into the library (insert, refresh, and the loaded-block seeding), so a
/// part gets durable loop ids no matter how it arrived.
///
/// The engine also stamps a document on LOAD
/// (`EngineState::set_history_json`), but a part inserted or refreshed through
/// the assembly lanes never passes through that: `add_part_to_library` and
/// `refresh_library_entry` take a document STRING straight from a caller (the
/// file panel inserts a saved `.nbrep`; update-components commits an edited
/// one). Stamping here rather than at those call sites means a future lane that
/// installs a document cannot silently skip it.
///
/// This renames nothing — the kernel derives the same loop ids every run. What
/// it adds is durability: a stored id survives deleting the edge it was derived
/// from, which derivation alone cannot. See `features/sketch/loop_ids`.
fn stamp_document_loop_ids(document: &mut serde_json::Value) {
    // A part saved before its features named their faces the way they do now
    // has its stored references brought over, at every door as on open.
    crate::feature_pipeline::naming_update::update_face_names(document);
    let Some(features) = document
        .get_mut("features")
        .and_then(serde_json::Value::as_array_mut)
    else {
        return;
    };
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
        crate::feature_pipeline::assign_sketch_loop_ids(sketch);
    }
}

/// Write down what followed each feature of a loaded part, once
/// ([`super::hold_later`]). The part builds as before, so the rows saved with
/// it follow its document's new hash.
fn hold_part(document: &mut serde_json::Value, rows: &mut Option<SavedRows>) {
    let before = rows.as_ref().map(|_| document_stamp(document));
    if super::hold_later::hold_later(document).written {
        if let Some(rows) = rows.as_mut().filter(|rows| before.as_ref() == Some(&rows.document)) {
            rows.document = document_stamp(document);
        }
    }
}

/// INSERT: hand the opened sub-part document over to the library. Executes the
/// document once, snapshots, stores the entry, and returns the EFFECTIVE part
/// name (the ACOMP `partName` the app must reference):
///
/// - a live entry with the same `sourceKey` AND `sourceSignature` is reused
///   verbatim (no re-execution, instant re-insert);
/// - same `sourceKey` but a DIFFERENT signature gets a fresh entry under a
///   disambiguated name (existing instances keep their version; the explicit
///   refresh lane is [`refresh_library_entry`]);
/// - a requested name taken by different content is disambiguated (`name-2`).
///
/// The wasm export. A NATIVE caller must call [`add_part_to_library_impl`]:
/// building a `JsValue` off wasm32 panics inside a frame that cannot unwind,
/// so an error returned through this door aborts the whole app (the audit's
/// Insert component crash).
#[wasm_bindgen]
pub fn add_part_to_library(
    name: &str,
    source_key: &str,
    source_signature: &str,
    document_json: &str,
) -> Result<String, JsValue> {
    add_part_to_library_impl(name, source_key, source_signature, document_json)
        .map_err(|error| JsValue::from_str(&error))
}

/// [`add_part_to_library`] for native callers: the same insert, its error as
/// text.
pub fn add_part_to_library_impl(
    name: &str,
    source_key: &str,
    source_signature: &str,
    document_json: &str,
) -> Result<String, String> {
    let requested = name.trim();
    if requested.is_empty() {
        return Err("add_part_to_library: empty part name".to_string());
    }
    let reused = ROOT.with(|root| {
        root.borrow().iter().find_map(|(entry_name, entry)| {
            (entry.unreadable.is_none() && entry.source_key == source_key && entry.source_signature == source_signature)
                .then(|| entry_name.clone())
        })
    });
    if let Some(entry_name) = reused {
        return Ok(entry_name);
    }
    let mut document: serde_json::Value = serde_json::from_str(document_json)
        .map_err(|error| format!("add_part_to_library: {error}"))?;
    // Stamp BEFORE the hash and the snapshot so both describe the stored form —
    // a later re-stamp then finds nothing to change and cannot dirty the entry.
    stamp_document_loop_ids(&mut document);
    super::hold_later::hold_later(&mut document);
    let RebuiltPart { snapshot, ports, nested_constraints, nested_poses, snapshot_warnings, .. } = rebuild_part(&document)
        .map_err(|error| format!("add_part_to_library: {error}"))?;
    let mut entry = PartsLibraryEntry {
        source_key: source_key.to_string(),
        source_signature: source_signature.to_string(),
        doc_hash: stable_json_hash(&document),
        document,
        snapshot,
        snapshot_producer: kernel_source_stamp().unwrap_or_default().to_string(),
        ports,
        dirty: false,
        nested_constraints: Some(nested_constraints),
        nested_poses,
        nested_rows: None,
        unreadable: None,
    };
    entry.save_rebuilt_rows(snapshot_warnings);
    let final_name = ROOT.with(|root| {
        let mut root = root.borrow_mut();
        let final_name = unique_name(&root, requested);
        root.insert(final_name.clone(), entry);
        final_name
    });
    bump_revision();
    Ok(final_name)
}

/// UPDATE (update-components / edit-in-place commit): replace an existing
/// entry's document + signature. When the new document BUILDS differently
/// ([`same_build`]) the entry is marked DIRTY: the next history run's ACOMP
/// self-heal lane re-executes the document, re-snapshots, and every instance
/// of the part follows. When it builds the same — only its symbol, pads or BOM
/// attributes moved — the snapshot and ports still describe it and are kept,
/// so the part is not rebuilt for an edit that changed no geometry.
///
/// The wasm export; a NATIVE caller must call [`refresh_library_entry_impl`],
/// for the reason [`add_part_to_library`] gives.
#[wasm_bindgen]
pub fn refresh_library_entry(
    name: &str,
    source_signature: &str,
    document_json: &str,
) -> Result<(), JsValue> {
    refresh_library_entry_impl(name, source_signature, document_json)
        .map_err(|error| JsValue::from_str(&error))
}

/// [`refresh_library_entry`] for native callers: its error as text.
pub fn refresh_library_entry_impl(
    name: &str,
    source_signature: &str,
    document_json: &str,
) -> Result<(), String> {
    let mut document: serde_json::Value = serde_json::from_str(document_json)
        .map_err(|error| format!("refresh_library_entry: {error}"))?;
    // Stamped before the hash, as in `add_part_to_library`.
    stamp_document_loop_ids(&mut document);
    super::hold_later::hold_later(&mut document);
    ROOT.with(|root| {
        let mut root = root.borrow_mut();
        let Some(entry) = root.get_mut(name) else {
            return Err(format!(
                "refresh_library_entry: no parts-library entry named '{name}'"
            ));
        };
        if entry.unreadable.is_some() {
            return Err(unreadable_part_sentence(name));
        }
        let rebuild = !same_stamped_build(&entry.document, &document);
        entry.source_signature = source_signature.to_string();
        entry.doc_hash = stable_json_hash(&document);
        entry.document = document;
        if rebuild {
            entry.invalidate_snapshot();
        } else {
            // The same build: the snapshot and its rows still describe the new
            // document, so the saved rows follow it (else a reopen refuses them).
            entry.save_rows();
        }
        Ok(())
    })?;
    bump_revision();
    Ok(())
}

/// Whether two part documents build the same solids and ports, so that one's
/// snapshot serves the other.
///
/// A snapshot is what `run_isolated_document` makes of a document: the
/// document read as a [`HistoryRequest`] with its editor stop points cleared.
/// Everything that request does not read — the eCAD `symbol` and `pads`
/// blocks, the BOM `partAttributes`, drawing `sheets` — cannot change what the
/// part builds, so two documents that read as the same request build the same
/// part. The comparison is of that request, not of a list of keys that do or
/// do not matter, so a block the request learns to read later counts at once.
///
/// Sketch loop ids are stamped on both sides first, as every library door
/// stamps them. A document that does not read as a request is never the same
/// build as anything: it has to heal.
pub fn same_build(a: &serde_json::Value, b: &serde_json::Value) -> bool {
    let stamped = |document: &serde_json::Value| {
        let mut document = document.clone();
        stamp_document_loop_ids(&mut document);
        super::hold_later::hold_later(&mut document);
        document
    };
    same_stamped_build(&stamped(a), &stamped(b))
}

/// The rows rule of [`refresh_library_entry_impl`] for a door that rewrites an
/// entry's `document` in the `partsLibrary` block itself (the app's Update
/// components): that block is what Save writes. Rows taken from `old` follow
/// the same build of `new`; any other rows are dropped, as no reopen could
/// take them.
pub fn follow_saved_rows(entry: &mut serde_json::Value, old: &serde_json::Value, new: &serde_json::Value) {
    follow_rows(entry, old, new, || same_build(old, new));
}

/// [`follow_saved_rows`] for a caller that has already asked
/// [`same_build`]`(old, new)`: it is not asked again (each asks parses both
/// whole documents as requests, ~5 ms for an l500 module).
pub fn follow_saved_rows_known(
    entry: &mut serde_json::Value,
    old: &serde_json::Value,
    new: &serde_json::Value,
    same_build: bool,
) {
    follow_rows(entry, old, new, || same_build);
}

fn follow_rows(
    entry: &mut serde_json::Value,
    old: &serde_json::Value,
    new: &serde_json::Value,
    same_build: impl FnOnce() -> bool,
) {
    // The document's stamp as a door leaves it, and as one did before it
    // wrote down what follows each feature.
    let stamps = |document: &serde_json::Value| {
        let mut document = document.clone();
        stamp_document_loop_ids(&mut document);
        let before = document_stamp(&document);
        super::hold_later::hold_later(&mut document);
        [document_stamp(&document), before]
    };
    let Some(object) = entry.as_object_mut() else { return };
    let taken_from_old = object
        .get("nestedRows")
        .and_then(|rows| rows.get("document"))
        .and_then(serde_json::Value::as_str)
        .is_some_and(|document| stamps(old).iter().any(|stamp| stamp == document));
    if taken_from_old && same_build() {
        object["nestedRows"]["document"] = serde_json::Value::String(stamps(new)[0].clone());
    } else {
        object.remove("nestedRows");
    }
}

/// [`same_build`] for two documents a library door has already stamped.
fn same_stamped_build(a: &serde_json::Value, b: &serde_json::Value) -> bool {
    matches!((build_identity(a), build_identity(b)), (Some(a), Some(b)) if a == b)
}

/// The hash of `document` as [`run_isolated_document`] reads it; `None` when it
/// does not read as a request.
fn build_identity(document: &serde_json::Value) -> Option<u64> {
    let mut request = <HistoryRequest as serde::Deserialize>::deserialize(document).ok()?;
    request.stop_at_id = None;
    request.stop_before_id = None;
    Some(stable_json_hash(&serde_json::to_value(&request).ok()?))
}

/// The current library in the `partsLibrary` block shape — what
/// SAVE must serialize into the document (never the loaded block: this copy
/// carries healed snapshots, refreshes, and GC).
#[wasm_bindgen]
pub fn parts_library_json() -> String {
    ROOT.with(|root| {
        serde_json::to_string(&*root.borrow()).unwrap_or_else(|_| "{}".to_string())
    })
}


