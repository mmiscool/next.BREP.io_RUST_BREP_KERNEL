//! Part attributes that are locked against change in the app (owner decision
//! 2026-12-07): a library part's source locks what came with it. A KiCad part
//! locks its `License` and `Source`. A lock is permanent.
//!
//! The lock is the document block `partAttributeLocks`, a list of keys. It
//! travels with the document, so a save, a copy, a library entry and a part
//! made from the document keep it.
//!
//! What holds it:
//! * the two attribute doors (`EngineState::set_part_attribute`,
//!   `set_document_part_attribute`), which every panel, bulk edit, automation
//!   command and script reaches, refuse a locked key ([`refusal`]);
//! * a whole document or parts library put in place (a script's document, a
//!   fold, a mirrored library) gets the locks and the locked values carried
//!   over from the document it replaces ([`carry`], [`carry_library`]), while
//!   a library entry is still the same part (the same `sourceKey`); an undo or
//!   redo step keeps the lock list as it stands ([`carry_exact`]);
//! * nothing removes an entry.
//!
//! Deleting the part is not editing its attributes: the part goes, with them.
//! The lock holds inside the app; the saved file can be edited outside it.

use serde_json::Value;

/// The document block holding the locks.
pub const LOCKS: &str = "partAttributeLocks";

fn entry_key(entry: &Value) -> Option<&str> {
    entry.as_str().or_else(|| entry.get("key")?.as_str())
}

fn entries(document: &Value) -> &[Value] {
    document.get(LOCKS).and_then(Value::as_array).map(Vec::as_slice).unwrap_or(&[])
}

/// The keys `document` locks.
pub fn locks(document: &Value) -> Vec<String> {
    entries(document).iter().filter_map(entry_key).map(str::to_owned).collect()
}

/// Whether `document` locks `key`, or `key` would edit the lock itself. Locks
/// that cannot be read may name any key: all are locked.
pub fn is_locked(document: &Value, key: &str) -> bool {
    let unread = document.get(LOCKS).is_some_and(|locks| !locks.is_array() && !locks.is_null());
    key == LOCKS || unread || entries(document).iter().any(|entry| entry_key(entry) == Some(key))
}

/// The message a refused edit gives.
pub fn refusal(key: &str) -> String {
    format!("{key} is locked: it came with the part from its source and stays on the part")
}

/// Lock `keys` on `document` (permanent). Adds only.
pub fn lock(document: &mut Value, keys: &[&str]) {
    for key in keys {
        add_entry(document, Value::from(*key));
    }
}

fn add_entry(document: &mut Value, entry: Value) {
    let Some(key) = entry_key(&entry).map(str::to_owned) else { return };
    if is_locked(document, &key) {
        return;
    }
    let Some(object) = document.as_object_mut() else { return };
    let list = object.entry(LOCKS).or_insert_with(|| Value::Array(vec![]));
    // One that is no list cannot be read, and is kept as it is.
    if let Some(list) = list.as_array_mut() {
        list.push(entry);
    }
}

/// Put `old`'s locks and locked values back on `new`, the document replacing
/// it, and below it on every library entry that is still the same part.
/// Returns whether `new` changed.
pub fn carry(old: &Value, new: &mut Value) -> bool {
    let mut changed = false;
    if new.is_object() {
        for entry in entries(old).to_vec() {
            let Some(key) = entry_key(&entry).map(str::to_owned) else { continue };
            // The old document's entry wins over whatever the incoming one says.
            let present = entries(new).iter().find(|e| entry_key(e) == Some(key.as_str())).cloned();
            if present.as_ref() != Some(&entry) {
                if let Some(list) = new.get_mut(LOCKS).and_then(Value::as_array_mut) {
                    list.retain(|e| entry_key(e) != Some(key.as_str()));
                }
                add_entry(new, entry.clone());
                changed = true;
            }
            let attributes = crate::engine_state::PART_ATTRIBUTES;
            let was = old.get(attributes).and_then(|a| a.get(&key)).cloned();
            let now = new.get(attributes).and_then(|a| a.get(&key));
            if was.as_ref() == now {
                continue;
            }
            let object = new.as_object_mut().expect("an object");
            let record = object.entry(attributes).or_insert_with(|| Value::Object(Default::default()));
            if !record.is_object() {
                *record = Value::Object(Default::default());
            }
            let record = record.as_object_mut().expect("an object");
            match was {
                Some(value) => {
                    record.insert(key, value);
                }
                None => {
                    record.remove(&key);
                }
            }
            changed = true;
        }
    }
    if let (Some(old_library), Some(new_library)) = (old.get("partsLibrary"), new.get_mut("partsLibrary")) {
        changed |= carry_library(old_library, new_library);
    }
    changed
}

/// An undo or redo step: `new` (the snapshot) takes `current`'s lock list
/// exactly, so a step never drops a lock, and the locked values as they stand
/// now.
pub fn carry_exact(current: &Value, new: &mut Value) {
    let Some(object) = new.as_object_mut() else { return };
    match current.get(LOCKS) {
        Some(list) => {
            object.insert(LOCKS.into(), list.clone());
        }
        None => {
            object.remove(LOCKS);
        }
    }
    carry(current, new);
}

/// [`carry`] for each entry of a `partsLibrary` block present in both, when
/// it is still the same part (same `sourceKey`). Returns whether `new` changed.
pub fn carry_library(old: &Value, new: &mut Value) -> bool {
    let (Some(old), Some(new)) = (old.as_object(), new.as_object_mut()) else { return false };
    let mut changed = false;
    for (name, old_entry) in old {
        let Some(new_entry) = new.get_mut(name) else { continue };
        if old_entry.get("sourceKey") != new_entry.get("sourceKey") {
            continue;
        }
        let (Some(old_document), Some(new_document)) = (old_entry.get("document"), new_entry.get_mut("document")) else {
            continue;
        };
        if holds_locks(old_document) && carry(old_document, new_document) {
            changed = true;
        }
    }
    changed
}

/// Whether `document`, or a library entry below it, locks anything: the cheap
/// test that keeps the carry off documents that lock nothing.
pub fn holds_locks(document: &Value) -> bool {
    document.get(LOCKS).is_some()
        || document
            .get("partsLibrary")
            .and_then(Value::as_object)
            .is_some_and(|library| library.values().any(|entry| entry.get("document").is_some_and(holds_locks)))
}

