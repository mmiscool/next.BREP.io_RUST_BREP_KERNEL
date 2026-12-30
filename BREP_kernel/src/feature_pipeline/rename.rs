//! Rename a feature everywhere it is named (owner 2026-11-27: a TRUE rename).
//!
//! A feature's id is also the name of the solid it makes and the head of every
//! face, edge, frame and sketch child it publishes (`E4:S3:PROFILE_START`,
//! `CU1_PZ`, `D1:XY`, `S3:G20`, `E4:S3:PROFILE_START|E4:S3:L1_SW`). Those names
//! are what every other part of the document stores: feature params (reference
//! fields, boolean targets), sketch external references, assembly constraints,
//! PMI annotations, sheet views and dimension anchors, ports, wires, CAM,
//! simulation and instruction blocks. [`rename_feature_in_document`] rewrites
//! the id and every such name in one pass over the document, so the caller can
//! adopt the result as ONE history edit (one undo step).
//!
//! A name is rewritten per TOKEN, never as a substring:
//! - a string is split into segments at `|` (an edge between two faces) and `#`
//!   (a sheet anchor's edge), and each segment into tokens at `:`;
//! - a token is the old id, or the old id followed by `_`, `@`, `[`, `.` or `#`
//!   (`CU1_PZ`, `S1@0,0,0`, `Ext_top[0]`), which keeps `E40` and `xE4` untouched;
//! - after a component token (`ACOMP2:`), the rest of the segment names the
//!   component's own part and is never touched.
//!
//! Only the blocks that hold model entity names are walked (`NAMED_BLOCKS`;
//! in `ports`, only the keys points are placed by). Free text (labels, notes,
//! annotation text), the eCAD blocks (reference designators: `D1` is a diode
//! there), the expression and configurator blocks, the family table and the
//! parts library are left alone. The
//! `metadata` block is keyed by names; the engine keeps it apart from the
//! history and renames its keys with [`rename_name`].
//!
//! A COMPONENT renames the same way: its id heads every name of its part
//! (`ACOMP2:Part_PZ` becomes `Motor:Part_PZ`), a Pattern Component instance
//! names it inside (`APAT1.ACOMP2.i4` becomes `APAT1.Motor.i4`), and the eCAD
//! blocks' occurrence keys (`instance`, `occurrence`) follow it. Names are read
//! against the document's [`crate::ComponentNamespace`], so what follows a
//! component's id is its part's and is never rewritten.
//!
//! Refused by name, so nothing is half renamed: an id that is not a feature,
//! a pattern of components (`APAT<n>`: its instance ids are read by that
//! shape), an illegal or reserved name, a name already used in the document,
//! and an id another feature's id extends (`E4` when `E4_B` exists: its
//! references could not be told apart).

use super::aside::{Aside, Readable};
use serde_json::Value;

/// What a rename changed.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct RenameOutcome {
    /// The number of strings (and map keys) rewritten, the id itself included.
    pub rewritten: usize,
    /// The ids of the features whose params or data name the renamed one (the
    /// renamed feature excluded), in document order.
    pub referencing_features: Vec<String>,
    /// The top-level blocks other than `features` that were rewritten
    /// (`assembly`, `pmi`, `sheets`, ...), in document order.
    pub blocks: Vec<String>,
}

/// The top-level blocks that hold model entity names, walked whole (less
/// [`TEXT_KEYS`]). Every other block is left alone: the eCAD blocks (`pcb`,
/// `symbol`, `pads`, `diagram`) speak reference designators, nets and pin
/// numbers (`D1` is a diode there and a datum here), and the rest hold
/// expressions, settings, another document or no names at all.
const NAMED_BLOCKS: &[&str] = &["features", "assembly", "pmi", "sheets", "cam", "simulation", "instructions", "exploded"];

/// `ports` holds its own port and point names beside the entity names its
/// points are placed on: only these keys of it are entity names.
const PORT_NAME_KEYS: &[&str] = &["pointRef", "directionRef", "contactBody"];

/// `spotPointSets` holds the points' own ids and values beside the body and
/// face each point sits on.
const SPOT_NAME_KEYS: &[&str] = &["attachment"];

/// The parts of a drawing's saved anchor `{view}:{kind}:{solid}#{entity}`, an
/// edge's with `@{fraction}` behind it: the one reading of that text, for the
/// drawings and for the face-naming updater.
pub struct SheetAnchorParts<'a> {
    pub view: &'a str,
    /// `vertex`, `edge` or `circle`.
    pub kind: &'a str,
    pub solid: &'a str,
    /// The edge's name, or a vertex's number.
    pub entity: &'a str,
    pub fraction: Option<&'a str>,
}

/// `text` read as a drawing's anchor; `None` when it is none.
pub fn sheet_anchor_parts(text: &str) -> Option<SheetAnchorParts<'_>> {
    let mut parts = text.splitn(3, ':');
    let (view, kind, rest) = (parts.next()?, parts.next()?, parts.next()?);
    let (solid, entity) = rest.split_once('#')?;
    if view.trim().is_empty() || solid.is_empty() || entity.is_empty() || !["vertex", "edge", "circle"].contains(&kind) {
        return None;
    }
    let (entity, fraction) = match entity.rsplit_once('@').filter(|_| kind == "edge") {
        Some((entity, fraction)) => (entity, Some(fraction)),
        None => (entity, None),
    };
    Some(SheetAnchorParts { view, kind, solid, entity, fraction })
}

/// Keys whose values are free text or codes, never entity names.
const TEXT_KEYS: &[&str] = &[
    "type",
    "partName",
    "text",
    "label",
    "description",
    "notes",
    "note",
    "title",
    "comment",
    "prefix",
    "suffix",
];

/// Names the scene owns already (the origin planes).
const RESERVED: &[&str] = &["XY", "XZ", "YZ", "ORIGIN", "Math", "configurator"];

/// The longest name accepted.
pub const MAX_NAME_LEN: usize = 64;

/// Whether `name` may be given to a feature: a letter, then letters, digits or
/// `-`, at most [`MAX_NAME_LEN`] long, not reserved and not a component id.
/// `_`, `:`, `|`, `.`, `@`, `#` and spaces are refused because they are the
/// separators of the names built from an id.
pub fn validate_name(name: &str) -> Result<(), String> {
    if name.is_empty() {
        return Err("the new name is empty".into());
    }
    if name.len() > MAX_NAME_LEN {
        return Err(format!("the new name is longer than {MAX_NAME_LEN} characters"));
    }
    let mut chars = name.chars();
    if !chars.next().is_some_and(|c| c.is_ascii_alphabetic()) {
        return Err(format!("`{name}` must start with a letter"));
    }
    if let Some(bad) = name.chars().find(|c| !(c.is_ascii_alphanumeric() || *c == '-')) {
        return Err(format!(
            "`{name}` has `{bad}`: a name may hold only letters, digits and `-` (`_ : | . @ #` and spaces separate the names built from it)"
        ));
    }
    if RESERVED.contains(&name) {
        return Err(format!("`{name}` is reserved"));
    }
    if crate::is_component_reference(name) || name.starts_with("APAT") {
        return Err(format!("`{name}` has the form of a component id (ACOMP<n>, APAT<n>)"));
    }
    Ok(())
}

/// `name` with `old` renamed to `new` per the token rule, or `None` when it
/// does not name `old`.
pub fn rename_name(name: &str, old: &str, new: &str) -> Option<String> {
    rename_name_in(name, old, new, &crate::ComponentNamespace::new())
}

/// [`rename_name`] read against a document's components (`namespace`): a
/// token that is a component there (registered, or of the `ACOMP<n>` shape)
/// opens a part's own names, which are never rewritten. For a component
/// rename the namespace holds both the old and the new id.
pub fn rename_name_in(name: &str, old: &str, new: &str, namespace: &crate::ComponentNamespace) -> Option<String> {
    if old.is_empty() || !name.contains(old) {
        return None;
    }
    let mut out = String::with_capacity(name.len() + new.len());
    let mut changed = false;
    let mut segment_start = 0;
    let bytes = name.as_bytes();
    for index in 0..=bytes.len() {
        if index == bytes.len() || bytes[index] == b'|' || bytes[index] == b'#' {
            let (segment, hit) = rename_segment(&name[segment_start..index], old, new, namespace);
            changed |= hit;
            out.push_str(&segment);
            if index < bytes.len() {
                out.push(bytes[index] as char);
            }
            segment_start = index + 1;
        }
    }
    changed.then_some(out)
}

fn rename_segment(segment: &str, old: &str, new: &str, namespace: &crate::ComponentNamespace) -> (String, bool) {
    let tokens: Vec<&str> = segment.split(':').collect();
    let mut out = Vec::with_capacity(tokens.len());
    let mut changed = false;
    let mut foreign = false;
    for (index, token) in tokens.iter().enumerate() {
        if foreign {
            out.push(token.to_string());
            continue;
        }
        let renamed = rename_token(token, old, new);
        changed |= renamed.is_some();
        // A component token followed by more: the rest is the component's part.
        if index + 1 < tokens.len() && namespace.is_component(token) {
            foreign = true;
        }
        out.push(renamed.unwrap_or_else(|| token.to_string()));
    }
    (out.join(":"), changed)
}

fn rename_token(token: &str, old: &str, new: &str) -> Option<String> {
    // A Pattern Component instance names its seed inside: `APAT1.ACOMP3.i4`.
    if token.starts_with("APAT") {
        let parts: Vec<&str> = token.split('.').collect();
        if parts.len() >= 3 && parts[1..parts.len() - 1].join(".") == old && parts[parts.len() - 1].starts_with('i') {
            return Some(format!("{}.{new}.{}", parts[0], parts[parts.len() - 1]));
        }
    }
    let rest = token.strip_prefix(old)?;
    if rest.is_empty() || rest.starts_with(['_', '@', '[', '.', '#']) {
        Some(format!("{new}{rest}"))
    } else {
        None
    }
}

/// Move the record under `old` to `new`. False, and both stay, when another
/// record that differs is there already; two equal ones become one.
pub(crate) fn move_key(map: &mut serde_json::Map<String, Value>, old: &str, new: &str) -> bool {
    if map.get(new).is_some_and(|there| Some(there) != map.get(old)) {
        return false;
    }
    if let Some(record) = map.remove(old) {
        map.insert(new.to_string(), record);
    }
    true
}

/// Every string and map key the walk would rewrite: `(path, text)`.
fn walk(value: &mut Value, path: &mut Vec<String>, w: &Walk<'_>, apply: bool, hits: &mut Vec<String>) {
    match value {
        Value::String(text) => {
            if let Some(renamed) = (w.rewrite)(text) {
                hits.push(path.join("/"));
                if apply {
                    *text = renamed;
                }
            }
        }
        Value::Array(items) => {
            for (index, item) in items.iter_mut().enumerate() {
                path.push(index.to_string());
                walk(item, path, w, apply, hits);
                path.pop();
            }
        }
        Value::Object(map) => {
            let keys: Vec<String> = map.keys().cloned().collect();
            for key in keys {
                if TEXT_KEYS.contains(&key.as_str()) {
                    continue;
                }
                let renamed_key = (w.rewrite)(&key);
                path.push(key.clone());
                if renamed_key.is_some() {
                    hits.push(path.join("/"));
                }
                if let Some(child) = map.get_mut(&key) {
                    walk(child, path, w, apply, hits);
                }
                path.pop();
                if let (true, Some(renamed)) = (apply, renamed_key) {
                    if !move_key(map, &key, &renamed) {
                        w.clashes.borrow_mut().push((key, renamed));
                    }
                }
            }
        }
        _ => {}
    }
}

/// The places in `document` that name `name` (as an id or the head of a
/// derived name): `/`-joined JSON paths. Empty when the name is free.
pub fn name_uses(document: &Value, name: &str) -> Vec<String> {
    let mut probe = document.clone();
    let mut hits = Vec::new();
    let namespace = crate::component_namespace(document);
    let rewrite = |text: &str| rename_name_in(text, name, name, &namespace);
    let w = Walk { rewrite: &rewrite, occurrences: namespace.inner(name).is_some(), clashes: Default::default() };
    walk_document(&mut probe, &w, false, &mut hits);
    hits
}

/// One walk over a document's names: what each name becomes (`None`: it
/// stays), and whether the eCAD blocks' occurrence keys are walked too (a
/// component rename).
struct Walk<'a> {
    rewrite: &'a dyn Fn(&str) -> Option<String>,
    occurrences: bool,
    /// The keys that stayed because another record stands under the new one.
    clashes: std::cell::RefCell<Vec<(String, String)>>,
}

/// Rewrite every model entity name of `document` that `rewrite` maps, in the
/// blocks a rename walks (free text left alone), and collect the `/`-joined
/// paths it changed. The face-naming updater's walk (`naming_update`). Returns
/// the keys, old and new, whose records differ: both stay ([`move_key`]).
pub(crate) fn walk_names(document: &mut Value, rewrite: &dyn Fn(&str) -> Option<String>, hits: &mut Vec<String>) -> Vec<(String, String)> {
    let w = Walk { rewrite, occurrences: false, clashes: Default::default() };
    walk_document(document, &w, true, hits);
    w.clashes.into_inner()
}

/// The keys of the eCAD blocks that hold an assembly OCCURRENCE (a component
/// chain): a part's `instance`, a sub-board zone's `occurrence`. Only a
/// component rename reaches them.
const OCCURRENCE_KEYS: &[&str] = &["instance", "occurrence"];

fn walk_document(document: &mut Value, w: &Walk<'_>, apply: bool, hits: &mut Vec<String>) {
    let Some(map) = document.as_object_mut() else {
        return;
    };
    for (key, value) in map.iter_mut() {
        let mut path = vec![key.clone()];
        if NAMED_BLOCKS.contains(&key.as_str()) {
            walk(value, &mut path, w, apply, hits);
        } else if key == super::hold_later::HELD_LATER_KEY && apply {
            // What once followed a feature is renamed with the names, but it is
            // no use of one: it neither counts as a hit nor keeps a name taken.
            walk(value, &mut path, w, apply, &mut Vec::new());
            // As a table is written: in the order of the texts, each once.
            if let Some(table) = super::later_features::HeldLater::read(value) {
                *value = serde_json::json!(table.in_order());
            }
        } else if key == "ports" {
            walk_keys(value, &mut path, PORT_NAME_KEYS, w, apply, hits);
        } else if key == "spotPointSets" {
            walk_keys(value, &mut path, SPOT_NAME_KEYS, w, apply, hits);
        } else if w.occurrences && ["pcb", "diagram", "symbol", "pads"].contains(&key.as_str()) {
            walk_keys(value, &mut path, OCCURRENCE_KEYS, w, apply, hits);
        }
    }
}

/// Walk `value` rewriting only the values under `keys`, wherever they sit.
fn walk_keys(value: &mut Value, path: &mut Vec<String>, keys: &[&str], w: &Walk<'_>, apply: bool, hits: &mut Vec<String>) {
    match value {
        Value::Array(items) => {
            for (index, item) in items.iter_mut().enumerate() {
                path.push(index.to_string());
                walk_keys(item, path, keys, w, apply, hits);
                path.pop();
            }
        }
        Value::Object(map) => {
            for (key, child) in map.iter_mut() {
                path.push(key.clone());
                if keys.contains(&key.as_str()) {
                    walk(child, path, w, apply, hits);
                } else {
                    walk_keys(child, path, keys, w, apply, hits);
                }
                path.pop();
            }
        }
        _ => {}
    }
}

/// Whether the expressions text or the configurator uses `name` as a word.
fn expression_names_word(document: &Value, name: &str) -> bool {
    let word = |text: &str| {
        text.split(|c: char| !(c.is_ascii_alphanumeric() || c == '_')).any(|w| w == name)
    };
    document.get("expressions").and_then(Value::as_str).is_some_and(word)
        || document.get("configurator").and_then(Value::as_object).is_some_and(|m| m.keys().any(|k| word(k)))
}

fn feature_id(feature: &Value) -> Option<&str> {
    let params = feature.get("inputParams")?;
    ["id", "featureID"]
        .iter()
        .find_map(|key| params.get(*key).and_then(Value::as_str).filter(|id| !id.is_empty()))
}

/// Rename feature `old` to `new` throughout `document` (a history document:
/// `features`, `assembly`, `pmi`, `sheets`, ...), in place. On a refusal the
/// document is unchanged and the error says why. A block that is not
/// `readable` keeps the old name with everything else in it.
pub fn rename_feature_in_document(document: &mut Value, old: &str, new: &str, readable: Readable<'_>) -> Result<RenameOutcome, String> {
    let held: Vec<String> = document
        .as_object()
        .into_iter()
        .flatten()
        .filter(|(key, block)| *key != "partsLibrary" && !readable(key, block))
        .map(|(key, _)| key.clone())
        .collect();
    let aside = Aside::take_known(document, &held.iter().map(String::as_str).collect::<Vec<_>>());
    let outcome = rename_readable(document, old, new);
    aside.put_back(document, |_| String::new());
    outcome
}

fn rename_readable(document: &mut Value, old: &str, new: &str) -> Result<RenameOutcome, String> {
    if old == new {
        return Err(format!("`{old}` already has that name"));
    }
    validate_name(new)?;
    let features = document.get("features").and_then(Value::as_array).cloned().unwrap_or_default();
    let ids: Vec<&str> = features.iter().filter_map(feature_id).collect();
    if !ids.contains(&old) {
        return Err(format!("no feature is named `{old}`"));
    }
    if crate::feature_pipeline::is_pattern_component_id(old) {
        return Err(format!(
            "`{old}` is a pattern of components: its instances are named `{old}.<seed>.i<n>`, so a pattern keeps its APAT<n> id"
        ));
    }
    // The document's components, with the new id beside the old for a
    // component rename, so both read as one while names are rewritten.
    let mut namespace = crate::component_namespace(document);
    let component = namespace.inner(old).cloned();
    if let Some(inner) = component.clone() {
        namespace.insert(new, inner);
    }
    let rewrite = |text: &str| rename_name_in(text, old, new, &namespace);
    let w = Walk { rewrite: &rewrite, occurrences: component.is_some(), clashes: Default::default() };
    if let Some(other) = ids.iter().find(|id| **id != old && rename_name_in(id, old, new, &namespace).is_some()) {
        return Err(format!(
            "feature `{other}` has a name that starts with `{old}`: their references could not be told apart; rename `{other}` first"
        ));
    }
    for name in [old, new] {
        if expression_names_word(document, name) {
            return Err(format!(
                "`{name}` is also an expression or configurator variable: params that use it could not be told from references; rename the variable first"
            ));
        }
    }
    let taken = name_uses(document, new);
    if let Some(first) = taken.first() {
        return Err(format!("`{new}` is already a name in this document (at {first})"));
    }
    let mut hits = Vec::new();
    walk_document(document, &w, true, &mut hits);
    let mut outcome = RenameOutcome { rewritten: hits.len(), ..RenameOutcome::default() };
    for hit in &hits {
        let mut parts = hit.split('/');
        match (parts.next(), parts.next()) {
            (Some("features"), Some(index)) => {
                let id = index.parse::<usize>().ok().and_then(|i| features.get(i)).and_then(feature_id);
                if let Some(id) = id.filter(|id| *id != old) {
                    if !outcome.referencing_features.iter().any(|f| f == id) {
                        outcome.referencing_features.push(id.to_string());
                    }
                }
            }
            (Some(block), _) if block != "features" => {
                if !outcome.blocks.iter().any(|b| b == block) {
                    outcome.blocks.push(block.to_string());
                }
            }
            _ => {}
        }
    }
    Ok(outcome)
}

