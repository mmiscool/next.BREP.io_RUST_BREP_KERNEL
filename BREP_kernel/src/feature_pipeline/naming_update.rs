//! The one document updater for face names (owner 2026-12-23).
//!
//! Every sweep-style feature names its faces by one standard, the Extrude's:
//! walls `{id}:{edge}_SW`, caps `{cap_base}:{loop}_START` / `_END` under the
//! containers `{cap_base}_START` / `_END`, with `cap_base` =
//! `{id}:{sketch}:PROFILE` for a sketch profile and `{id}:{face}` for a face
//! profile. When a feature is brought onto the standard, the names it used to
//! give its faces stop resolving, and every reference an old document stores
//! (fillet and chamfer edges, sketch planes, PMI, assembly constraints,
//! ports, metadata keys) would miss.
//!
//! [`update_face_names`] is the one place that knows the old names. It runs
//! when a document is opened, before anything reads it, and rewrites every
//! old name to the name the same face has now. It reads the document alone
//! (no geometry, no rebuild): each old name is computed from the feature that
//! made it, its id and its profile. The document's `namingVersion` says which
//! steps it has had; a document without one is version 0, and saving writes
//! [`NAMING_VERSION`]. There is no other old-name lookup in the kernel.
//!
//! Every step's new names are fixed points of every step, so a document that
//! carries no version but already uses the new names (one written by a script)
//! keeps every name. It is stamped all the same if a step covers one of its
//! features; that is part of loading it, so it does not count as edited.
//! Running the updater twice changes nothing.
//!
//! Names are rewritten in the blocks [`super::rename`] walks (the same
//! `NAMED_BLOCKS`, free-text keys left alone) and in the `metadata` keys. A
//! name inside a component (`ACOMP2:…`) is the component part's own and is
//! rewritten by that part's features; the part's document in `partsLibrary`
//! is brought up to date by the same call.
//!
//! Steps:
//! 1. Emboss (`EMB`): `{id}:{loop}:CAP` -> `{id}:{sketch}:PROFILE:{loop}_END`,
//!    `{id}:{edge}:WALL` -> `{id}:{sketch}:{edge}_SW`; for a picked face
//!    `{id}:CAP` -> `{id}:{face}_END` and `{id}:W{n}` -> `{id}:EDGE_{n}_SW`. An
//!    old wall on an edge a Split Face named (`SF1:G1:WALL`) is left: no body
//!    has such an edge any more.
//! 2. Revolve (`R`), Loft (`LOFT`), Path Sweep (`SWP`): the walls
//!    `{edge}_RV` / `_LF` / `_SWP` -> `{id}:{edge}_SW` (a segment's
//!    `{edge}:{segment}` kept), the caps `{id}:{loop}_START` / `_END` ->
//!    `{cap_base}:{loop}_START` / `_END` and `{id}_START` / `_END` ->
//!    `{cap_base}_START` / `_END`. The old walls hold no feature id: a wall
//!    on a sketch edge `{sketch}:G{g}` belongs to the feature of that kind
//!    that swept the sketch (a Loft: its first section), one on a face
//!    profile's edge `A|B[n]` to the one that swept that face.
//! 3. Rib (`RIB`): by its mode, `{id}:{segment}_TOP` -> `{id}:{segment}_SW`,
//!    `{id}:{segment}_FAR` / `_A` / `_B` -> `{id}:{segment}:FAR_SW` / `:A_SW`
//!    / `:B_SW`, its caps (`{id}:A` / `B`, or `{id}:TOP` / `FAR`) ->
//!    `{id}:{sketch}:PROFILE_START` / `_END`, its ends `{id}:START` / `END`
//!    -> `{id}:{sketch}:START_SW` / `END_SW`.
//! 4. Tube (`TU`) and the gears (`GEAR.*`). `{body}` is the tube's id, with
//!    `[i]` when its path has several parts, and `_Inner` after it for a bore:
//!    `{body}_Seg{k}_S` / `_B` / `_T` -> `{body}:SEG{k}_SW` / `_START` /
//!    `_END`, `{body}_Joint{j}` -> `{body}:JOINT{j}`; rectangular,
//!    `{body}_Seg{k}_{side}` / `_Bend{j}_{side}` -> `{body}:SEG{k}:{side}_SW` /
//!    `:BEND{j}:{side}_SW`, `{body}_Start` / `_End` -> `{body}_START` / `_END`.
//!    A gear's `{id}_{role}` -> what `gear::face_name` gives that role.

use super::aside::{block_reads_without_host, Aside};
use serde_json::Value;
use std::collections::BTreeMap;

use super::held_names::{HeldNames, Reading};

/// The naming version a document has after [`update_face_names`].
pub const NAMING_VERSION: u64 = 4;

/// The top-level document key holding the version.
pub const NAMING_VERSION_KEY: &str = "namingVersion";

/// How deep `partsLibrary` documents are followed (a cycle is cut off).
const MAX_DEPTH: usize = 16;

/// Each step's version and the feature types it brings over, by short name
/// (`GEAR.`: every type that starts with it).
const STEPS: [(u64, &[&str]); 4] = [(1, &["EMB"]), (2, &["R", "LOFT", "SWP"]), (3, &["RIB"]), (4, &["TU", "GEAR."])];

/// Whether a step brings features of type `feature_type` over.
fn step_covers(feature_type: &str) -> bool {
    let feature_type = super::canonical_type(feature_type);
    STEPS.iter().flat_map(|(_, types)| types.iter()).any(|t| *t == feature_type || (t.ends_with('.') && feature_type.starts_with(t)))
}

/// What [`update_face_names`] did.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct NamingUpdate {
    /// The version the document had (0 when it carried none).
    pub from: u64,
    /// The number of strings and map keys rewritten, parts' documents included.
    pub rewritten: usize,
    /// Whether what a document wrote down of its features' followers was
    /// brought over (`held_names`): no name of a feature, so not counted above.
    pub held: bool,
    /// One sentence for each feature or block that holds an old name the update
    /// had to leave, for the user to act on.
    pub kept: Vec<String>,
}

/// Bring `document`'s face names up to [`NAMING_VERSION`], in place, and
/// stamp the version. Deterministic: the same document always gives the same
/// result; a document already at the version, or holding no feature a step
/// covers, is left as it is.
///
/// A block that cannot be read keeps every byte, at any depth, and so do
/// drawings: only the host can judge those ([`update_face_names_beside`]).
pub fn update_face_names(document: &mut Value) -> NamingUpdate {
    // Most documents hold no feature a step covers: they are only looked at.
    if !document.is_object() || !holds_covered_feature(document, 0) {
        return NamingUpdate { from: version_of(document), ..NamingUpdate::default() };
    }
    let aside = Aside::take(document, &block_reads_without_host);
    let outcome = update_face_names_beside(document, &aside);
    // This pass makes no signatures.
    aside.put_back(document, |_| String::new());
    outcome
}

/// [`update_face_names`] for a document whose unreadable blocks the caller took
/// out: a document one is held of is brought over but not stamped, so that a
/// version which reads the block brings its names over too.
pub fn update_face_names_beside(document: &mut Value, aside: &Aside) -> NamingUpdate {
    let from = version_of(document);
    let mut outcome = NamingUpdate { from, ..NamingUpdate::default() };
    // Most documents hold no feature a step covers: they are only looked at.
    if !document.is_object() || !holds_covered_feature(document, 0) {
        return outcome;
    }
    // Step by step over the whole tree: a step reads each document, and the
    // parts its components are made of, as the steps before it left them.
    let mut flags: BTreeMap<String, Flags> = BTreeMap::new();
    let mut held = HeldNames::default();
    take_held(document, 0, "", &mut held);
    for (step, _) in STEPS {
        outcome.rewritten += take_step(document, 0, step, "", &mut flags, &mut held);
    }
    // A document a step brought over is stamped, unless a component's part
    // was missing from it, or a block of it is held aside: opened again with
    // it, the document is brought over then (the names already rewritten are fixed points). A document no
    // step touched keeps its bytes.
    for (path, flags) in &flags {
        let part = path.rsplit("/partsLibrary/").next().filter(|_| !path.is_empty()).and_then(|part| part.strip_suffix("/document"));
        let part = part.map(|part| format!("Part {}: ", part.replace("~1", "/").replace("~0", "~"))).unwrap_or_default();
        outcome.kept.extend(flags.kept.iter().map(|line| format!("{part}{line}")));
        if flags.touched && !flags.incomplete && !aside.holds_of(path) {
            if let Some(Value::Object(object)) = document.pointer_mut(path) {
                object.insert(NAMING_VERSION_KEY.into(), Value::from(NAMING_VERSION));
            }
        }
    }
    outcome.held = held.changed();
    held.put_back(document);
    outcome
}

/// `document` for telling whether two states of one, both at hand, are the
/// same: under today's face names, without what opening writes down
/// ([`super::hold_later::before_held`]). A part's file may still have the old
/// names its copy in an opened assembly was brought over from. Not for a hash
/// that is kept in a file: one made earlier is of the old names.
pub fn to_compare(document: &Value) -> std::borrow::Cow<'_, Value> {
    if !step_is_due(document, 0) {
        return super::hold_later::before_held(document);
    }
    let mut named = document.clone();
    update_face_names(&mut named);
    std::borrow::Cow::Owned(super::hold_later::before_held(&named).into_owned())
}

/// Whether [`update_face_names`] has something to do in `document` or a part.
fn step_is_due(document: &Value, depth: usize) -> bool {
    if depth > MAX_DEPTH || !document.is_object() {
        return false;
    }
    (version_of(document) < NAMING_VERSION && holds_covered_feature(document, depth))
        || document
            .get("partsLibrary")
            .and_then(Value::as_object)
            .is_some_and(|library| library.values().filter_map(|entry| entry.get("document")).any(|part| step_is_due(part, depth + 1)))
}

/// What the steps did to one document of the tree.
#[derive(Default)]
struct Flags {
    touched: bool,
    incomplete: bool,
    /// [`NamingUpdate::kept`] of this document alone.
    kept: Vec<String>,
}

/// The blocks outside the history that hold names, as the user knows them.
const HOLDERS: [(&str, &str); 9] = [
    ("assembly", "An assembly constraint"),
    ("pmi", "A PMI annotation"),
    ("sheets", "A drawing sheet"),
    ("cam", "A CAM operation"),
    ("simulation", "A simulation study"),
    ("instructions", "An instruction step"),
    ("exploded", "An exploded view"),
    ("ports", "A port"),
    ("spotPointSets", "A spot point"),
];

/// The names a mate picks, in order.
fn mate_picks(mate: &Value) -> Vec<String> {
    let picks = mate.pointer("/inputParams/elements").and_then(Value::as_array);
    picks.into_iter().flatten().filter_map(Value::as_str).map(str::to_string).collect()
}

/// Takes what each mate of `assembly` recorded about its last solve out of the
/// walk, with its picks as they read now: a message, and the signatures that
/// say which picks a stored axis or reference belongs to.
fn take_mate_records(document: &mut Value) -> Vec<(Vec<String>, Value)> {
    let mates = document.pointer_mut("/assembly/constraints").and_then(Value::as_array_mut);
    mates.into_iter().flatten().map(|mate| (mate_picks(mate), mate.get_mut("persistentData").map(Value::take).unwrap_or_default())).collect()
}

/// Puts the records back, each signature with the picks as they read after the
/// walk (joined as `assembly` joins them), so that the axis an angle turns
/// about stays the stored one.
fn put_mate_records(document: &mut Value, records: Vec<(Vec<String>, Value)>) {
    let mates = document.pointer_mut("/assembly/constraints").and_then(Value::as_array_mut);
    for (mate, (old, mut record)) in mates.into_iter().flatten().zip(records) {
        let new = mate_picks(mate);
        let sorted = |picks: &[String]| { let mut picks = picks.to_vec(); picks.sort_unstable(); picks.join("\n") };
        for (key, value) in record.as_object_mut().into_iter().flatten().filter(|_| old != new) {
            let Some(text) = value.as_str() else { continue };
            *value = match key.as_str() {
                "angleAxisSignature" if text == old.join("\n") => new.join("\n").into(),
                "duplicateSignature" | "preferredOpposeSignature" if text == sorted(&old) => sorted(&new).into(),
                "mechanicalSignature" => text.replacen(&format!("|{}|", old.join(",")), &format!("|{}|", new.join(",")), 1).into(),
                _ => continue,
            };
        }
        if let Some(place) = mate.get_mut("persistentData") {
            *place = record;
        }
    }
}

/// What a link (`LINK`) keeps of the document it is linked to. Its names are
/// that document's, whose features this one does not hold: they never move.
const LINKED: [(&str, &str); 3] = [("/inputParams", "source"), ("/inputParams", "joinCurves"), ("/persistentData", "linkCache")];

/// A sentence for each link of `document` to a face or edge under an old name.
fn old_links(document: &Value) -> Vec<String> {
    let version = version_of(document);
    let links = document.get("features").and_then(Value::as_array).into_iter().flatten().filter(|feature| feature["type"] == "LINK");
    links
        .filter_map(|link| {
            let params = &link["inputParams"];
            let names = std::iter::once(&params["source"]["entity"]).chain(params["joinCurves"].as_array().into_iter().flatten());
            let name = names.filter_map(Value::as_str).find(|name| has_old_form(name, version))?;
            let part = params["source"]["document"].as_str().unwrap_or("another document");
            let id = params["id"].as_str().unwrap_or("with no name");
            Some(format!("Feature {id} links {name} of {part}, an old name that only {part} can explain; the link is kept as it was, pick it again"))
        })
        .collect()
}

/// A sentence for each component of `document` whose part is not there to say
/// what its old names mean, when a pick on it has the form of one.
fn picks_on_missing_parts(document: &Value, rules: &Rules) -> Vec<String> {
    let found: std::cell::RefCell<BTreeMap<String, Vec<String>>> = std::cell::RefCell::default();
    let look = |name: &str| -> Option<String> {
        let name = super::rename::sheet_anchor_parts(name).map_or(name, |anchor| anchor.entity);
        let (token, rest) = name.split_once(':')?;
        if !name.contains('"') && rules.is_component(token) && rules.component(token).is_none() && has_old_form(rest, 0) {
            found.borrow_mut().entry(component_id(token).to_string()).or_default().push(name.to_string());
        }
        None
    };
    // Only looked at: a mate's own records and a link's hold no picks.
    let mut copy = document.clone();
    take_mate_records(&mut copy);
    super::rename::walk_names(&mut copy, &look, &mut Vec::new());
    let sentence = |(component, names): (String, Vec<String>)| {
        let count = if names.len() == 1 { "One pick".to_string() } else { format!("{} picks", names.len()) };
        format!("{count} on component {component} could not be checked for old names, because its part is missing or cannot be read; kept as they were, the first is {}", names[0])
    };
    found.into_inner().into_iter().map(sentence).collect()
}

/// What stands before a cap's ending in `token`.
fn before_cap(token: &str) -> Option<&str> {
    ["_START", "_END"].iter().find_map(|ending| token.find(ending)).map(|at| &token[..at])
}

/// Whether `name` has a spelling that only a program before a step newer than
/// `version` gave, told from its form alone.
fn has_old_form(name: &str, version: u64) -> bool {
    let numbered = |text: &str, role: &str| text.match_indices(role).any(|(at, _)| digits(&text[at + role.len()..]) > 0);
    let ends_in = |text: &str, ending: &str| text.match_indices(ending).any(|(at, _)| at_boundary(&text[at + ending.len()..]));
    name.split(['|', '+']).any(|piece| {
        let tokens: Vec<&str> = piece.split(':').collect();
        let emboss = tokens.iter().skip(1).any(|token| {
            let role = split_suffix(token).0;
            role == "WALL" || is_wall_index(role) || (role == "CAP" && !piece.contains("]:CAP"))
        });
        let sweep = SWEEP_ENDINGS.iter().any(|(_, ending)| ends_in(piece, ending))
            || (tokens.len() == 1 && before_cap(piece).is_some())
            || tokens.windows(2).any(|two| two[0] != "PROFILE" && before_cap(two[1]).is_some_and(is_loop_key));
        let rib = tokens.iter().skip(1).any(|token| ["_TOP", "_FAR"].iter().any(|side| ends_in(token, side)) || matches!(split_suffix(token).0, "TOP" | "FAR"));
        let tube = ["_Seg", "_Bend", "_Joint"].iter().any(|role| numbered(piece, role));
        (version < 1 && emboss) || (version < 2 && sweep) || (version < 3 && rib) || (version < 4 && tube)
    })
}

fn version_of(document: &Value) -> u64 {
    document.get(NAMING_VERSION_KEY).and_then(Value::as_u64).unwrap_or(0)
}

/// Whether `document`, or a part document in its library, holds a feature a
/// step covers.
fn holds_covered_feature(document: &Value, depth: usize) -> bool {
    if depth > MAX_DEPTH {
        return false;
    }
    let features = document.get("features").and_then(Value::as_array).map(Vec::as_slice).unwrap_or(&[]);
    features.iter().any(|f| f.get("type").and_then(Value::as_str).is_some_and(step_covers))
        || document
            .get("partsLibrary")
            .and_then(Value::as_object)
            .is_some_and(|library| library.values().filter_map(|entry| entry.get("document")).any(|part| holds_covered_feature(part, depth + 1)))
}

/// Take what `document` and its parts' documents wrote down of their features'
/// followers out of the steps' way, where a step may be due.
fn take_held(document: &mut Value, depth: usize, path: &str, held: &mut HeldNames) {
    if !document.is_object() || depth > MAX_DEPTH {
        return;
    }
    if version_of(document) < NAMING_VERSION && holds_covered_feature(document, depth) {
        held.take(document, path);
    }
    if let Some(Value::Object(own)) = document.get_mut("partsLibrary") {
        for (name, entry) in own.iter_mut() {
            if let Some(part) = entry.get_mut("document") {
                take_held(part, depth + 1, &part_path(path, name), held);
            }
        }
    }
}

/// The JSON pointer of the document of part `name` in the one at `path`.
fn part_path(path: &str, name: &str) -> String {
    format!("{path}/partsLibrary/{}/document", name.replace('~', "~0").replace('/', "~1"))
}

/// Take `step` on `document` (at JSON pointer `path` in the tree) and on its
/// parts' documents. Its rules read the parts before they take the step.
fn take_step(document: &mut Value, depth: usize, step: u64, path: &str, flags: &mut BTreeMap<String, Flags>, held: &mut HeldNames) -> usize {
    if !document.is_object() || depth > MAX_DEPTH {
        return 0;
    }
    let rules = (version_of(document) < step).then(|| Rules::of_document(document, depth, step));
    let mut rewritten = 0;
    if let Some(Value::Object(own)) = document.get_mut("partsLibrary") {
        for (name, entry) in own.iter_mut() {
            if let Some(part) = entry.get_mut("document") {
                let part_path = part_path(path, name);
                rewritten += take_step(part, depth + 1, step, &part_path, flags, held);
            }
        }
    }
    if step == 1 {
        let mut kept = old_links(document);
        if let Some(rules) = rules.as_ref().filter(|rules| rules.missing_parts) {
            kept.extend(picks_on_missing_parts(document, rules));
        }
        if !kept.is_empty() {
            flags.entry(path.to_string()).or_default().kept.extend(kept);
        }
    }
    // A step that covers no feature of the document has nothing to do.
    let Some(rules) = rules.filter(|rules| !rules.is_empty()) else {
        return rewritten;
    };
    let entry = flags.entry(path.to_string()).or_default();
    entry.touched = true;
    entry.incomplete |= rules.missing_parts;
    let rewrite = |name: &str| rules.rewrite(name);
    let mut hits = Vec::new();
    let clash = |holder: &str, clashes: Vec<(String, String)>| {
        clashes.into_iter().map(|(old, new)| format!("{holder} has two different records for one face, {old} and {new}; both are kept, the one of {new} is used")).collect::<Vec<_>>()
    };
    // The sentence for a holder of names that were left: the first one.
    let left = |holder: &str| {
        let names = rules.left.take();
        names.first().map(|name| format!("{holder} picks {name}, and the document does not show which feature made that wall; the pick is kept as it was, pick it again"))
    };
    let before = held.before(document, path);
    // Each feature's names are read from its place in the history, the rest
    // from the finished model. The walk reads a document: a feature alone in one.
    if let Some(Value::Array(features)) = document.get_mut("features") {
        for (index, feature) in features.iter_mut().enumerate() {
            rules.holder.set(Some(index));
            let id = feature.pointer("/inputParams/id").and_then(Value::as_str).unwrap_or("with no name").to_string();
            let is_link = feature["type"] == "LINK";
            let linked = LINKED.map(|(place, key)| feature.pointer_mut(place).and_then(Value::as_object_mut).filter(|_| is_link).and_then(|object| object.remove(key)));
            let mut alone = serde_json::json!({ "features": [feature.take()] });
            let clashes = super::rename::walk_names(&mut alone, &rewrite, &mut hits);
            entry.kept.extend(clash(&format!("Feature {id}"), clashes));
            *feature = alone["features"][0].take();
            for ((place, key), value) in LINKED.into_iter().zip(linked) {
                if let (Some(Value::Object(object)), Some(value)) = (feature.pointer_mut(place), value) {
                    object.insert(key.into(), value);
                }
            }
            entry.kept.extend(left(&format!("Feature {id}")));
        }
    }
    if let Some(before) = before {
        held.follow(document, path, &before, &|place, name| {
            rules.holder.set(Some(place));
            let new = rules.rewrite(name);
            match (rules.left.take().is_empty(), new) {
                (false, _) if rules.doubt.get() => Reading::Doubtful,
                (true, Some(new)) => Reading::New(new),
                _ => Reading::Kept,
            }
        });
    }
    rules.holder.set(None);
    for (block, holder) in HOLDERS {
        let Some(value) = document.get_mut(block).map(Value::take) else { continue };
        let mut alone = serde_json::json!({ block: value });
        let mates = take_mate_records(&mut alone);
        entry.kept.extend(clash(holder, super::rename::walk_names(&mut alone, &rewrite, &mut hits)));
        put_mate_records(&mut alone, mates);
        document[block] = alone[block].take();
        entry.kept.extend(left(holder));
    }
    rewritten += hits.len();
    if let Some(Value::Object(metadata)) = document.get_mut("metadata") {
        let keys: Vec<String> = metadata.keys().cloned().collect();
        for key in keys {
            if let Some(new) = rules.rewrite(&key) {
                if super::rename::move_key(metadata, &key, &new) {
                    rewritten += 1;
                } else {
                    entry.kept.extend(clash("The list of colours and properties", vec![(key, new)]));
                }
            }
        }
        entry.kept.extend(left("A stored colour or property"));
    }
    rewritten
}

/// Whether a feature of type `feature_type` is one a step covers, or a
/// component (whose part may hold one): [`super::execute_history_json`]
/// brings over only a request holding one.
pub fn covers_feature_type(feature_type: &str) -> bool {
    step_covers(feature_type) || super::parts_library::is_acomp_type(feature_type)
}

/// `request` brought over, when its naming version is below
/// [`NAMING_VERSION`], it holds a feature a step covers and it has an old
/// name to rewrite, if only in what it wrote down of its followers: the door for a
/// typed caller of [`super::execute_history`] (a stored case, a test, a
/// script). `None`: run it as it is.
pub(crate) fn brought_over(request: &super::HistoryRequest) -> Option<super::HistoryRequest> {
    if request.naming_version >= NAMING_VERSION || !request.features.iter().any(|f| covers_feature_type(&f.feature_type)) {
        return None;
    }
    let mut document = serde_json::to_value(request).ok()?;
    let outcome = update_face_names(&mut document);
    if outcome.rewritten == 0 && !outcome.held {
        return None;
    }
    serde_json::from_value(document).ok()
}

/// `name`, an old name of `document`'s features, as it reads after the update
/// (`None`: unchanged). For tests and tools that hold an old name apart from
/// its document; `document` may be old or already brought over.
pub fn updated_name(document: &Value, name: &str) -> Option<String> {
    // The name rides through the update as a metadata key of a copy, with
    // every stamp taken off so each step runs (a new name is a fixed point).
    const PROBE: &str = "naming_update::updated_name";
    fn unstamp(value: &mut Value) {
        match value {
            Value::Object(object) => {
                object.remove(NAMING_VERSION_KEY);
                object.values_mut().for_each(unstamp);
            }
            Value::Array(items) => items.iter_mut().for_each(unstamp),
            _ => {}
        }
    }
    let mut probe = document.clone();
    unstamp(&mut probe);
    let object = probe.as_object_mut()?;
    let metadata = object.entry("metadata").or_insert_with(|| Value::Object(Default::default()));
    if !metadata.is_object() {
        *metadata = Value::Object(Default::default());
    }
    metadata.as_object_mut()?.insert(name.to_string(), Value::from(PROBE));
    update_face_names(&mut probe);
    let new = probe.get("metadata")?.as_object()?.iter().find(|(_, value)| value.as_str() == Some(PROBE)).map(|(key, _)| key.clone())?;
    (new != name).then_some(new)
}

/// One Emboss: what its old names are made of.
struct Emboss {
    id: String,
    /// The profile sketch (`None`: a picked face).
    sketch: Option<String>,
    /// The profile reference as stored: the picked face for a face profile.
    profile: String,
}

/// One Revolve, Loft or Path Sweep: what its old names are made of.
struct Sweep {
    id: String,
    /// Its old wall ending: `_RV`, `_LF`, `_SWP`.
    ending: &'static str,
    /// The profile sketch (a Loft's first section).
    sketch: Option<String>,
    /// The face profile (a Loft's first section) as the document stores it
    /// before the step: its old walls are named after this face's edges.
    face: Option<String>,
    /// The new cap base: `{id}:{sketch}:PROFILE`, or `{id}:{face}` with the
    /// face as it reads after the step.
    cap_base: String,
    /// Its place in the history.
    place: usize,
    built: Built,
}

/// One Rib (step 3): what its old names are made of.
struct Rib {
    id: String,
    /// The profile's name as the rib names its faces after it: the owning
    /// sketch of a segment pick, else the profile as stored.
    profile: String,
    /// Normal to Sketch (`_A` / `_B` sides, `TOP` / `FAR` caps), else
    /// Parallel (`_TOP` / `_FAR` sides, `A` / `B` caps).
    normal: bool,
}

/// What an old name of step 4 (`{id}_{role}`) belongs to.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Body {
    Tube,
    Gear,
}

/// Whether an earlier build held the faces of a feature that a name may have
/// come from.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Built {
    Yes,
    /// Its `suppress` field is written out and holds.
    No,
    /// Its `suppress` field is an expression, which is not read.
    Unknown,
}

impl Built {
    fn of(feature: &Value) -> Built {
        match feature.get("inputParams").and_then(|p| p.get("suppress")) {
            None | Some(Value::Null) | Some(Value::Bool(false)) => Built::Yes,
            Some(Value::Bool(true)) => Built::No,
            Some(Value::Number(number)) => if number.as_f64() == Some(0.0) { Built::Yes } else { Built::No },
            Some(Value::String(text)) => match (text.trim(), text.trim().parse::<f64>()) {
                ("", _) => Built::Yes,
                (_, Ok(value)) => if value == 0.0 { Built::Yes } else { Built::No },
                _ => Built::Unknown,
            },
            Some(_) => Built::Unknown,
        }
    }
}

/// The rewrite rules of one document level for one step.
#[derive(Default)]
struct Rules {
    /// The step: 1 (Emboss), 2 (Revolve, Loft, Path Sweep), 3 (Rib) or 4
    /// (Tube, gears).
    step: u64,
    emboss: BTreeMap<String, Emboss>,
    /// Step 2's features, in document order.
    sweeps: Vec<Sweep>,
    /// Step 2: the places of the features that may change a solid already
    /// there. After one, a sweep's cap can meet another sweep's wall.
    changes: Vec<usize>,
    /// Step 2, a component's part: whether the document around it may have
    /// changed the solids of the component.
    changed_around: std::cell::Cell<bool>,
    /// Step 3's Ribs, in document order.
    ribs: Vec<Rib>,
    /// Step 4's Tubes and gears, by id.
    bodies: BTreeMap<String, Body>,
    /// The Embosses of a picked face, in document order.
    face_embosses: Vec<(usize, String)>,
    /// Whether the name being read holds a wall whose maker the document does
    /// not show; the whole name is left then.
    undecided: std::cell::Cell<bool>,
    /// Whether that is a real doubt, and not only that no feature in front of
    /// the holder can have made the wall yet (`held_names::Reading`).
    doubt: std::cell::Cell<bool>,
    /// The names left for that reason.
    left: std::cell::RefCell<Vec<String>>,
    /// The place in the history of the feature whose names are read, `None`
    /// for what sees the finished model. A name that does not say which
    /// feature made it was made before its holder ([`Rules::maker`]).
    holder: std::cell::Cell<Option<usize>>,
    /// Each component's part's rules, by component id.
    components: BTreeMap<String, Rules>,
    /// Every component id of the document, its part found or not.
    component_ids: std::collections::BTreeSet<String>,
    /// Whether a component's part is missing from the document (here or in
    /// a part below).
    missing_parts: bool,
    /// Every feature id of the document (the heads a name can have).
    ids: std::collections::BTreeSet<String>,
}

impl Rules {
    fn is_empty(&self) -> bool {
        self.emboss.is_empty() && self.sweeps.is_empty() && self.ribs.is_empty() && self.bodies.is_empty() && self.components.values().all(Rules::is_empty)
    }

    /// The rules of `step` for `document` and its components' parts, each
    /// looked up as the build does (never in the installed library: the update
    /// reads the document alone).
    fn of_document(document: &Value, depth: usize, step: u64) -> Rules {
        let mut rules = Rules { step, ..Rules::default() };
        if depth > MAX_DEPTH {
            return rules;
        }
        let features = document.get("features").and_then(Value::as_array).map(Vec::as_slice).unwrap_or(&[]);
        let text = |feature: &Value, key: &str| {
            feature.get("inputParams").and_then(|p| p.get(key)).and_then(Value::as_str).map(str::trim).filter(|t| !t.is_empty()).map(str::to_string)
        };
        let kind = |feature: &Value| super::canonical_type(feature.get("type").and_then(Value::as_str).unwrap_or_default()).to_string();
        let sketches: Vec<String> = features.iter().filter(|f| kind(f) == "S").filter_map(|f| text(f, "id")).collect();
        for (index, feature) in features.iter().enumerate() {
            if let Some(id) = text(feature, "id") {
                rules.ids.insert(id);
            }
            let kind = kind(feature);
            if step == 2 {
                rules.add_sweep(index, feature, &kind, &sketches);
                if !leaves_solids_alone(&kind, &feature["inputParams"]) {
                    rules.changes.push(index);
                }
            }
            if step == 4 {
                if kind == "TU" {
                    rules.bodies.insert(text(feature, "id").unwrap_or_else(|| "Tube".into()), Body::Tube);
                } else if let (true, Some(id)) = (super::is_gear_type(&kind), text(feature, "id")) {
                    rules.bodies.insert(id, Body::Gear);
                }
            }
            if step == 3 && kind == "RIB" {
                let id = text(feature, "id").unwrap_or_else(|| "RIB".into());
                let Some(profile) = super::features::common::first_reference_name(feature.get("inputParams").and_then(|p| p.get("profile"))) else {
                    continue;
                };
                // As the kernel names it: the alias base, then the owning
                // sketch of a segment pick (`{sketch}:G{g}`).
                let profile = super::canonical_sketch_name(&profile).to_string();
                let profile = match profile.rsplit_once(':') {
                    Some((owner, tail)) if tail.len() > 1 && tail.starts_with('G') && sketches.iter().any(|s| s == owner) => owner.to_string(),
                    _ => profile,
                };
                let normal = text(feature, "extrusionDirection").is_some_and(|d| d.eq_ignore_ascii_case("NORMAL_TO_SKETCH"));
                rules.ribs.push(Rib { id, profile, normal });
            }
            if kind == "EMB" && step == 1 {
                let id = text(feature, "id").unwrap_or_else(|| "EMB".into());
                let Some(profile) = super::features::common::first_reference_name(feature.get("inputParams").and_then(|p| p.get("profile"))) else {
                    continue;
                };
                let canonical = super::canonical_sketch_name(&profile).to_string();
                let sketch = sketches.iter().any(|s| *s == canonical).then_some(canonical);
                if sketch.is_none() {
                    rules.face_embosses.push((index, id.clone()));
                }
                rules.emboss.insert(id.clone(), Emboss { id, sketch, profile });
            } else if super::parts_library::is_acomp_type(&kind) {
                let Some(id) = text(feature, "id") else { continue };
                rules.component_ids.insert(id.clone());
                let Some(part) = text(feature, "partName") else {
                    rules.missing_parts = true;
                    continue;
                };
                match super::parts_library::own_part(document, &part) {
                    Some(part_document) => {
                        let inner = Rules::of_document(part_document, depth + 1, step);
                        rules.missing_parts |= inner.missing_parts;
                        if !inner.is_empty() {
                            rules.components.insert(id, inner);
                        }
                    }
                    None => rules.missing_parts = true,
                }
            }
        }
        // A picked face's cap is named after the face as the profile names it
        // NOW: a profile that is itself an old name (another Emboss's cap) is
        // read as it reads after the update.
        // In document order: the Embosses it is made of are read before it.
        for at in 0..rules.face_embosses.len() {
            let (index, id) = &rules.face_embosses[at];
            rules.holder.set(Some(*index));
            let id = id.clone();
            let profile = rules.emboss.get(&id).and_then(|emboss| rules.rewrite(&emboss.profile));
            if let (Some(profile), Some(emboss)) = (profile, rules.emboss.get_mut(&id)) {
                emboss.profile = profile;
            }
        }
        rules.holder.set(None);
        rules.left.take();
        rules
    }

    /// Which of the features `(place, built, feature)` that may have made a
    /// bare name did: the last one before the name's holder, as the build then
    /// gave the name to the last that made it. A suppressed one counts only when
    /// it is the only one: the pick is then found again once it is switched on.
    /// `None`: none stands before the holder, or more than one answer is left.
    fn maker<T>(&self, candidates: impl Iterator<Item = (usize, Built, T)>) -> Option<T> {
        let (mut suppressed, mut candidates): (Vec<_>, Vec<_>) = candidates.filter(|(place, ..)| self.before_holder(*place)).partition(|(_, built, _)| *built == Built::No);
        if candidates.is_empty() && suppressed.len() == 1 {
            return suppressed.pop().map(|(.., maker)| maker);
        }
        let several = candidates.len() > 1;
        candidates.pop().filter(|(_, built, _)| !several || *built == Built::Yes).map(|(.., maker)| maker)
    }

    /// `name` rewritten, or `None` when it holds no old name.
    fn rewrite(&self, name: &str) -> Option<String> {
        if self.is_empty() {
            return None;
        }
        // Encoded data (a link's stored geometry) is no name.
        if name.contains('"') {
            return None;
        }
        // The edge of a drawing's anchor, with the text around it kept.
        let (head, entity, tail) = match super::rename::sheet_anchor_parts(name) {
            Some(anchor) if anchor.kind == "vertex" => return None,
            Some(anchor) => {
                let head = anchor.view.len() + anchor.kind.len() + anchor.solid.len() + 3;
                (&name[..head], anchor.entity, &name[head + anchor.entity.len()..])
            }
            None => ("", name, ""),
        };
        let new = self.rewrite_entity(entity);
        if self.undecided.get() {
            self.left.borrow_mut().push(entity.to_string());
        }
        new.map(|new| format!("{head}{new}{tail}"))
    }

    /// One face or edge name; `None` when it holds no old name, or one that is
    /// left ([`Rules::undecided`]).
    fn rewrite_entity(&self, name: &str) -> Option<String> {
        self.undecided.set(false);
        self.doubt.set(false);
        // A feature's own id is that object, however much it looks like a face.
        if self.ids.contains(name) {
            return None;
        }
        let new = if name.contains('#') { self.unread(name) } else { self.respelled(name) };
        new.filter(|_| !self.undecided.get())
    }

    /// The name being read is left if `doubt`.
    fn doubt_if(&self, doubt: bool) {
        self.undecided.set(self.undecided.get() || doubt);
        self.doubt.set(self.doubt.get() || doubt);
    }

    fn respelled(&self, name: &str) -> Option<String> {
        // A component's face and edge names carry its id once, in front of
        // the whole name (`ACOMP2:A|B[n]`): the rest is the part's own name,
        // read by the part's rules only.
        if let Some((token, rest)) = name.split_once(':') {
            if self.is_component(token) {
                return self.of_component(token, |inner| inner.rewrite_entity(rest)).map(|new| format!("{token}:{new}"));
            }
        }
        if name.contains(BLEND_CORNER) {
            return self.corner_spelled(name).unwrap_or_else(|| self.unread(name)).filter(|new| new != name);
        }
        // Read as the kernel built it: each face respelled and every pair,
        // nested ones too, sorted again (a pair's `[n]` carries over).
        let Some(shape) = Shape::of(name, self, false) else { return self.unread(name) };
        Some(self.spelled(&shape, name)).filter(|new| new != name)
    }

    /// A name that does not read as one face or edge to its last character is
    /// never rewritten. It is reported when a piece of it is an old name.
    fn unread(&self, name: &str) -> Option<String> {
        let wall = |sweep: &Sweep| sweep.face.is_some() && name.contains(&format!("]{}", sweep.ending));
        let old = self.sweeps.iter().any(wall) || name.split(['|', '+', '#']).any(|piece| self.rewrite_face(piece, piece).is_some());
        self.doubt_if(old);
        None
    }

    /// The shape's text with each face respelled and every pair sorted again
    /// (a seam's `BOUNDARY` stays second). In step 2 an old Revolve, Loft or
    /// Path Sweep wall on a face profile's edge (`A|B[n]_RV`, a segment's
    /// `A|B[n]:{segment}_SWP`) gets its feature's id and `_SW`. `whole` is the
    /// name the shape is part of.
    fn spelled(&self, shape: &Shape, whole: &str) -> String {
        let (head, left, right, count, tail) = match shape {
            Shape::Face(text) => return self.rewrite_face(text, whole).unwrap_or_else(|| text.to_string()),
            Shape::Pair { head, left, right, count, tail } => (head, left, right, count, tail),
        };
        let (a, b) = (self.spelled(left, whole), self.spelled(right, whole));
        // A name nothing changes in keeps its order.
        let changed = a != left.text() || b != right.text();
        let pair = if changed && b < a && !matches!(**right, Shape::Face("BOUNDARY")) { format!("{b}|{a}") } else { format!("{a}|{b}") };
        if let Some((segment, ending, rest)) = self.wall_tail(tail).filter(|(_, ending, _)| self.step == 2 && old_ending(ending)) {
            let (left, right) = (left.text(), right.text());
            let on_edge = self.sweeps.iter().filter(|sweep| sweep.ending == ending && sweep.face.as_deref().is_some_and(|face| face == left || face == right));
            let nobody = on_edge.clone().next().is_none();
            if let Some(sweep) = self.owner(on_edge, whole) {
                return format!("{head}{}:{pair}{count}{segment}_SW{rest}", sweep.id);
            }
            // Nobody in the document swept a face of this edge.
            self.doubt_if(nobody);
        }
        format!("{head}{pair}{count}{tail}")
    }

    /// One face name with no `|` in it. Every place an old name can start in it
    /// is read; what stands in front must be other features' ids.
    fn rewrite_face(&self, face: &str, whole: &str) -> Option<String> {
        let before = self.undecided.get();
        let (mut found, mut unsure, mut doubtful) = (Vec::new(), false, false);
        for at in token_starts(face) {
            let (head, text) = face.split_at(at);
            // What follows a `PROFILE` is the end of a new name.
            if head.ends_with("PROFILE:") {
                break;
            }
            // A component's name continues in its part's own names, which
            // only the part's rules read (none, when its part is missing).
            if let Some((token, rest)) = text.split_once(':').filter(|(token, _)| self.is_component(token)) {
                self.undecided.set(before || unsure);
                let new = self.of_component(token, |inner| inner.rewrite_face(rest, rest))?;
                if !self.heads(head) || !found.is_empty() {
                    self.doubt_if(true);
                    return None;
                }
                return Some(format!("{head}{token}:{new}"));
            }
            self.undecided.set(false);
            let read = match self.step {
                1 => self.emboss_name_at(text),
                2 => self.sweep_name_at(text, whole),
                3 => self.one_reading(text, self.ribs.iter().filter_map(|rib| rib.old_name(text)).collect(), None),
                _ => self.one_reading(text, self.bodies.iter().filter_map(|(id, body)| body.old_name(id, text)).collect(), None),
            };
            let left = self.undecided.get();
            if read.is_none() && !left {
                continue;
            }
            if !self.heads(head) {
                doubtful = true;
                continue;
            }
            unsure |= left;
            found.extend(read.map(|(end, new)| format!("{head}{new}{}", &text[end..])));
        }
        let one = found.len() == 1 && !unsure;
        self.undecided.set(before || unsure);
        self.doubt_if(found.len() > 1 || (found.is_empty() && doubtful));
        found.pop().filter(|_| one)
    }

    /// The one of `readings` (how much of `text` is an old name, and its new
    /// name) that leaves nothing of `text` unread. An old name that two
    /// features may have made, or with something unknown behind it, is left;
    /// one inside another feature's id is no old name at all (`G_B2_S` of a
    /// cylinder `G_B2` beside a gear `G`). `broken`: how much of `text` a
    /// reading took that stopped inside the name.
    fn one_reading(&self, text: &str, readings: Vec<(usize, String)>, broken: Option<usize>) -> Option<(usize, String)> {
        let longest = readings.iter().map(|(end, _)| *end).chain(broken).max()?;
        let mut whole: Vec<(usize, String)> = readings.into_iter().filter(|(end, _)| self.ends(&text[*end..])).collect();
        whole.dedup();
        let other = self.ids.iter().any(|id| id.len() >= longest && text.strip_prefix(id.as_str()).is_some_and(at_boundary));
        if whole.len() == 1 && !other {
            return whole.pop();
        }
        self.doubt_if(!whole.is_empty() || !other);
        None
    }

    /// Whether `tokens` (each with its `:`) are what other features put in
    /// front of a face name: their ids, and a blend's `BLEND`.
    fn heads(&self, mut tokens: &str) -> bool {
        while !tokens.is_empty() {
            tokens = match tokens.strip_prefix("BLEND:") {
                Some(rest) => rest,
                None => match self.id_head(tokens) {
                    0 => return false,
                    length => &tokens[length..],
                },
            };
        }
        true
    }

    /// The length of the feature id `text` starts with, with its `:`; the
    /// longest, as an id in a file may hold a `:`. 0: it starts with none.
    fn id_head(&self, text: &str) -> usize {
        self.ids.iter().filter(|id| text.strip_prefix(id.as_str()).is_some_and(|rest| rest.starts_with(':'))).map(|id| id.len() + 1).max().unwrap_or(0)
    }

    /// Whether `rest` is nothing but endings a face name gets behind it.
    fn ends(&self, mut rest: &str) -> bool {
        while !rest.is_empty() {
            match self.ending(rest) {
                0 => return false,
                length => rest = &rest[length..],
            }
        }
        true
    }

    /// The length of the ending `rest` starts with, 0 for none. These are all
    /// there are: a count `[n]` or `_{n}`, Shell's `_Offset`, the wall and cap
    /// endings of a feature that took the face as its profile, a blend's folded
    /// `:CAP`, a copy's `::{id}`, and a Split Face piece's `:{id}:{sides}`.
    fn ending(&self, rest: &str) -> usize {
        if let Some(inside) = rest.strip_prefix('[') {
            let count = digits(inside);
            return if count > 0 && inside[count..].starts_with(']') { count + 2 } else { 0 };
        }
        if let Some(ending) = ["_Offset", "_START", "_END", "_SWP", "_SW", "_RV", "_LF", ":CAP"].iter().find(|ending| rest.starts_with(**ending)) {
            return ending.len();
        }
        if let Some(count) = rest.strip_prefix('_').map(digits).filter(|count| *count > 0) {
            return count + 1;
        }
        let id_at = |text: &str| self.ids.iter().filter(|id| text.strip_prefix(id.as_str()).is_some_and(at_boundary)).map(String::len).max().unwrap_or(0);
        if let Some(copy) = rest.strip_prefix("::") {
            let plain = copy.bytes().take_while(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'-')).count();
            return match id_at(copy).max(plain) {
                0 => 0,
                length => length + 2,
            };
        }
        let Some(piece) = rest.strip_prefix(':') else { return 0 };
        let id = id_at(piece);
        let Some(sides) = piece[id..].strip_prefix(':').filter(|_| id > 0) else { return 0 };
        match sides_length(sides) {
            0 => 0,
            length => id + 2 + length,
        }
    }

    /// A wall's `tail` past its edge's `[n]`, read whole: the path segment
    /// `:{edge}` or side it is keyed by (or nothing), its own ending, the rest.
    fn wall_tail<'t>(&self, tail: &'t str) -> Option<(&'t str, &'t str, &'t str)> {
        const SIDES: [&str; 6] = ["START", "END", "FAR", "A", "B", "RIM"];
        let (at, ending) = ["_SWP", "_SW", "_RV", "_LF", "_TOP", "_FAR"].iter().filter_map(|ending| tail.find(ending).map(|at| (at, *ending))).min_by_key(|(at, _)| *at)?;
        let (segment, rest) = (&tail[..at], &tail[at + ending.len()..]);
        let known = segment.is_empty() || segment.strip_prefix(':').is_some_and(|key| SIDES.contains(&key) || self.is_path_segment(ending, key));
        (known && self.ends(rest)).then_some((segment, ending, rest))
    }

    /// Whether `text` is a curve of a feature of this document, as a sketch, a
    /// path or a helix names it: `{id}`, `{id}:G{g}`, `{id}:HelixEdge`.
    fn is_curve(&self, text: &str) -> bool {
        let id = self.id_head(text);
        self.ids.contains(text) || (id > 0 && (matches!(&text[id..], "HelixEdge" | "SplineEdge") || is_edge_key(&text[id..])))
    }

    /// Whether a wall with `ending` can be keyed by the path segment `text`. A
    /// Revolve has none; a Loft counts the walls of a guide curve that a middle
    /// section crosses (`{id}:G{g}:{span}`).
    fn is_path_segment(&self, ending: &str, text: &str) -> bool {
        let spanned = || text.rsplit_once(':').is_some_and(|(curve, span)| !span.is_empty() && digits(span) == span.len() && self.is_curve(curve));
        ending != "_RV" && (self.is_curve(text) || (ending != "_SWP" && spanned()))
    }

    /// The old Emboss name `text` starts with: its length and its new name.
    fn emboss_name_at(&self, text: &str) -> Option<(usize, String)> {
        let mut readings: Vec<(usize, String)> = Vec::new();
        let mut broken = None;
        for emboss in self.emboss.values() {
            match emboss.old_name(text) {
                Some((end, Some(new))) => readings.push((end, new)),
                Some((end, None)) => broken = broken.max(Some(end)),
                None => {}
            }
        }
        self.one_reading(text, readings, broken)
    }

    fn before_holder(&self, place: usize) -> bool {
        self.holder.get().is_none_or(|holder| place < holder)
    }

    /// The rules of the component `token` names: a component id, or a Pattern
    /// Component instance `APAT1.{seed}.i4` (its seed's part).
    fn component(&self, token: &str) -> Option<&Rules> {
        self.components.get(component_id(token))
    }

    /// What `read` makes of a name with the rules of the component `token`.
    fn of_component(&self, token: &str, read: impl Fn(&Rules) -> Option<String>) -> Option<String> {
        let inner = self.component(token)?;
        inner.undecided.set(false);
        inner.doubt.set(false);
        inner.changed_around.set(self.changed_around.get() || self.changes.iter().any(|&place| self.before_holder(place)));
        let new = read(inner);
        self.undecided.set(self.undecided.get() || inner.undecided.get());
        self.doubt_if(inner.doubt.get());
        new
    }

    /// Whether `token` names a component of the document, its part found or not.
    fn is_component(&self, token: &str) -> bool {
        self.component_ids.contains(component_id(token))
    }
}

/// Step 2's feature types and their old wall endings.
const SWEEP_ENDINGS: [(&str, &str); 3] = [("R", "_RV"), ("LOFT", "_LF"), ("SWP", "_SWP")];

/// Whether `ending` is a wall ending of step 2's old names.
fn old_ending(ending: &str) -> bool {
    SWEEP_ENDINGS.iter().any(|(_, old)| *old == ending)
}

fn digits(text: &str) -> usize {
    text.bytes().take_while(u8::is_ascii_digit).count()
}

/// `G{g}` with a kink piece `.{k}`, or a sketch text's `Gtext:{n}:{n}:{n}`: a
/// curve's key within its sketch.
fn is_edge_key(key: &str) -> bool {
    let numbers = |text: &str, by: char| text.split(by).all(|part| !part.is_empty() && digits(part) == part.len());
    key.strip_prefix("Gtext:").is_some_and(|rest| numbers(rest, ':')) || key.strip_prefix('G').is_some_and(|rest| numbers(rest, '.'))
}

/// Whether a feature with these `inputParams` leaves every solid already there
/// as it is: it makes none, or one of its own. A feature not listed is taken to
/// change one.
fn leaves_solids_alone(kind: &str, params: &Value) -> bool {
    const DRAWS: [&str; 7] = ["S", "S3D", "SP", "D", "P", "WP", "HX"];
    const BUILDS: [&str; 13] = ["P.CU", "P.S", "P.CY", "P.CO", "P.T", "P.PY", "E", "R", "TU", "FRAME", "FRAME.PLATE", "LOFT", "SWP"];
    let operation = params.get("boolean").and_then(|boolean| boolean.get("operation"));
    let alone = operation.is_none_or(|operation| operation.as_str().is_some_and(|operation| operation.eq_ignore_ascii_case("NONE")));
    DRAWS.contains(&kind) || super::parts_library::is_acomp_type(kind) || (BUILDS.contains(&kind) && alone)
}

/// What may follow a face name inside a longer name: its end, an index or
/// position, a namespace or another feature's ending.
fn at_boundary(rest: &str) -> bool {
    rest.is_empty() || rest.starts_with(['_', '[', ':', '@'])
}

/// The length of a Rib segment's name past its profile: `:G{g}` or `[{i}]`,
/// then a kink piece `.{k}`; 0 for the profile itself.
fn segment_tail(after: &str) -> usize {
    let mut length = if let Some(rest) = after.strip_prefix(":G") {
        match digits(rest) {
            0 => return 0,
            n => 2 + n,
        }
    } else if let Some(rest) = after.strip_prefix('[') {
        match digits(rest) {
            n if n > 0 && rest[n..].starts_with(']') => n + 2,
            _ => return 0,
        }
    } else {
        0
    };
    if let Some(rest) = after[length..].strip_prefix('.') {
        if digits(rest) > 0 {
            length += 1 + digits(rest);
        }
    }
    length
}

/// The byte offsets in `name` where a `:`-token starts.
fn token_starts(name: &str) -> impl Iterator<Item = usize> + '_ {
    std::iter::once(0).chain(name.match_indices(':').map(|(at, _)| at + 1)).filter(move |at| *at < name.len())
}

/// `L{k}` with dots between loops (`L1.L5`): an old cap's loop key.
fn is_loop_key(token: &str) -> bool {
    token.split('.').all(|part| part.len() > 1 && part.starts_with('L') && part[1..].bytes().all(|b| b.is_ascii_digit()))
}

/// The old role `text` starts with (what follows `{id}` in an old gear face
/// name, past its `_`): its length. Each builder's roles are one or two
/// capitals and a number, a few whole faces, and a flange's faces.
fn gear_role(text: &str) -> Option<usize> {
    let ends = |length: usize| at_boundary(&text[length..]).then_some(length);
    for flange in ["FL1_", "FL2_"] {
        if let Some(rest) = text.strip_prefix(flange) {
            return ["OD", "F", "B"].iter().find(|role| rest.starts_with(*role)).and_then(|role| ends(flange.len() + role.len()));
        }
    }
    let letters = text.bytes().take_while(u8::is_ascii_uppercase).count();
    let number = digits(&text[letters..]);
    let role = &text[..letters];
    let whole = number == 0 && matches!(role, "F" | "B" | "OD" | "BASE" | "FRONT" | "BACK");
    let numbered = number > 0 && (matches!(letters, 1 | 2) || role == "FACE");
    (whole || numbered).then(|| ends(letters + number)).flatten()
}

/// The new name of the old Tube face `text` starts with, `text` being what
/// follows `body` (the tube's id and its `[i]`): its length and the name.
fn tube_face(body: &str, text: &str) -> Option<(usize, String)> {
    use super::features::tube::{self, rect as tube_rect};
    let number = |text: &str| -> Option<(usize, usize)> {
        let digits = text.bytes().take_while(u8::is_ascii_digit).count();
        text[..digits].parse().ok().map(|value| (digits, value))
    };
    for (old, end) in [("_Start", false), ("_End", true)] {
        if text.strip_prefix(old).is_some_and(at_boundary) {
            return Some((old.len(), tube_rect::end_face_name(body, end)));
        }
    }
    let (inner, rest) = match text.strip_prefix("_Inner") {
        Some(rest) => (tube::INNER, rest),
        None => ("", text),
    };
    let head = text.len() - rest.len();
    if let Some(rest) = rest.strip_prefix("_Joint") {
        let (digits, joint) = number(rest)?;
        return at_boundary(&rest[digits..]).then(|| (head + "_Joint".len() + digits, tube::joint_face_name(body, inner, joint)));
    }
    let (old, label) = if rest.starts_with("_Seg") { ("_Seg", "SEG") } else { ("_Bend", "BEND") };
    let (digits, index) = number(rest.strip_prefix(old)?)?;
    let start = head + old.len() + digits;
    let role = text[start..].strip_prefix('_')?;
    for side in ["Left", "Right", "Top", "Bottom", "C0", "C1", "C2", "C3"] {
        if inner.is_empty() && role.strip_prefix(side).is_some_and(at_boundary) {
            return Some((start + 1 + side.len(), tube_rect::side_face_name(body, &format!("{label}{index}"), side)));
        }
    }
    let (letter, face) = [("S", tube::SegmentFace::Wall), ("B", tube::SegmentFace::Start), ("T", tube::SegmentFace::End)]
        .into_iter()
        .find(|(letter, _)| label == "SEG" && role.strip_prefix(letter).is_some_and(at_boundary))?;
    Some((start + 1 + letter.len(), tube::segment_face_name(body, inner, index, face)))
}

/// What names a blend's corner patch, `{id}:BLEND:CORNER:{edge}+{edge}…`: it
/// is named after the edges that meet there, sorted.
const BLEND_CORNER: &str = ":BLEND:CORNER:";

impl Rules {
    /// A name holding a blend corner: the corner patch itself, or an edge
    /// between it and another face (`A|{corner}[n]`, `{corner}|B[n]`). `None`
    /// when it does not read as one.
    fn corner_spelled(&self, name: &str) -> Option<Option<String>> {
        let marker = name.find(BLEND_CORNER)?;
        let start = name[..marker].rfind('|').map_or(0, |at| at + 1);
        let edges = marker + BLEND_CORNER.len();
        // The corner's last edge `A|B[n]` ends the patch's name: at the first
        // `]` past its `|` that the name, a count, an ending or a face follows.
        let last = name[edges..].rfind('+').map_or(edges, |at| edges + at + 1);
        let pipe = last + name[last..].find('|')?;
        let (end, copy) = name[pipe..].match_indices(']').map(|(at, _)| pipe + at + 1).find_map(|end| {
            let mut copy = end;
            while !name[copy..].starts_with('[') {
                match self.ending(&name[copy..]) {
                    0 => break,
                    length => copy += length,
                }
            }
            let rest = &name[copy..];
            (rest.is_empty() || rest.starts_with('|') || rest.starts_with('[')).then_some((end, copy))
        })?;
        let reads = |text: &str, face: bool| Shape::of(text, self, face).is_some();
        if !self.heads(&name[start..=marker]) || !name[edges..end].split('+').all(|edge| reads(edge, false)) {
            return None;
        }
        let new = |text: &str| self.respelled(text).unwrap_or_else(|| text.to_string());
        let mut sorted: Vec<String> = name[edges..end].split('+').map(new).collect();
        sorted.sort_unstable();
        // What stands behind the edges belongs to the patch.
        let corner = format!("{}{}{}", &name[start..edges], sorted.join("+"), &name[end..copy]);
        let pair = |a: String, b: String| if b < a { format!("{b}|{a}") } else { format!("{a}|{b}") };
        let rest = &name[copy..];
        let is_count = |text: &str| text.starts_with('[') && self.ending(text) == text.len();
        Some(Some(match (start.checked_sub(1), rest.strip_prefix('|')) {
            (Some(left), None) if is_count(rest) && reads(&name[..left], true) => format!("{}{rest}", pair(new(&name[..left]), corner)),
            (None, Some(right)) => {
                let (right, count) = right.split_at(right.rfind('[')?);
                match right {
                    _ if !is_count(count) => return None,
                    "BOUNDARY" => format!("{corner}|{right}{count}"),
                    _ if reads(right, true) => format!("{}{count}", pair(corner, new(right))),
                    _ => return None,
                }
            }
            (None, None) if rest.is_empty() || is_count(rest) => format!("{corner}{rest}"),
            _ => return None,
        }))
    }
}

impl Body {
    /// The old Tube or gear face name of the feature `id` that `text` starts
    /// with: its length and its new name.
    fn old_name(self, id: &str, text: &str) -> Option<(usize, String)> {
        let rest = text.strip_prefix(id)?;
        match self {
            Body::Gear => {
                let role = gear_role(rest.strip_prefix('_')?)?;
                let old = 1 + role;
                Some((id.len() + old, super::features::gear::face_name(id, &rest[1..old])))
            }
            Body::Tube => {
                // One part of several: `{id}[i]_…`.
                let part = match rest.strip_prefix('[') {
                    Some(inside) => {
                        let count = digits(inside);
                        if count == 0 || !inside[count..].starts_with(']') {
                            return None;
                        }
                        count + 2
                    }
                    None => 0,
                };
                let body = &text[..id.len() + part];
                tube_face(body, &rest[part..]).map(|(length, new)| (body.len() + length, new))
            }
        }
    }
}

impl Rib {
    /// The old Rib face name `text` starts with: its length and its new name.
    fn old_name(&self, text: &str) -> Option<(usize, String)> {
        // Behind a `:` a new name goes on (`rib1:A:PROFILE_START` for a sketch
        // named `A`), unless it is a copy's or a blend's ending.
        let ends = |rest: &str| at_boundary(rest) && !rest.starts_with(':') || rest.starts_with("::") || rest.starts_with(":CAP");
        let rest = text.strip_prefix(self.id.as_str())?.strip_prefix(':')?;
        let head = self.id.len() + 1;
        let (tag, profile) = (format!("{}:", self.id), self.profile.as_str());
        let caps: [(&str, &str); 2] = if self.normal { [("TOP", "_START"), ("FAR", "_END")] } else { [("A", "_START"), ("B", "_END")] };
        let roles: [(&str, Option<&str>); 2] = if self.normal { [("_A", Some("A")), ("_B", Some("B"))] } else { [("_TOP", None), ("_FAR", Some("FAR"))] };
        // A side along a segment, `{segment}{role}`, the segment one of
        // the profile's (`{sketch}:G{g}`, a kink piece `.{k}`, or the
        // profile itself, indexed when it published no names). Read
        // before a cap: `A[0]_TOP` of a profile `A` is a side.
        if let Some(after) = rest.strip_prefix(profile) {
            let segment_len = profile.len() + segment_tail(after);
            let segment = &rest[..segment_len];
            for (old, side) in roles {
                if rest[segment_len..].strip_prefix(old).is_some_and(ends) {
                    let new = match side {
                        None => crate::WallNames::wall(&tag, segment),
                        Some(side) => crate::WallNames::segment_wall(&tag, segment, side),
                    };
                    return Some((head + segment_len + old.len(), new));
                }
            }
        }
        // A name shaped like one of the profile's segments is never a cap
        // or an end (`R9:A[0]_SW` of a profile `A`).
        if rest.strip_prefix(profile).is_some_and(|after| segment_tail(after) > 0) {
            return None;
        }
        for (old, ending) in caps {
            if rest.strip_prefix(old).is_some_and(ends) {
                return Some((head + old.len(), format!("{tag}{profile}:PROFILE{ending}")));
            }
        }
        for end in ["START", "END"] {
            if rest.strip_prefix(end).is_some_and(ends) {
                return Some((head + end.len(), crate::WallNames::segment_wall(&tag, profile, end)));
            }
        }
        None
    }
}

impl Rules {
    /// Note a Revolve, Loft or Path Sweep (step 2).
    fn add_sweep(&mut self, place: usize, feature: &Value, kind: &str, sketches: &[String]) {
        let params = feature.get("inputParams");
        let id = params.and_then(|p| p.get("id")).and_then(Value::as_str).map(str::trim).filter(|t| !t.is_empty());
        let profile = params
            .and_then(|p| p.get("profile").or_else(|| p.get("profiles")))
            .and_then(|value| super::features::common::first_reference_name(Some(value)));
        let Some(profile) = profile else { return };
        let canonical = super::canonical_sketch_name(&profile).to_string();
        let sketch = sketches.iter().any(|s| *s == canonical).then_some(canonical);
        let Some(&(_, ending)) = SWEEP_ENDINGS.iter().find(|(t, _)| *t == kind) else { return };
        // The defaults of an unnamed feature, as each builds them.
        let id = match (id, kind) {
            (Some(id), _) => id.to_string(),
            (None, "LOFT") => "Loft".to_string(),
            (None, "SWP") => "PathSweep".to_string(),
            (None, _) => return,
        };
        let cap_base = match &sketch {
            Some(sketch) => format!("{id}:{sketch}:PROFILE"),
            // The face as it reads after the step: a face of an earlier sweep
            // is named by the rules made so far, of the features before it.
            None => format!("{id}:{}", self.rewrite(&profile).unwrap_or_else(|| profile.clone())),
        };
        let face = sketch.is_none().then(|| profile.clone());
        self.sweeps.push(Sweep { id, ending, sketch, face, cap_base, place, built: Built::of(feature) });
    }

    /// The sweep an old wall belongs to among `candidates`, of those before the
    /// name's holder. While they are bodies of their own it is the one whose
    /// cap stands across the edge in the name (one, read whole), else, if they swept one
    /// profile, their [`Rules::maker`]. Once a feature may have joined or cut
    /// one of them, neither tells: the name is left if there are several.
    fn owner<'a>(&'a self, candidates: impl Iterator<Item = &'a Sweep>, seen: &str) -> Option<&'a Sweep> {
        let all: Vec<&Sweep> = candidates.collect();
        if all.is_empty() {
            return None;
        }
        let before: Vec<&Sweep> = all.into_iter().filter(|sweep| self.before_holder(sweep.place)).collect();
        let changed = || {
            let first = before.iter().map(|sweep| sweep.place).min();
            self.changed_around.get() || self.changes.iter().any(|&place| Some(place) >= first && self.before_holder(place))
        };
        // The faces beside the walls of the name. A name that does not read as
        // one edge or face (a blend corner) does not tell which wall is meant.
        let shape = Shape::of(seen, self, false);
        let owner = if before.len() > 1 && (shape.is_none() || changed()) {
            None
        } else {
            let mut beside = Vec::new();
            shape.iter().for_each(|shape| shape.beside_walls(&mut beside));
            let named: Vec<&Sweep> = before.iter().copied().filter(|sweep| beside.iter().any(|face| sweep.old_cap(face, self).is_some_and(|(end, _)| self.ends(&face[end..])))).collect();
            let one_profile = before.windows(2).all(|two| (&two[0].sketch, &two[0].face) == (&two[1].sketch, &two[1].face));
            let last = || self.maker(before.iter().map(|sweep| (sweep.place, sweep.built, *sweep))).filter(|_| one_profile);
            match named[..] {
                [] => last(),
                [one] => Some(one),
                _ => None,
            }
        };
        self.undecided.set(self.undecided.get() || owner.is_none());
        self.doubt_if(owner.is_none() && !before.is_empty());
        owner
    }

    /// The old sweep name `text` starts with: its length and its new name.
    fn sweep_name_at(&self, text: &str, whole: &str) -> Option<(usize, String)> {
        let mut readings: Vec<(usize, String)> = self.sweeps.iter().filter_map(|sweep| sweep.old_cap(text, self)).collect();
        let mut broken = None;
        // The walls among the readings: the new name without the feature's id,
        // the old ending and the sketch.
        let mut walls: Vec<(String, &str, Option<&str>)> = Vec::new();
        for &(_, ending) in &SWEEP_ENDINGS {
            let swept = || self.sweeps.iter().filter(move |sweep| sweep.ending == ending);
            // A wall on a sketch edge: `{sketch}:G{g}…_RV`.
            for sketch in swept().filter_map(|sweep| sweep.sketch.as_deref()).collect::<std::collections::BTreeSet<_>>() {
                let Some(rest) = text.strip_prefix(sketch).and_then(|rest| rest.strip_prefix(':')) else { continue };
                let Some(at) = rest.find(ending).filter(|at| at_boundary(&rest[at + ending.len()..])) else { continue };
                let edge = &rest[..at];
                if edge.is_empty() || edge.contains(['|', '[', '@']) || is_new(edge) {
                    continue;
                }
                // The edge may be keyed by the path segment it was swept along.
                if is_edge_key(edge) || edge.match_indices(':').any(|(at, _)| is_edge_key(&edge[..at]) && self.is_path_segment(ending, &edge[at + 1..])) {
                    let new = format!("{sketch}:{edge}_SW");
                    readings.push((sketch.len() + 1 + at + ending.len(), new.clone()));
                    walls.push((new, ending, Some(sketch)));
                } else {
                    broken = broken.max(Some(sketch.len() + 1));
                }
            }
            // A wall on an edge with no name.
            let unnamed = format!("EDGE{ending}");
            if swept().next().is_some() && text.strip_prefix(unnamed.as_str()).is_some_and(|rest| self.ends(rest)) {
                readings.push((unnamed.len(), "EDGE_SW".to_string()));
                walls.push(("EDGE_SW".to_string(), ending, None));
            }
        }
        let (end, new) = self.one_reading(text, readings, broken)?;
        if walls.iter().all(|(wall, ..)| *wall != new) {
            return Some((end, new));
        }
        // Two sketches can read the same wall (`S:G1:G4_SWP` of `S` along `G4`
        // and of `S:G1`): the sweeps of both may have made it.
        let made = self.sweeps.iter().filter(|sweep| {
            walls.iter().any(|(wall, ending, sketch)| *wall == new && sweep.ending == *ending && (sketch.is_none() || sweep.sketch.as_deref() == *sketch))
        });
        self.owner(made, whole).map(|owner| (end, format!("{}:{new}", owner.id)))
    }
}

impl Sweep {
    /// This feature's old cap `text` starts with, `{id}_START` or a sketch
    /// region's `{id}:{loop}_START` (`{id}:{loop}:{segment}_START` between two
    /// path segments): its length and its new name.
    fn old_cap(&self, text: &str, rules: &Rules) -> Option<(usize, String)> {
        let rest = text.strip_prefix(self.id.as_str())?;
        let (at, ending) = ["_START", "_END"].iter().filter_map(|ending| rest.find(ending).map(|at| (at, *ending))).min_by_key(|(at, _)| *at)?;
        let (key, after) = (&rest[..at], &rest[at + ending.len()..]);
        if let Some(key) = key.strip_prefix(':') {
            let (region, segment) = key.split_once(':').unwrap_or((key, ""));
            if self.sketch.is_none() || !is_loop_key(region) || !(segment.is_empty() || (self.ending == "_SWP" && rules.is_curve(segment))) {
                return None;
            }
        } else if !key.is_empty() {
            return None;
        }
        at_boundary(after).then(|| (self.id.len() + at + ending.len(), format!("{}{key}{ending}", self.cap_base)))
    }
}

/// The component a name token stands for: itself, or a Pattern Component
/// instance's seed (`APAT1.{seed}.i4`).
fn component_id(token: &str) -> &str {
    let parts: Vec<&str> = token.split('.').collect();
    if token.starts_with("APAT") && parts.len() >= 3 && parts[parts.len() - 1].starts_with('i') {
        let start = parts[0].len() + 1;
        let end = token.len() - parts[parts.len() - 1].len() - 1;
        return &token[start..end];
    }
    token
}

impl Emboss {
    /// The old name of this Emboss `text` starts with: its length and its new
    /// name, `None` when it stops inside it.
    fn old_name(&self, text: &str) -> Option<(usize, Option<String>)> {
        let id = &self.id;
        let rest = text.strip_prefix(id.as_str())?.strip_prefix(':')?;
        let head = id.len() + 1;
        let (end, new) = match &self.sketch {
            // `{id}:{loops}:CAP`, `{id}:{edge}:WALL`.
            Some(sketch) => {
                let role = |role: &str| rest.find(role).filter(|at| at_boundary(&rest[at + role.len()..]) && !is_new(&rest[..*at]));
                let (at, role) = [(":CAP", role(":CAP")), (":WALL", role(":WALL"))].into_iter().filter_map(|(text, at)| at.map(|at| (at, text))).min()?;
                let key = &rest[..at];
                let new = match role {
                    ":CAP" if sides_length(key) == key.len() && key.split('.').all(|part| part.starts_with('L') && !part.ends_with(['L', 'R'])) => format!("{id}:{sketch}:PROFILE:{key}_END"),
                    ":WALL" if is_edge_key(key) => format!("{id}:{sketch}:{key}_SW"),
                    _ => return Some((head, None)),
                };
                (at + role.len(), new)
            }
            // `{id}:CAP`, `{id}:W{n}` of a picked face.
            None => match rest.strip_prefix("CAP") {
                Some(_) => (3, format!("{id}:{}_END", self.profile)),
                None => {
                    let number = rest.strip_prefix('W').map(digits).filter(|number| *number > 0)?;
                    (1 + number, format!("{id}:EDGE_{}_SW", &rest[1..1 + number]))
                }
            },
        };
        // A new name goes on (`E2:CAP:G1_SW`, the edge of a Split Face `CAP`).
        let after = &rest[end..];
        (at_boundary(after) && !(after.starts_with(':') && is_new(after) && !after.starts_with("::"))).then_some((head + end, Some(new)))
    }
}

/// Whether `text` holds a piece only a new name has.
fn is_new(text: &str) -> bool {
    ["PROFILE", "_SW", "_START", "_END"].iter().any(|piece| text.contains(piece))
}

/// The length of the sides `text` starts with, as Split Face names a piece and
/// Emboss a region after its loops: `L1`, `C2R`, `G3L`, a sketch text's
/// `Ltext:{n}:{n}:{n}`, joined by dots. 0: none, or it goes on.
fn sides_length(text: &str) -> usize {
    let mut length = 0;
    loop {
        let part = &text[length..];
        let Some(mut rest) = part.strip_prefix(['L', 'C', 'G']) else { return 0 };
        let numbers = if let Some(after) = rest.strip_prefix("text:") {
            rest = after;
            3
        } else {
            1
        };
        for number in 0..numbers {
            if number > 0 {
                let Some(after) = rest.strip_prefix(':') else { return 0 };
                rest = after;
            }
            match digits(rest) {
                0 => return 0,
                count => rest = &rest[count..],
            }
        }
        rest = rest.strip_prefix(['L', 'R']).unwrap_or(rest);
        length = text.len() - rest.len();
        match rest.strip_prefix('.') {
            Some(_) => length += 1,
            None => return if at_boundary(rest) { length } else { 0 },
        }
    }
}

/// `W{n}`: the old name of an Emboss wall on an edge with no name.
fn is_wall_index(token: &str) -> bool {
    token.len() > 1 && token.starts_with('W') && token[1..].bytes().all(|b| b.is_ascii_digit())
}

/// `X[n]` -> (`X`, `[n]`); anything else -> (`name`, "").
/// A name as the kernel builds it: a face, or an edge between two faces,
/// `{head}A|B[n]{tail}`, its pair sorted. A face named after an edge has a
/// `head` (a blend's `X:BLEND:`, or a feature id `X:` on a wall along a face
/// profile's edge) or a `tail` (`_SW`, a Shell's `_Offset`, a copy's `::M5`,
/// a blend's folded `:CAP`); a bare `A|B[n]` is an edge, never one of the two
/// faces of another.
enum Shape<'a> {
    Face(&'a str),
    Pair { head: &'a str, left: Box<Shape<'a>>, right: Box<Shape<'a>>, count: &'a str, tail: &'a str },
}

/// The most `|` a name is read with; one with more does not read as a shape.
const MAX_SHAPE_PIPES: usize = 8;

impl<'a> Shape<'a> {
    /// `name` read as a shape (`None`: it does not read as one, as a blend
    /// corner `X:BLEND:CORNER:A|B[0]+…` does not). Every character is read: a
    /// head is a blend's or a feature's id, a tail a wall's or known endings.
    /// `face` asks for a face, not an edge. The kernel sorts every pair. An
    /// edge is found by its two faces the other way round too (a renamed
    /// feature, a script), when they read in one way only
    /// (`resolve_edge_reversed`).
    fn of(name: &'a str, rules: &Rules, face: bool) -> Option<Shape<'a>> {
        if !name.contains('|') {
            return Some(Shape::Face(name));
        }
        Shape::sorted(name, rules, face).or_else(|| if face { None } else { Shape::reversed(name, rules) })
    }

    /// An edge `B|A[n]`, its faces the other way round.
    fn reversed(name: &'a str, rules: &Rules) -> Option<Shape<'a>> {
        let open = name.rfind('[').filter(|open| rules.ending(&name[*open..]) == name.len() - open)?;
        if name.contains('+') || name.matches('|').count() > MAX_SHAPE_PIPES {
            return None;
        }
        let mut readings = name[..open].match_indices('|').filter_map(|(pipe, _)| {
            let (left, right) = (&name[..pipe], &name[pipe + 1..open]);
            if left.is_empty() || right.is_empty() || left < right {
                return None;
            }
            let (left, right) = (Shape::of(left, rules, true)?, Shape::of(right, rules, true)?);
            Some(Shape::Pair { head: "", left: Box::new(left), right: Box::new(right), count: &name[open..], tail: "" })
        });
        readings.next().filter(|_| readings.next().is_none())
    }

    fn sorted(name: &'a str, rules: &Rules, face: bool) -> Option<Shape<'a>> {
        if name.contains('+') || name.matches('|').count() > MAX_SHAPE_PIPES {
            return None;
        }
        let first = &name[..name.find('|')?];
        let last = name.rfind('|')? + 1;
        // The heads, likeliest first: a blend's; a feature id's (a wall, so
        // it has a tail); none (a face then has a tail).
        let mut heads: Vec<(usize, bool)> = Vec::with_capacity(3);
        if let Some(at) = first.find(":BLEND:") {
            heads.push((at + ":BLEND:".len(), false));
        }
        let id = rules.id_head(first);
        if id > 0 && !first[id..].starts_with("BLEND:") {
            heads.push((id, true));
        }
        heads.push((0, face));
        // The pair's `[n]` in the last segment, the latest first.
        let mut counts: Vec<(usize, usize)> = Vec::new();
        for (at, _) in name[last..].match_indices('[') {
            let open = last + at;
            let Some(length) = name[open + 1..].find(']') else { continue };
            if length > 0 && name[open + 1..open + 1 + length].bytes().all(|b| b.is_ascii_digit()) {
                counts.push((open, open + length + 2));
            }
        }
        for &(head, needs_tail) in &heads {
            for &(open, close) in counts.iter().rev() {
                let tail = &name[close..];
                // An old Revolve, Loft or Path Sweep wall holds no feature id.
                let wall = rules.wall_tail(tail);
                let by_id = head > 0 && needs_tail;
                if (needs_tail && tail.is_empty()) || (wall.is_none() && !rules.ends(tail)) || (by_id && wall.is_none_or(|(_, ending, _)| old_ending(ending))) {
                    continue;
                }
                for (pipe, _) in name[head..open].match_indices('|') {
                    let pipe = head + pipe;
                    let (left, right) = (&name[head..pipe], &name[pipe + 1..open]);
                    let sorted = left <= right || right == "BOUNDARY";
                    if left.is_empty() || right.is_empty() || !sorted {
                        continue;
                    }
                    let (Some(left), Some(right)) = (Shape::of(left, rules, true), Shape::of(right, rules, true)) else { continue };
                    return Some(Shape::Pair { head: &name[..head], left: Box::new(left), right: Box::new(right), count: &name[open..close], tail });
                }
            }
        }
        None
    }

    /// The shape's faces with no old Revolve, Loft or Path Sweep wall among
    /// them, nor the faces whose edge names such a wall.
    fn beside_walls(&self, out: &mut Vec<&'a str>) {
        match self {
            Shape::Face(text) => out.push(text),
            Shape::Pair { tail, .. } if SWEEP_ENDINGS.iter().any(|(_, ending)| tail.contains(ending)) => {}
            Shape::Pair { left, right, .. } => {
                left.beside_walls(out);
                right.beside_walls(out);
            }
        }
    }

    /// The shape's text as it was read.
    fn text(&self) -> String {
        match self {
            Shape::Face(text) => text.to_string(),
            Shape::Pair { head, left, right, count, tail } => format!("{head}{}|{}{count}{tail}", left.text(), right.text()),
        }
    }

}

/// A role token and what follows it: `CAP[0]` -> (`CAP`, `[0]`), and the endings a later feature adds to a face name
/// it derives its own from: Shell's `_Offset` and its `_{n}` for a repeat,
/// and the cap and wall endings of a feature that took the face as its
/// profile (`E5:E1:L1:CAP_START`, an Extrude on an old cap):
/// `WALL_Offset_1[0]` -> (`WALL`, `_Offset_1[0]`). A new name has no role
/// token (`CAP`, `WALL`, `W{n}`) under its endings, which keeps it a fixed
/// point.
fn split_suffix(token: &str) -> (&str, &str) {
    const ENDINGS: [&str; 7] = ["_Offset", "_START", "_END", "_SWP", "_SW", "_RV", "_LF"];
    let mut core = token.find('[').unwrap_or(token.len());
    loop {
        let head = &token[..core];
        if let Some(stripped) = ENDINGS.iter().find_map(|ending| head.strip_suffix(ending)) {
            core = stripped.len();
            continue;
        }
        match head.rfind('_') {
            Some(at) if at + 1 < head.len() && head[at + 1..].bytes().all(|b| b.is_ascii_digit()) => core = at,
            _ => break,
        }
    }
    (&token[..core], &token[core..])
}

