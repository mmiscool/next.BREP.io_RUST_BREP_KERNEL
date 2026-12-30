//! Brings a document saved before the rule of [`super::later_features`] under
//! it, once, so that every body stays as it was saved.
//!
//! It runs LAST at a door, after every step that changes `inputParams` on
//! opening: the names the table holds are the ones the bodies are built with.
//! From then on a feature's rename goes through the table as it goes through
//! the picks (`rename::walk_document`), and so does a later face-naming step
//! (`held_names`).
//!
//! One document at a time: a part inside another part is left without the rule
//! until it is opened, and is built as it always was until then.
use super::later_features::{builds_by_followers, HeldLater, LATER_RULE};
use super::naming_update::NAMING_VERSION_KEY;
use super::rim_halves::{self, RIM_RULE_KEY};
use super::FeatureDescriptor;
use serde_json::Value;

/// The document key of the table.
pub(crate) const HELD_LATER_KEY: &str = "heldLater";
pub(super) const LATER_RULE_KEY: &str = "laterRule";
pub(super) const HELD_AT_KEY: &str = "heldAt";

/// The types that never cut, join or wrap a corner, so nothing they build ever
/// read what follows. Every other type gets a place: one missing here costs a
/// few bytes, one wrongly listed changes a saved body.
const NEVER_ASKS: &[&str] = &["S", "S3D", "SP", "D", "P", "WP", "HX", "IMPORT3D", "ACOMP", "APAT"];

/// What [`hold_later`] did.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Held {
    /// The document has a number now that it had not before.
    pub written: bool,
    /// The ids of the features that cut, join or wrap corners and had no place
    /// in a document that has some: an older program wrote it again, and what
    /// they were built with is not known.
    pub doubtful: Vec<String>,
}

/// Write what followed each feature of `document` into it and give it the
/// rule's number. A document that has the number already, or whose features do
/// not read as a list of features, is left as it is.
///
/// Marks without the number (a program that did not know them wrote the file
/// again) are never written anew: the list may have lost what they hold. They
/// stay as they are, readable or not. A feature without one beside them is
/// told what follows it now, as that program told it; whether that program
/// made it, or this one did under the rule, cannot be known, so it is named.
///
/// The features made with two half walls are marked beside it, under a number
/// of their own ([`rim_halves`]).
pub fn hold_later(document: &mut Value) -> Held {
    let mut outcome = hold_followers(document);
    outcome.written |= rim_halves::hold(document);
    outcome
}

/// [`hold_later`] without the marks of [`rim_halves`].
pub(super) fn hold_followers(document: &mut Value) -> Held {
    let mut outcome = Held::default();
    let Some(object) = document.as_object_mut() else { return outcome };
    if object.contains_key(LATER_RULE_KEY) {
        return outcome;
    }
    // Beside a block this version cannot read the document stays without the
    // number, and is held once it is opened where the block reads.
    if !super::aside::own_blocks_read(object) {
        return outcome;
    }
    let features: Vec<FeatureDescriptor> = match object.get("features") {
        None => Vec::new(),
        Some(features) => match serde_json::from_value(features.clone()) {
            Ok(features) => features,
            Err(_) => return outcome,
        },
    };
    let asks = |feature: &FeatureDescriptor| !NEVER_ASKS.contains(&super::canonical_type(feature.feature_type.trim()));
    if object.contains_key(HELD_LATER_KEY) || features.iter().any(|feature| feature.held_at.is_some()) {
        let now = HeldLater::of(&features);
        let list = object.get_mut("features").and_then(Value::as_array_mut);
        for (place, (value, feature)) in list.into_iter().flatten().zip(&features).enumerate() {
            let Some(value) = value.as_object_mut().filter(|_| feature.held_at.is_none() && asks(feature)) else { continue };
            value.insert(HELD_AT_KEY.into(), now.own_answer(place));
            if builds_by_followers(feature) {
                outcome.doubtful.push(super::extract_id(&feature.input_params));
            }
        }
        object.insert(LATER_RULE_KEY.into(), Value::from(LATER_RULE));
        outcome.written = true;
        return outcome;
    }
    let mut first = None;
    let list = object.get_mut("features").and_then(Value::as_array_mut);
    for (place, (value, feature)) in list.into_iter().flatten().zip(&features).enumerate() {
        let Some(value) = value.as_object_mut().filter(|_| asks(feature)) else { continue };
        value.insert(HELD_AT_KEY.into(), Value::from(place));
        first.get_or_insert(place);
    }
    if let Some(first) = first {
        let mut table = HeldLater::of(&features);
        // A text that ends with the first of them, or before it, follows none.
        // An imported body is a text too: a second copy of the whole model.
        table.texts.retain(|&(_, last)| last > first);
        object.insert(HELD_LATER_KEY.into(), serde_json::json!(table));
    }
    object.insert(LATER_RULE_KEY.into(), Value::from(LATER_RULE));
    outcome.written = true;
    outcome
}

/// `document` without the marks of [`hold_later`] wherever they say nothing
/// new, in it and in every part inside it: for telling whether two states of
/// one document are the same, and for a hash that is kept in a file. A part's
/// own file, its copy in an assembly and the copy inside a sub-assembly are
/// held at different times, only when opened, and a hash kept earlier is of the
/// document before that.
///
/// Marks say nothing new when holding this very list of features gives exactly
/// them. Any others stay and count: deleting a feature and adding it again may
/// change nothing else. The number of the face-naming step a document has had
/// never counts: a name it rewrote does.
pub fn before_held(document: &Value) -> std::borrow::Cow<'_, Value> {
    if !marked(document) {
        return std::borrow::Cow::Borrowed(document);
    }
    let mut document = document.clone();
    take_marks(&mut document);
    std::borrow::Cow::Owned(document)
}

fn marked(document: &Value) -> bool {
    let Some(object) = document.as_object() else { return false };
    object.contains_key(LATER_RULE_KEY)
        || object.contains_key(RIM_RULE_KEY)
        || object.contains_key(NAMING_VERSION_KEY)
        || object.get("partsLibrary").and_then(Value::as_object).is_some_and(|library| library.values().any(|entry| marked(&entry["document"])))
}

fn take_marks(document: &mut Value) {
    let Some(object) = document.as_object_mut() else { return };
    // Beside a block that cannot be read the document as it was would wait
    // without the rule, and this one goes by it: its marks are kept.
    let reads = super::aside::own_blocks_read(object);
    let bare = object.contains_key(LATER_RULE_KEY) && reads;
    // Beside its library, which is not copied to ask about the document.
    let mut library = object.get_mut("partsLibrary").map(Value::take);
    for entry in library.as_mut().and_then(Value::as_object_mut).into_iter().flat_map(|library| library.values_mut()) {
        if !marked(&entry["document"]) {
            continue;
        }
        // The rows saved with a part name the document they were taken from.
        let rows = entry.pointer("/nestedRows/document").and_then(Value::as_str);
        let follow = rows.is_some_and(|rows| rows == super::parts_library::document_stamp(&entry["document"]));
        take_marks(&mut entry["document"]);
        if follow {
            entry["nestedRows"]["document"] = super::parts_library::document_stamp(&entry["document"]).into();
        }
    }
    // The two sets of marks one by one: a hash kept before there was the second
    // is of the document with the first as they were.
    if let Some(bare) = reads.then(|| rim_halves::without_marks(document)).flatten() {
        *document = bare;
    }
    if let Some(bare) = bare.then(|| without_marks(document)).flatten() {
        *document = bare;
    }
    if let Some(object) = document.as_object_mut() {
        object.shift_remove(NAMING_VERSION_KEY);
    }
    if let Some(library) = library {
        document["partsLibrary"] = library;
    }
}

/// `document`, its library taken out, without the marks of
/// [`hold_followers`] if they say nothing new: holding it again gives exactly
/// them.
pub(super) fn without_marks(document: &Value) -> Option<Value> {
    let bare = bare(document);
    let mut again = bare.clone();
    (hold_followers(&mut again).written && again == *document).then_some(bare)
}

pub(super) fn bare(document: &Value) -> Value {
    let mut bare = document.clone();
    if let Some(object) = bare.as_object_mut() {
        object.shift_remove(LATER_RULE_KEY);
        object.shift_remove(HELD_LATER_KEY);
    }
    for feature in bare.get_mut("features").and_then(Value::as_array_mut).into_iter().flatten().filter_map(Value::as_object_mut) {
        feature.shift_remove(HELD_AT_KEY);
    }
    bare
}

