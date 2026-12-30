//! What a document wrote down of its features' followers
//! ([`super::hold_later`]), taken through the face-naming steps.
//!
//! Holding a document and then naming it gives the document that naming and
//! then holding gives. So where the marks say nothing new they are made again
//! from the features as they are named now. Where they do (the history was
//! edited since) they cannot be, and each stored text goes the way of the
//! feature that held it then ([`HeldNames::follow`]). A held text is no pick: it is never
//! reported, and never counts as a name brought over.
use super::hold_later::{without_marks, hold_followers, HELD_AT_KEY, HELD_LATER_KEY, LATER_RULE_KEY};
use super::later_features::{each_text, read_own_answer, HeldLater};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

/// The texts of each feature's inputs.
pub(super) type Texts = Vec<BTreeSet<String>>;

pub(super) fn texts_of(document: &Value) -> Texts {
    let features = document.get("features").and_then(Value::as_array).map(Vec::as_slice).unwrap_or(&[]);
    let texts = |feature: &Value| {
        let mut texts = BTreeSet::new();
        each_text(&feature["inputParams"], &mut |text| drop(texts.insert(text.to_string())));
        texts
    };
    features.iter().map(texts).collect()
}

/// What a step makes of a held text at one place in the history.
pub(super) enum Reading {
    /// It is no old name there, or nothing in front of the place can have made
    /// it yet.
    Kept,
    New(String),
    /// An old name, and the document does not show whose.
    Doubtful,
}

/// The marks of one document of the tree.
struct Level {
    /// They say nothing new: made again after the steps.
    again: bool,
    /// Each feature's `heldAt`. `null` stands in its place while the steps
    /// run: the texts of an own answer were held by the features after it.
    places: Vec<Option<Value>>,
}

/// The marks of the documents a naming step may change, by JSON pointer.
#[derive(Default)]
pub(super) struct HeldNames(BTreeMap<String, Level>, bool);

impl HeldNames {
    /// Take the marks of `document`, at `path`, out of the steps' way.
    pub(super) fn take(&mut self, document: &mut Value, path: &str) {
        let marked = document.get(HELD_LATER_KEY).is_some()
            || document.get(LATER_RULE_KEY).is_some()
            || document["features"].as_array().into_iter().flatten().any(|feature| feature.get(HELD_AT_KEY).is_some());
        if !marked {
            return;
        }
        let library = document.get_mut("partsLibrary").map(Value::take);
        let again = without_marks(document).is_some();
        if let Some(library) = library {
            document["partsLibrary"] = library;
        }
        let features = document.get_mut("features").and_then(Value::as_array_mut);
        let places = features.into_iter().flatten().map(|feature| feature.get_mut(HELD_AT_KEY).map(Value::take)).collect();
        self.0.insert(path.to_string(), Level { again, places });
    }

    /// The features' texts before a step, where the step's answers are needed.
    pub(super) fn before(&self, document: &Value, path: &str) -> Option<Texts> {
        self.0.get(path).filter(|level| !level.again).map(|_| texts_of(document))
    }

    /// A step rewrote the features of `document`, whose texts were `before`.
    /// `read` is the step's new name for one held at a place in the history.
    ///
    /// Only a feature that has a place was in the list the table is of. Where
    /// the last holder of a text is still there and holds it, its new name
    /// takes the old one's place. Where it is not, nothing says what it picked
    /// but the name: the old one stays, and the new one stands beside it if it
    /// is the same wherever in the history it is read, and in doubt nowhere.
    pub(super) fn follow(&mut self, document: &mut Value, path: &str, before: &Texts, read: &dyn Fn(usize, &str) -> Reading) {
        let Some(level) = self.0.get_mut(path) else { return };
        let now = texts_of(document);
        // The feature at `index` held `text`: what it holds in its place now.
        let held_now = |index: usize, text: &str| -> BTreeSet<String> {
            let new = match read(index, text) {
                Reading::New(new) if now[index].contains(&new) => Some(new),
                _ => None,
            };
            let names: BTreeSet<String> = new.into_iter().chain(now[index].get(text).cloned()).collect();
            if names.is_empty() { BTreeSet::from([text.to_string()]) } else { names }
        };
        let anywhere = |text: &str| -> BTreeSet<String> {
            let mut names = BTreeSet::new();
            // The deleted one may have stood behind them all.
            for index in 0..=before.len() {
                match read(index, text) {
                    Reading::Kept => {}
                    Reading::New(new) => drop(names.insert(new)),
                    Reading::Doubtful => return BTreeSet::from([text.to_string()]),
                }
            }
            if names.len() > 1 {
                names.clear();
            }
            names.insert(text.to_string());
            names
        };
        // Each feature's place in the list the table is of.
        let placed: Vec<Option<usize>> = level.places.iter().map(|place| place.as_ref()?.as_u64()?.try_into().ok()).collect();
        if let Some(old) = document.get(HELD_LATER_KEY).and_then(HeldLater::read) {
            let mut table = old.clone();
            table.texts.clear();
            for (text, last) in &old.texts {
                let holders = || (0..before.len()).filter(|&index| before[index].contains(text)).filter_map(|index| Some((index, placed[index]?)));
                if holders().any(|(_, place)| place == *last) {
                    for (index, place) in holders().filter(|(_, place)| place <= last) {
                        table.texts.extend(held_now(index, text).into_iter().map(|name| (name, place)));
                    }
                } else {
                    table.texts.extend(anywhere(text).into_iter().map(|name| (name, *last)));
                }
            }
            let table = table.in_order();
            if table != old {
                document[HELD_LATER_KEY] = serde_json::json!(table);
                self.1 = true;
            }
        }
        // An own answer has no places: which features it was of is not known.
        for own in level.places.iter_mut().flatten().filter_map(Value::as_object_mut) {
            let Some((stored, texts)) = read_own_answer(own) else { continue };
            let new: BTreeSet<String> = texts.iter().flat_map(|text| anywhere(text)).collect();
            if new.len() != texts.len() || texts.iter().any(|text| !new.contains(*text)) {
                *own = serde_json::json!({ "stored": stored, "texts": new }).as_object().cloned().unwrap_or_default();
                self.1 = true;
            }
        }
    }

    /// Whether a mark says something else than before the steps. The names in
    /// them are not counted with the ones a feature holds.
    pub(super) fn changed(&self) -> bool {
        self.1
    }

    /// Put the marks back. The documents have their naming version by now: the
    /// marks stand after it, as in a document that is held after it is named.
    pub(super) fn put_back(self, document: &mut Value) {
        for (path, level) in self.0 {
            let Some(document) = document.pointer_mut(&path) else { continue };
            let features = document.get_mut("features").and_then(Value::as_array_mut);
            for (feature, place) in features.into_iter().flatten().zip(level.places) {
                if let Some(place) = place {
                    feature[HELD_AT_KEY] = place;
                }
            }
            if !level.again {
                continue;
            }
            let library = document.get_mut("partsLibrary").map(Value::take);
            let mut again = super::hold_later::bare(document);
            hold_followers(&mut again);
            if again != *document {
                *document = again;
            }
            if let Some(library) = library {
                document["partsLibrary"] = library;
            }
        }
    }
}

