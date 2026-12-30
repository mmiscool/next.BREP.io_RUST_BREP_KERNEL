//! What stands after a feature never changes its body.
//!
//! Two readings of the features that follow used to decide what a feature
//! built: the seam rejoin of a cut or a join
//! ([`FeatureContext::rejoin_references`](super::FeatureContext)) and the
//! seams a fillet with wrapped corners keeps. A sketch added after a hole
//! split the hole's wall in two, and the picks and colours on it moved. Under
//! rule 1 both are told that nothing follows, always.
//!
//! A document saved before the rule keeps its bodies. The step that brings it
//! over writes down, once, what its features' followers held then
//! ([`HeldLater`], the document's `heldLater`), and gives each feature its
//! place in the list as it stood (`heldAt`). A feature with a place is
//! answered from the table for good, whatever is added, removed or moved
//! after it; a feature without one, in a document that carries the rule's
//! number (`laterRule`), is new.
//!
//! The answers, in this order:
//! * a place that the table can answer: what followed then;
//! * a place that it cannot (no table, a table that does not read, a place
//!   past its end): [`Followed::Unknown`], never "nothing follows";
//! * no place, rule 1 or later: [`Followed::Nothing`];
//! * no place and no rule: the features that stand after it now. Every door
//!   brings a document over first, so no document should come this far;
//!   a test count shows those that do.
//!
//! The seam re-seat of the Boolean feature reads the live list as before.
use super::FeatureDescriptor;
use serde::{Deserialize, Serialize};
use serde_json::Value;

/// The rule this kernel builds by.
pub const LATER_RULE: u64 = 1;

/// Said on a feature whose place in the table cannot be read.
pub(super) const UNKNOWN_NOTE: &str = "What followed this feature when the document was saved cannot be read, so its walls are not joined across their seams and its sharp corners are not wrapped. Check the picks on them.";

/// The same on a part's own run, whose fillets wrap as they are set.
pub(super) const UNKNOWN_IN_A_PART: &str = "what followed this feature when the part was saved cannot be read, so its walls are not joined across their seams. Check the picks on them.";

/// Whether a feature ever built by what followed it: it cuts or joins, or it
/// is a fillet that wraps its corners.
pub(super) fn builds_by_followers(descriptor: &FeatureDescriptor) -> bool {
    let kind = super::canonical_type(descriptor.feature_type.trim());
    let operation = descriptor.input_params.get("boolean").and_then(|boolean| boolean.get("operation")).and_then(Value::as_str);
    matches!(kind, "B" | "H")
        || super::features::fillet::wraps_corners(descriptor)
        || operation.is_some_and(|operation| !operation.trim().is_empty() && !operation.eq_ignore_ascii_case("NONE"))
}

/// What the followers of a document's features held when it was brought over,
/// each text once.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HeldLater {
    /// How many features the list had. A place is a number below it.
    pub features: usize,
    /// The place of the last feature that carried persistent data
    /// ([`super::has_persistent_data`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stored: Option<usize>,
    /// Every text value of the inputs, trimmed, with the place of the last
    /// feature that holds it: the feature at `p` was followed by exactly the
    /// texts whose place is past `p`.
    #[serde(default)]
    pub texts: Vec<(String, usize)>,
}

impl HeldLater {
    /// The table of `features` as they stand: the whole list, suppressed and
    /// rolled back ones included.
    pub fn of(features: &[FeatureDescriptor]) -> Self {
        let mut last = std::collections::BTreeMap::new();
        for (place, feature) in features.iter().enumerate() {
            each_text(&feature.input_params, &mut |text| {
                last.insert(text.to_string(), place);
            });
        }
        Self {
            features: features.len(),
            stored: features.iter().rposition(|feature| super::has_persistent_data(&feature.persistent_data)),
            texts: last.into_iter().collect(),
        }
    }

    /// What followed the feature at `place` of this table, to stand on the
    /// feature itself in place of a number: for one that an older program
    /// added to a document whose table was made without it.
    pub(super) fn own_answer(&self, place: usize) -> Value {
        let texts: Vec<&str> = self.texts.iter().filter(|&&(_, last)| last > place).map(|(text, _)| text.as_str()).collect();
        serde_json::json!({ "stored": self.stored.is_some_and(|last| last > place), "texts": texts })
    }

    /// The table with its texts sorted, each once at the last of its places.
    pub(super) fn in_order(mut self) -> Self {
        let mut last = std::collections::BTreeMap::new();
        for (text, place) in std::mem::take(&mut self.texts) {
            let known = last.entry(text).or_insert(place);
            *known = place.max(*known);
        }
        self.texts = last.into_iter().collect();
        self
    }

    /// The table a document carries, or `None` when it does not read as one.
    pub(super) fn read(value: &Value) -> Option<Self> {
        let table = Self::deserialize(value).ok()?;
        let inside = |place: usize| place < table.features;
        (table.stored.is_none_or(inside) && table.texts.iter().all(|&(_, place)| inside(place))).then_some(table)
    }
}

/// What a feature's own answer ([`HeldLater::own_answer`]) says, or `None` when
/// it does not read as one: its two keys and no other, as strict as the table.
pub(super) fn read_own_answer(own: &serde_json::Map<String, Value>) -> Option<(bool, Vec<&str>)> {
    let texts = own.get("texts")?.as_array()?.iter().map(Value::as_str).collect::<Option<_>>()?;
    Some((own.get("stored")?.as_bool()?, texts)).filter(|_| own.len() == 2)
}

/// Every text value of `value`, trimmed, the empty ones left out.
pub(super) fn each_text<'v>(value: &'v Value, take: &mut dyn FnMut(&'v str)) {
    match value {
        Value::String(text) if !text.trim().is_empty() => take(text.trim()),
        Value::Array(items) => items.iter().for_each(|item| each_text(item, take)),
        Value::Object(map) => map.values().for_each(|item| each_text(item, take)),
        _ => {}
    }
}

/// What a feature is told about the features after it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) enum Followed<'a> {
    Nothing,
    Held { stored: bool, texts: Vec<&'a str> },
    /// The feature was built with followers that cannot be read any more: its
    /// walls stay as cut, and the walk builds a wrapping fillet without the
    /// option.
    Unknown,
}

impl<'a> Followed<'a> {
    /// The followers' texts; none where they are not known, which the caller
    /// has to tell apart from no followers.
    pub(super) fn texts(&self) -> &[&'a str] {
        match self {
            Followed::Held { texts, .. } => texts,
            Followed::Nothing | Followed::Unknown => &[],
        }
    }

    /// The followers' texts where the seam rejoin may read them: `None`, never
    /// join, when one carried persistent data or they are not known.
    pub(super) fn rejoin_texts(&self) -> Option<&[&'a str]> {
        match self {
            Followed::Nothing => Some(&[]),
            Followed::Held { stored: false, texts } => Some(texts),
            Followed::Held { stored: true, .. } | Followed::Unknown => None,
        }
    }
}

/// The answers for one run's features.
pub(super) struct LaterFeatures<'a> {
    rule: u64,
    table: Option<HeldLater>,
    features: &'a [FeatureDescriptor],
    stored: Option<usize>,
}

impl<'a> LaterFeatures<'a> {
    pub(super) fn of(request: &'a super::HistoryRequest) -> Self {
        Self {
            rule: request.later_rule,
            table: request.held_later.as_ref().and_then(HeldLater::read),
            features: &request.features,
            stored: request.features.iter().rposition(|feature| super::has_persistent_data(&feature.persistent_data)),
        }
    }

    /// Whether the feature at `index` has a place that cannot be read.
    pub(super) fn unknown(&self, index: usize) -> bool {
        self.features[index].held_at.is_some() && self.after(index) == Followed::Unknown
    }

    /// What the feature at `index` is told.
    pub(super) fn after(&self, index: usize) -> Followed<'_> {
        if let Some(Value::Object(own)) = &self.features[index].held_at {
            // Its own answer, for one the table does not know ([`own_answer`]).
            return read_own_answer(own).map_or(Followed::Unknown, |(stored, texts)| Followed::Held { stored, texts });
        }
        if let Some(place) = &self.features[index].held_at {
            let place = place.as_u64().and_then(|place| usize::try_from(place).ok());
            return match (&self.table, place) {
                (Some(table), Some(place)) if place < table.features => Followed::Held {
                    stored: table.stored.is_some_and(|last| last > place),
                    texts: table.texts.iter().filter(|&&(_, last)| last > place).map(|(text, _)| text.as_str()).collect(),
                },
                _ => Followed::Unknown,
            };
        }
        if self.rule >= 1 {
            return Followed::Nothing;
        }
        let mut texts = Vec::new();
        for feature in &self.features[index + 1..] {
            each_text(&feature.input_params, &mut |text| texts.push(text));
        }
        Followed::Held { stored: self.stored.is_some_and(|last| last > index), texts }
    }

    /// What a feature's rejoin is told in a part's own run. That run never
    /// told a feature what follows and never joined, so a feature saved so
    /// (one with a place, or any in a document without the rule) stays
    /// unjoined; a new one is built as it is built alone.
    pub(super) fn rejoin_in_a_part(&self, index: usize) -> Option<&'static [String]> {
        (self.rule >= 1 && self.features[index].held_at.is_none()).then_some(&[])
    }
}

