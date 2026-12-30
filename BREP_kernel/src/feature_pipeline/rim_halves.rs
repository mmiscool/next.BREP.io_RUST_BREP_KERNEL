//! One closed edge, one wall: which features still sweep it as two halves.
//!
//! The boundary of a round face is one closed edge. It used to be swept as two
//! half walls that shared the edge's name, and which half was which followed
//! from where the edge starts. A feature made since sweeps one wall
//! (`WallNames::rim`, `face_profile`).
//!
//! What a later join or cut makes of two halves is not what it makes of one
//! wall: a ring beside another ring keeps a circle where a half melted into it.
//! So every feature that is there when a document gets this rule's number
//! ([`hold`], from [`super::hold_later`]) is marked and is built as it always
//! was, with its names, its merges and every pick on them, until it is deleted
//! and made again. A document without the number is built so too. The mark says
//! how a round face's boundary is swept; on a feature that sweeps anything else
//! it says nothing.
//!
//! The number is a document key of its own because the typed request of a
//! kernel from before it writes back neither the number nor the marks. Such a
//! document is an old one again and all of it is marked: a feature made under
//! the rule comes back with the halves, and a pick on its one wall is reported
//! as missing. The application of that time keeps both keys, so nothing there
//! changes; a feature it adds to a document with the number has no mark and is
//! a new one here, and a pick on a half of it is reported as missing.
use super::{canonical_type, FeatureDescriptor, FeatureRefusal, FeatureResult, HistoryRequest};
use serde_json::Value;

/// The rule this kernel builds by.
pub const RIM_RULE: u64 = 1;

/// The document key of the number.
pub(super) const RIM_RULE_KEY: &str = "rimRule";
/// The key of the mark, on the feature beside its `inputParams`.
pub(super) const RIM_HALVES_KEY: &str = "rimHalves";

/// The types that sweep a face, and the number since which each makes one wall
/// of a closed edge.
const SINCE: [(&str, u64); 1] = [("E", 1)];

fn since(feature_type: &str) -> Option<u64> {
    let kind = canonical_type(feature_type.trim());
    SINCE.iter().find(|(covered, _)| *covered == kind).map(|(_, rule)| *rule)
}

/// Whether `feature` carries the mark: anything written there but `false`.
pub(super) fn marked(feature: &FeatureDescriptor) -> bool {
    since(&feature.feature_type).is_some() && feature.rim_halves.as_ref().is_some_and(|mark| *mark != Value::Bool(false))
}

/// Whether `feature` of `request` is built with the two halves: the one place
/// a history asks.
pub(super) fn of(request: &HistoryRequest, feature: &FeatureDescriptor) -> bool {
    since(&feature.feature_type).is_some_and(|rule| request.rim_rule < rule) || marked(feature)
}

/// What a feature gives that made its walls whole, or from `halves` where it
/// did not: a round edge made no one wall, or the feature was refused, by its
/// own union with a target as much as by the sweep. A refusal of the one wall
/// is not the feature's: that of the halves is told. A refused union leaves
/// nothing registered, so asking twice leaves nothing behind.
pub(super) fn whole_or(
    whole: Result<Option<FeatureResult>, FeatureRefusal>,
    halves: impl FnOnce() -> Result<FeatureResult, FeatureRefusal>,
) -> Result<FeatureResult, FeatureRefusal> {
    match whole {
        Ok(Some(whole)) if whole.error.is_none() => Ok(whole),
        _ => halves(),
    }
}

/// Mark the features of `document` that were made with the two halves and give
/// it the rule's number, once: every one there is, as a document without the
/// number builds them all so. No name in it is read to guess otherwise.
///
/// Left as it is where a block or the list of features cannot be read, and
/// where the number is none: [`HistoryRequest`] refuses such a document.
pub(super) fn hold(document: &mut Value) -> bool {
    let Some(object) = document.as_object() else { return false };
    let Some(rule) = object.get(RIM_RULE_KEY).map_or(Some(0), Value::as_u64) else { return false };
    if rule >= RIM_RULE || !super::aside::own_blocks_read(object) {
        return false;
    }
    if object.get("features").is_some_and(|features| serde_json::from_value::<Vec<FeatureDescriptor>>(features.clone()).is_err()) {
        return false;
    }
    for feature in document.get_mut("features").and_then(Value::as_array_mut).into_iter().flatten().filter_map(Value::as_object_mut) {
        if feature.get("type").and_then(Value::as_str).and_then(since).is_some_and(|since| rule < since) {
            feature.insert(RIM_HALVES_KEY.into(), Value::Bool(true));
        }
    }
    document[RIM_RULE_KEY] = Value::from(RIM_RULE);
    true
}

/// `document` without the number and the marks if it is built the same without
/// them, which is when marking it again gives exactly them.
pub(super) fn without_marks(document: &Value) -> Option<Value> {
    document.get(RIM_RULE_KEY)?;
    let mut bare = document.clone();
    bare.as_object_mut()?.shift_remove(RIM_RULE_KEY);
    for feature in bare.get_mut("features").and_then(Value::as_array_mut).into_iter().flatten().filter_map(Value::as_object_mut) {
        feature.shift_remove(RIM_HALVES_KEY);
    }
    let mut again = bare.clone();
    (hold(&mut again) && again == *document).then_some(bare)
}

