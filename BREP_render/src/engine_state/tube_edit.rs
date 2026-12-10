//! The SECTION PREVIEW of a rectangular Tube (`TU`, `section: "Rectangle"`):
//! the engine side.
//!
//! The kernel publishes the section's frame on the first edge in the
//! feature's `persistentData.tubeSection` (also when the tube is refused, so
//! the preview stays while the numbers are fixed): the path point, the
//! direction of travel, the left and normal axes, and the four sides of the
//! section keyed by the face names they become. While the feature's form is
//! open the section is drawn there, each side in its own colour, with an
//! arrow along the direction of travel; the form's legend names the colours
//! ([`TUBE_SIDE_COLORS`]).

use super::*;
use serde_json::Value;

/// The overlay group the preview draws into.
const OVERLAY_GROUP: &str = "tube-section";
/// Each side's colour, as the form's legend lists them.
pub const TUBE_SIDE_COLORS: [(&str, [f32; 3]); 4] = [
    ("Left", [0.30, 0.85, 0.35]),
    ("Right", [0.92, 0.33, 0.30]),
    ("Top", [0.35, 0.60, 1.00]),
    ("Bottom", [0.65, 0.65, 0.65]),
];
/// The direction-of-travel arrow and the path point.
pub const TUBE_ARROW_COLOR: [f32; 3] = [1.0, 0.80, 0.20];
const DOT_SIZE_PX: f32 = 9.0;

fn read3(value: &Value) -> Option<[f64; 3]> {
    let array = value.as_array()?;
    let c: Vec<f64> = array.iter().filter_map(Value::as_f64).collect();
    (c.len() == 3).then(|| [c[0], c[1], c[2]])
}

fn add(a: [f64; 3], b: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s]
}

impl EngineState {
    /// The kernel's `tubeSection` preview of `feature_id`, when it is a Tube
    /// that published one (a rectangular section).
    pub fn tube_section_preview(&self, feature_id: &str) -> Option<Value> {
        let index = self.history.index_of(feature_id)?;
        if !self.history.feature_type(index).is_some_and(|ty| ty.eq_ignore_ascii_case("TU")) {
            return None;
        }
        let persistent = self.history.feature_persistent_data(index)?;
        persistent.get("tubeSection").filter(|value| value.is_object()).cloned()
    }

    /// Master 2026-12-07: a Tube's `pathWholeSketch` is a stored marker, never
    /// a form control. A Tube saved before it keeps its sketch pick's longest
    /// run, and its note says to pick the sketch again; that pick, or any
    /// change of the path, writes `true` here, in the same edit as the path.
    /// `repicked` is a viewport pick committed into `path` (the same sketch
    /// picked again counts); a typed edit writes it only when the path changes.
    pub(crate) fn stamp_tube_whole_sketch(&self, index: usize, params: &mut Value, repicked: bool) {
        if !self.history.feature_type(index).is_some_and(|ty| ty.eq_ignore_ascii_case("TU") || ty.eq_ignore_ascii_case("TUBE")) {
            return;
        }
        if params.get("pathWholeSketch") == Some(&Value::Bool(true)) {
            return;
        }
        let before = self.history.feature_params(index).unwrap_or(Value::Null);
        let path_changed = brep_kernel::reference_names(before.get("path")) != brep_kernel::reference_names(params.get("path"));
        if !(repicked || path_changed) {
            return;
        }
        if let Some(object) = params.as_object_mut() {
            object.insert("pathWholeSketch".into(), Value::Bool(true));
        }
    }

    /// Feed the section preview for `feature_id`, or clear it with `None`.
    /// Cheap to call every frame: an unchanged feed is skipped.
    pub fn refresh_tube_section_overlay(&mut self, feature_id: Option<&str>) {
        let preview = feature_id.and_then(|id| self.tube_section_preview(id));
        let key = feature_id
            .filter(|_| preview.is_some())
            .map(|id| (id.to_string(), self.applied_generation));
        if self.tube_overlay_key == key {
            return;
        }
        self.tube_overlay_key = key;
        let empty = serde_json::json!({ "groups": [{ "name": OVERLAY_GROUP }] }).to_string();
        let Some(preview) = preview else {
            let _ = self.widgets.set_overlay_json(&empty);
            self.dirty = true;
            return;
        };
        let Some(group) = tube_section_group(&preview) else {
            let _ = self.widgets.set_overlay_json(&empty);
            self.dirty = true;
            return;
        };
        let _ = self.widgets.set_overlay_json(&serde_json::json!({ "groups": [group] }).to_string());
        self.dirty = true;
    }
}

/// The overlay group for one preview: the four sides, the arrow, the dot.
fn tube_section_group(preview: &Value) -> Option<Value> {
    let origin = read3(preview.get("origin")?)?;
    let tangent = read3(preview.get("tangent")?)?;
    let left = read3(preview.get("left")?)?;
    let size = preview.get("size")?.as_f64()?.max(1e-6);
    let mut positions: Vec<f64> = Vec::new();
    let mut colors: Vec<f32> = Vec::new();
    let mut segment = |a: [f64; 3], b: [f64; 3], color: [f32; 3]| {
        positions.extend_from_slice(&a);
        positions.extend_from_slice(&b);
        colors.extend_from_slice(&color);
        colors.extend_from_slice(&color);
    };
    for (side, color) in TUBE_SIDE_COLORS {
        let ends = preview.get("sides")?.get(side)?.as_array()?;
        segment(read3(ends.first()?)?, read3(ends.get(1)?)?, color);
    }
    // The arrow: from the path point along the travel, two barbs back.
    let length = 2.0 * size;
    let tip = add(origin, tangent, length);
    segment(origin, tip, TUBE_ARROW_COLOR);
    let barb = 0.3 * size;
    segment(tip, add(add(tip, tangent, -barb), left, barb * 0.6), TUBE_ARROW_COLOR);
    segment(tip, add(add(tip, tangent, -barb), left, -barb * 0.6), TUBE_ARROW_COLOR);
    Some(serde_json::json!({
        "name": OVERLAY_GROUP,
        "renderOrder": 6,
        "lines": { "positions": positions, "colors": colors },
        "points": { "positions": origin.to_vec(), "colors": TUBE_ARROW_COLOR.to_vec(), "size": DOT_SIZE_PX },
    }))
}

