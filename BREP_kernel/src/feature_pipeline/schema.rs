//! The feature-schema catalogue — kernel-owned feature DEFINITIONS.
//!
//! Each feature's schema lives WITH its own code (`features/<feat>.rs` exposes
//! `schema()` — name, display-builder flag, `inputParamsSchema` — exactly the
//! shape the caller's feature classes declared). This module only AGGREGATES them, in
//! the registry's presentation order, and serves the catalogue to the caller's feature editor
//! via [`feature_schemas_json`]. The caller's feature registry initializes from this;
//! there is no caller-side schema. Function-valued UI fields (button actions,
//! custom widgets) cannot cross the JSON boundary — the caller's hook code merges
//! those back per-param at registry init.

use wasm_bindgen::prelude::*;

/// Assemble the catalogue from every feature's own `schema()`. The assembly
/// constraint schemas join the export under their own
/// `assemblyConstraints` namespace so the dialog engine renders them with the
/// same machinery.
pub fn feature_schema_catalogue() -> serde_json::Value {
    let mut catalogue = feature_schemas_as_declared();
    if let Some(features) = catalogue.get_mut("features").and_then(serde_json::Value::as_array_mut) {
        for feature in features {
            // The Colour field goes on the features that make or reshape bodies
            // (`colour::takes_colour`), drawn beside Suppress.
            let takes_colour = feature.get("type").and_then(serde_json::Value::as_str).is_some_and(super::colour::takes_colour);
            if let Some(params) = feature.get_mut("inputParamsSchema").and_then(serde_json::Value::as_object_mut) {
                params.entry("suppress").or_insert_with(suppress_schema);
                if takes_colour {
                    params.entry(super::colour::PARAM).or_insert_with(super::colour::colour_schema);
                }
            }
        }
    }
    catalogue
}

/// The `suppress` field EVERY feature carries, added here once rather than in
/// each feature's own schema: 0 or empty (the default) runs the feature, 1
/// suppresses it, and an expression decides by its value (`pins_x == 0`). A
/// suppressed feature makes nothing; a feature given only its outputs passes
/// through empty (`execute_history_observed`). It is the one suppress control
/// a feature has.
pub fn suppress_schema() -> serde_json::Value {
    serde_json::json!({
        "type": "number",
        "default_value": 0,
        "step": 1,
        "group": "Suppress",
        "label": "Suppress",
        "hint": "0 runs this feature, 1 suppresses it (it makes nothing, and a feature given only its outputs makes nothing too, saying why); or an expression such as `pins_x == 0`"
    })
}

/// Every feature's schema exactly as its own `schema()` declares it.
fn feature_schemas_as_declared() -> serde_json::Value {
    serde_json::json!({
        "version": 1,
        "assemblyConstraints": super::assembly::constraint_schema_catalogue(),
        "features": [
            super::features::datum::schema(),
            super::features::plane::schema(),
            super::features::cube::schema(),
            super::features::cylinder::schema(),
            super::features::cone::schema(),
            super::features::sphere::schema(),
            super::features::torus::schema(),
            super::features::pyramid::schema(),
            super::features::polyhedron::schema(),
            super::features::hull::schema(),
            super::features::minkowski::schema(),
            super::features::nurbs_solid::schema(),
            super::features::import3d::schema(),
            super::features::sketch::schema(),
            super::features::sketch3d::schema(),
            super::features::spline::schema(),
            super::features::waypoint::schema(),
            super::features::member::schema(),
            super::features::member_bend::schema(),
            super::features::frame_plate::schema(),
            super::features::weldment_cut::schema(),
            super::features::weld::schema(),
            super::features::weld::groove::schema(),
            super::features::weld::tack_schema(),
            super::features::weld::lap::spot_schema(),
            super::features::weld::lap::seam_schema(),
            super::features::weld::lap::plug_schema(),
            super::features::weld::groove::edge::edge_schema(),
            super::features::weld::groove::edge::corner_schema(),
            super::features::weld::groove::edge::surfacing_schema(),
            super::features::weld::custom::schema(),
            super::features::gear::spur::schema(),
            super::features::gear::helical::schema(),
            super::features::gear::helical::herringbone_schema(),
            super::features::gear::rack::schema(),
            super::features::gear::ring::schema(),
            super::features::gear::sprocket::schema(),
            super::features::gear::timing_pulley::schema(),
            super::features::gear::straight_spline::schema(),
            super::features::gear::involute_spline::schema(),
            super::features::gear::ratchet::schema(),
            super::features::gear::geneva::schema(),
            super::features::gear::worm::schema(),
            super::features::gear::cycloidal::disc_schema(),
            super::features::gear::cycloidal::ring_schema(),
            super::features::gear::cycloidal_gear::schema(),
            super::features::gear::bevel::schema(),
            super::features::gear::elliptical::schema(),
            super::features::gear::worm_wheel::schema(),
            super::features::gear::crown::schema(),
            super::features::gear::lantern::schema(),
            super::features::gear::star::schema(),
            super::features::gear::beveloid::schema(),
            super::features::gear::lobed::schema(),
            super::features::helix::schema(),
            super::features::extrude::schema(),
            super::features::boolean::schema(),
            super::features::fillet::schema(),
            super::features::chamfer::schema(),
            super::features::draft::schema(),
            super::features::offset_shell::schema(),
            super::features::offset_face::schema(),
            super::features::push_face::schema(),
            super::features::transform_face::schema(),
            super::features::delete_face::schema(),
            super::features::refit_faces::schema(),
            super::features::deform_face::schema(),
            super::features::sew_to_solid::schema(),
            super::features::thicken::schema(),
            super::features::sheet_metal_tab::schema(),
            super::features::sheet_metal_contour_flange::schema(),
            super::features::sheet_metal_flange::schema(),
            super::features::sheet_metal_hem::schema(),
            super::features::sheet_metal_closed_corner::schema(),
            super::features::sheet_metal_mirror::schema(),
            super::features::sheet_metal_corner::schema_fillet(),
            super::features::sheet_metal_corner::schema_chamfer(),
            super::features::sheet_metal_cutout::schema(),
            super::features::loft::schema(),
            super::features::fill::schema(),
            super::features::mirror::schema(),
            super::features::split::schema(),
            super::features::split_face::schema(),
            super::features::emboss::schema(),
            super::features::revolve::schema(),
            super::features::rib::schema(),
            super::features::sweep::schema(),
            super::features::path_sweep::schema(),
            super::features::hole::schema(),
            super::features::tube::schema(),
            super::features::transform::schema(),
            super::features::pattern::schema(),
            super::features::assembly_component::schema(),
            super::features::assembly_pattern::schema()
        ]
    })
}

/// wasm boundary: the whole feature-schema catalogue as JSON.
#[wasm_bindgen]
pub fn feature_schemas_json() -> String {
    feature_schema_catalogue().to_string()
}

/// The DIALOG FIELD-VISIBILITY hook, kernel-owned like the schemas themselves.
///
/// Given a feature's `type` (its `shortName`, e.g. `"H"`) and the dialog's
/// CURRENT param values, return the param keys that should be HIDDEN for those
/// values — the choke point every schema-driven dialog consults to decide which
/// fields to draw. A feature opts in by exposing its own `hidden_params(values)`
/// beside its `schema()` (see `features::hole::hidden_params`); the mechanism is
/// uniform across every dialog, and a feature that declares no hook (or an
/// unknown type) hides nothing, so all its fields stay visible.
///
/// The form engine is immediate-mode and re-runs this every frame against the
/// live values, which is what makes one pure function serve both "the dialog was
/// just opened" and "a field just changed" — there is no separate event to wire.
pub fn feature_hidden_params(feature_type: &str, values: &serde_json::Value) -> Vec<String> {
    let keys: Vec<&'static str> = match feature_type {
        "H" => super::features::hole::hidden_params(values),
        "F" => super::features::fillet::hidden_params(values),
        "B" => super::features::boolean::hidden_params(values),
        "XFORM" => super::features::transform::hidden_params(values),
        "HULL" => super::features::hull::hidden_params(values),
        "MINKOWSKI" => super::features::minkowski::hidden_params(values),
        "SPF" => super::features::split_face::hidden_params(values),
        "EMB" => super::features::emboss::hidden_params(values),
        "TU" | "TUBE" => super::features::tube::hidden_params(values),
        "DRAFT" => super::features::draft::hidden_params(values),
        "PATTERN" => super::features::pattern::hidden_params(values),
        "APAT" | "PATTERN COMPONENT" => super::features::assembly_pattern::hidden_params(values),
        "SM.CLOSED_CORNER" => super::features::sheet_metal_closed_corner::hidden_params(values),
        "FRAME" => super::features::member::hidden_params(values),
        "FRAME.PLATE" => super::features::frame_plate::hidden_params(values),
        "WELD" => super::features::weld::hidden_params(values),
        "WELD.GROOVE" => super::features::weld::groove::hidden_params(values),
        "WELD.TACK" => super::features::weld::tack_hidden_params(values),
        "GEAR.SPUR" => super::features::gear::spur::hidden_params(values),
        "GEAR.BEVELOID" => super::features::gear::beveloid::hidden_params(values),
        "GEAR.RACK" => super::features::gear::rack::hidden_params(values),
        "GEAR.HELICAL" | "GEAR.HERRINGBONE" => super::features::gear::helical::hidden_params(values),
        "GEAR.RING" => super::features::gear::ring::hidden_params(values),
        "GEAR.SPLINE_STRAIGHT" => super::features::gear::straight_spline::hidden_params(values),
        "GEAR.SPLINE_INV" => super::features::gear::involute_spline::hidden_params(values),
        "GEAR.BEVEL" => super::features::gear::bevel::hidden_params(values),
        "GEAR.ELLIPTICAL" | "GEAR.LOBED" => super::features::gear::elliptical::hidden_params(values),
        "GEAR.TIMING_PULLEY" => super::features::gear::timing_pulley::hidden_params(values),
        "GEAR.RATCHET" => super::features::gear::ratchet::hidden_params(values),
        _ => Vec::new(),
    };
    let mut hidden: Vec<String> = keys.into_iter().map(str::to_owned).collect();
    for key in declared_hidden_params(feature_type, values).into_iter().chain(boolean_group_hidden(feature_type, values)) {
        if !hidden.contains(&key) {
            hidden.push(key);
        }
    }
    hidden
}

/// The Boolean group's own rule, for every `boolean_operation` param: with the
/// operation NONE nothing is combined, so its tool solids and its merge switch
/// are not drawn (`<param>.targets`, `<param>.mergeCoplanarFaces`). The
/// operation reads as the param's stored value, else its schema default (a
/// Hole's is SUBTRACT), else NONE.
pub fn boolean_group_hidden(feature_type: &str, values: &serde_json::Value) -> Vec<String> {
    let Some(params) = params_schema(feature_type).as_object() else {
        return Vec::new();
    };
    let mut hidden = Vec::new();
    for (name, spec) in params {
        if spec.get("type").and_then(serde_json::Value::as_str) != Some("boolean_operation") {
            continue;
        }
        let operation = values
            .get(name)
            .and_then(|value| value.get("operation"))
            .filter(|value| !value.is_null())
            .or_else(|| spec.get("default_value").and_then(|value| value.get("operation")))
            .and_then(serde_json::Value::as_str)
            .unwrap_or("NONE");
        if operation.trim().eq_ignore_ascii_case("NONE") {
            hidden.push(format!("{name}.targets"));
            hidden.push(format!("{name}.mergeCoplanarFaces"));
        }
    }
    hidden
}

/// The params a feature's SCHEMA declares do not apply to `values`: each param
/// may carry `appliesWhen`, one condition or a list that must ALL hold:
///
/// * `{"field": "section", "is": ["Rectangle"]}`: the field's value is one of
///   these (text compares trimmed, case ignored, as the features read it);
/// * `{"field": "placement", "isNot": ["Tangent to face"]}`: it is none of these;
/// * `{"field": "datum", "empty": true}`: the field is empty (absent, null,
///   blank text or an empty list), or with `false` that it is set.
///
/// A composite param (a transform) may instead rule on one of its parts with
/// `appliesWhenParts: {"rotationEuler": <rule>}`, which hides `transform.rotationEuler`.
///
/// A field absent from `values` reads as its schema `default_value`, so a
/// document saved before the controlling field existed reads as that field's
/// default. A param that does not apply is not drawn by any form; its stored
/// value is kept (switching back restores it) and the feature ignores it.
pub fn declared_hidden_params(feature_type: &str, values: &serde_json::Value) -> Vec<String> {
    let Some(params) = declared_rules().get(feature_type.trim()) else {
        return Vec::new();
    };
    params
        .iter()
        .filter(|(_, rule)| !applies(rule, values, params_schema(feature_type)))
        .map(|(name, _)| name.clone())
        .collect()
}

/// The params of any form schema (an `inputParamsSchema`-shaped object: PMI
/// annotations and views, sheet objects) whose `appliesWhen` rule does not hold
/// for `values`, by the same rules as `declared_hidden_params`. Unlike the
/// feature lookup it reads the schema it is given, so an object form that is
/// not a feature declares its rules in its own schema.
pub fn schema_hidden_params(params_schema: &serde_json::Value, values: &serde_json::Value) -> Vec<String> {
    let Some(params) = params_schema.as_object() else {
        return Vec::new();
    };
    params
        .iter()
        .filter_map(|(name, spec)| spec.get("appliesWhen").map(|rule| (name, rule)))
        .filter(|(_, rule)| !applies(rule, values, params_schema))
        .map(|(name, _)| name.clone())
        .collect()
}

/// Every feature's `inputParamsSchema`, keyed by both its `type` and its
/// `shortName`, built once: the forms ask every frame.
fn schemas_by_type() -> &'static std::collections::HashMap<String, serde_json::Value> {
    static SCHEMAS: std::sync::OnceLock<std::collections::HashMap<String, serde_json::Value>> =
        std::sync::OnceLock::new();
    SCHEMAS.get_or_init(|| {
        let mut map = std::collections::HashMap::new();
        if let Some(features) = feature_schema_catalogue()["features"].as_array() {
            for feature in features {
                let params = feature["inputParamsSchema"].clone();
                for key in ["type", "shortName"] {
                    if let Some(name) = feature[key].as_str() {
                        map.entry(name.to_string()).or_insert_with(|| params.clone());
                    }
                }
            }
        }
        map
    })
}

fn params_schema(feature_type: &str) -> &'static serde_json::Value {
    static NULL: serde_json::Value = serde_json::Value::Null;
    schemas_by_type().get(feature_type.trim()).unwrap_or(&NULL)
}

/// Per feature type, the params that declare `appliesWhen`, with the rule.
fn declared_rules() -> &'static std::collections::HashMap<String, Vec<(String, serde_json::Value)>> {
    static RULES: std::sync::OnceLock<std::collections::HashMap<String, Vec<(String, serde_json::Value)>>> =
        std::sync::OnceLock::new();
    RULES.get_or_init(|| {
        schemas_by_type()
            .iter()
            .filter_map(|(ty, params)| {
                let rules: Vec<(String, serde_json::Value)> = params
                    .as_object()?
                    .iter()
                    .flat_map(|(name, spec)| {
                        let whole = spec.get("appliesWhen").map(|rule| (name.clone(), rule.clone()));
                        // A composite param (a transform) may rule on one part:
                        // `appliesWhenParts: {"rotationEuler": rule}` hides `name.part`.
                        let parts = spec
                            .get("appliesWhenParts")
                            .and_then(serde_json::Value::as_object)
                            .into_iter()
                            .flatten()
                            .map(move |(part, rule)| (format!("{name}.{part}"), rule.clone()));
                        whole.into_iter().chain(parts)
                    })
                    .collect();
                (!rules.is_empty()).then(|| (ty.clone(), rules))
            })
            .collect()
    })
}

/// Whether an `appliesWhen` rule holds for `values` (see [`declared_hidden_params`]).
/// A malformed condition holds, so a typo never hides a field.
pub fn applies(rule: &serde_json::Value, values: &serde_json::Value, schema: &serde_json::Value) -> bool {
    use serde_json::Value;
    let condition = |condition: &Value| -> bool {
        let Some(field) = condition.get("field").and_then(Value::as_str) else {
            return true;
        };
        let value = match values.get(field) {
            Some(value) if !value.is_null() => value,
            _ => schema.get(field).and_then(|spec| spec.get("default_value")).unwrap_or(&Value::Null),
        };
        if let Some(allowed) = condition.get("is").and_then(Value::as_array) {
            return allowed.iter().any(|allowed| same_value(allowed, value));
        }
        if let Some(barred) = condition.get("isNot").and_then(Value::as_array) {
            return !barred.iter().any(|barred| same_value(barred, value));
        }
        if let Some(empty) = condition.get("empty").and_then(Value::as_bool) {
            return is_empty(value) == empty;
        }
        true
    };
    match rule {
        Value::Array(all) => all.iter().all(condition),
        one => condition(one),
    }
}

fn same_value(allowed: &serde_json::Value, value: &serde_json::Value) -> bool {
    match (allowed.as_str(), value.as_str()) {
        (Some(a), Some(b)) => a.trim().eq_ignore_ascii_case(b.trim()),
        _ => allowed == value,
    }
}

fn is_empty(value: &serde_json::Value) -> bool {
    match value {
        serde_json::Value::Null => true,
        serde_json::Value::String(text) => text.trim().is_empty(),
        serde_json::Value::Array(items) => items.iter().all(is_empty),
        _ => false,
    }
}

