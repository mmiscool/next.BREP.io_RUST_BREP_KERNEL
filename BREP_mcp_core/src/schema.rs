//! The kernel's feature catalogue (`brep_kernel::feature_schema_catalogue`,
//! reached through `brep_render::features`) rendered as JSON Schema.
//!
//! The conversion is a function of the catalogue's parameter **types**
//! (`number`, `string`, `boolean`, `options`, `reference_selection`,
//! `boolean_operation`, `transform`, …) applied to whatever the catalogue
//! reports at runtime. There is no per-feature code here: a feature added to
//! the kernel needs nothing added in this crate. The mapping mirrors the form
//! engine's (`brep_render::features::form_fields_from_schema`) so what the
//! dialog can edit and what a tool call may pass are the same set.
use brep_render::features;
use serde_json::{json, Map, Value};

/// The boolean operations the form engine offers. The catalogue stores only a
/// default operation, not the variant set; the form engine hard-codes this
/// list (`BREP_render/src/features.rs`), and the schema must agree with it.
pub const BOOLEAN_OPS: &[&str] = &["NONE", "UNION", "SUBTRACT", "INTERSECT"];

/// Parameter types the form engine does not render and a tool call may not
/// set. They are listed under `x-unmapped` so a caller sees they exist.
pub const UNMAPPED_TYPES: &[&str] = &[
    "button",
    "spline_points",
    "file",
    "textarea",
    "thread_designation",
];

/// The raw catalogue, exactly as the kernel reports it.
pub fn catalogue() -> Value {
    features::feature_catalogue()
}

/// Every feature entry of the catalogue, in the kernel's presentation order.
pub fn entries() -> Vec<Value> {
    catalogue()
        .get("features")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default()
}

/// One catalogue entry by `type` or `shortName`.
pub fn entry(feature_type: &str) -> Option<Value> {
    features::feature_schema(feature_type)
}

/// The identity fields of a catalogue entry.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeatureIdentity {
    pub feature_type: String,
    pub short_name: String,
    pub long_name: String,
    pub display_builder: bool,
}

pub fn identity(entry: &Value) -> FeatureIdentity {
    let s = |k: &str| entry.get(k).and_then(Value::as_str).unwrap_or("").to_string();
    FeatureIdentity {
        feature_type: s("type"),
        short_name: s("shortName"),
        long_name: s("longName"),
        display_builder: entry
            .get("displayBuilder")
            .and_then(Value::as_bool)
            .unwrap_or(false),
    }
}

/// The JSON Schema for one feature's `inputParams`, derived from its
/// `inputParamsSchema`. `additionalProperties` is `false` so an unknown key is
/// rejected before the engine sees it (see [`crate::validate`]).
pub fn to_json_schema(entry: &Value) -> Value {
    let id = identity(entry);
    let mut properties = Map::new();
    let mut unmapped = Vec::new();
    if let Some(params) = entry.get("inputParamsSchema").and_then(Value::as_object) {
        for (name, spec) in params {
            match param_schema(name, spec) {
                Some(schema) => {
                    properties.insert(name.clone(), schema);
                }
                None => unmapped.push(json!({
                    "name": name,
                    "type": spec.get("type").cloned().unwrap_or(Value::Null),
                })),
            }
        }
    }
    json!({
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "title": id.long_name,
        "description": match design_hint(&id.feature_type) {
            Some(hint) => format!("inputParams of the {} feature (type `{}`). {hint}", id.long_name, id.feature_type),
            None => format!("inputParams of the {} feature (type `{}`)", id.long_name, id.feature_type),
        },
        "type": "object",
        "properties": Value::Object(properties),
        "additionalProperties": false,
        "x-feature": {
            "type": id.feature_type,
            "shortName": id.short_name,
            "longName": id.long_name,
            "displayBuilder": id.display_builder,
        },
        "x-unmapped": unmapped,
    })
}

/// One line for a feature whose common misuse the kernel refuses or silently
/// ignores; the full list is the `design-part` skill. Read by a model that
/// looks the feature up (`feature_schema`, `brep://schema/features/{type}`).
pub fn design_hint(feature_type: &str) -> Option<&'static str> {
    Some(match feature_type {
        "E" => "distanceBack defaults to 10 (two-sided): set it, usually 0; the profile needs a closed loop. Up to faces: list every face it meets.",
        "R" => "Keep the profile on one side of the axis (an edge on the axis is allowed); the axis is `<sketch>:G<line id>` or an edge.",
        "S" => "Segments join only by sharing point ids; loops may nest but never cross; sketch on a planar face or datum plane.",
        "H" => "`face` names a sketch: every non-construction point drills one hole; set boolean.targets to the solid.",
        "F" => "Fillet last; pick edges from scene_entities, never guessed; a radius above a neighbouring face's size or curvature is refused.",
        "CH" => "Edges of one solid only; pick them from scene_entities; distance 0 does nothing.",
        "O.S" => "Positive distance shells inward; run it before curved cuts and rim fillets; wallGroups gives some walls their own thickness.",
        "B" => "Tools must overlap the target by a real amount; touching or tangent operands are refused or do nothing.",
        "PATTERN" => "Copies solids, not features; circular `count and pitch` takes totalAngleDeg as the angle between copies.",
        "M" => "Adds a separate mirrored solid and keeps the source; union them with a Boolean when they are one part.",
        "SW" => "orientationMode translate takes straight paths only; use pathAlign or SWP for curved or closed paths.",
        "LOFT" => "Every section needs the same number of segments and loops.",
        _ => return None,
    })
}

/// The JSON Schema for one parameter, or `None` when the form engine does not
/// map its type either.
fn param_schema(name: &str, spec: &Value) -> Option<Value> {
    let ty = spec.get("type").and_then(Value::as_str).unwrap_or("");
    let hint = spec.get("hint").and_then(Value::as_str);
    let label = spec.get("label").and_then(Value::as_str);
    let mut description = String::new();
    if let Some(l) = label {
        description.push_str(l);
    }
    if let Some(h) = hint {
        if !description.is_empty() {
            description.push_str(" — ");
        }
        description.push_str(h);
    }
    let mut schema = match ty {
        "number" => {
            let mut num = Map::new();
            num.insert("type".into(), json!("number"));
            if let Some(min) = spec.get("min") {
                num.insert("minimum".into(), min.clone());
            }
            if let Some(max) = spec.get("max") {
                num.insert("maximum".into(), max.clone());
            }
            json!({
                "oneOf": [
                    Value::Object(num),
                    { "type": "string", "description": "an expression over the Expressions panel variables and `configurator.*`" }
                ]
            })
        }
        "string" => {
            let mut s = json!({ "type": "string" });
            if name == "id" {
                s["readOnly"] = json!(true);
                s["description"] = json!("the feature's unique id; assigned by the engine, never edited");
            }
            s
        }
        "boolean" => json!({ "type": "boolean" }),
        // A display colour as `#rrggbb` (the form's colour picker writes it).
        "color" => json!({ "type": "string", "pattern": "^#[0-9a-fA-F]{6}$" }),
        // A feature's Colour field: empty for none, `#rrggbb`, or an expression
        // such as `rgb(r, 40, 40)` giving one whole number 0 to 0xffffff.
        "colour_expression" => json!({
            "type": "string",
            "description": "empty for no colour, `#rrggbb`, or an expression such as `rgb(200, 40, 40)` (each component 0 to 255)"
        }),
        "vec3" => {
            // A bare three-component vector param (Transform Face's `pivot`).
            // Each component is a number OR an expression string, exactly as the
            // kernel's shared vec3 reader and the form's Vec3 widget accept — the
            // same `oneOf` a `number` param carries, one per slot.
            let component = json!({
                "oneOf": [
                    { "type": "number" },
                    { "type": "string", "description": "an expression over the Expressions panel variables and `configurator.*`" }
                ]
            });
            json!({
                "type": "array",
                "items": component,
                "minItems": 3,
                "maxItems": 3
            })
        }
        "options" => {
            let options = spec.get("options").cloned().unwrap_or_else(|| json!([]));
            json!({ "enum": options })
        }
        "reference_selection" => {
            let filter = spec
                .get("selectionFilter")
                .and_then(Value::as_array)
                .map(|a| {
                    a.iter()
                        .filter_map(Value::as_str)
                        .collect::<Vec<_>>()
                        .join(", ")
                })
                .unwrap_or_default();
            let multiple = spec.get("multiple").and_then(Value::as_bool).unwrap_or(false);
            let accept_single = spec.get("acceptSingle").and_then(Value::as_bool) == Some(true);
            // The field's own `label — hint` leads, as for every other kind;
            // the reference note follows rather than replacing them.
            let accepts = if multiple && accept_single {
                format!("a reference name or an array of names; accepts: {filter}")
            } else {
                format!("a reference name; accepts: {filter}")
            };
            let note = if description.is_empty() {
                accepts
            } else {
                format!("{description} — {accepts}")
            };
            if multiple && accept_single {
                json!({
                    "anyOf": [{"type":["string","null"]}, {"type":"array","items":{"type":"string"}}],
                    "x-selectionFilter": spec.get("selectionFilter").cloned().unwrap_or(json!([])),
                    "description": note
                })
            } else if multiple {
                json!({ "type": "array", "items": { "type": "string" }, "x-selectionFilter": spec.get("selectionFilter").cloned().unwrap_or(json!([])), "description": note })
            } else {
                json!({ "type": ["string", "null"], "x-selectionFilter": spec.get("selectionFilter").cloned().unwrap_or(json!([])), "description": note })
            }
        }
        "boolean_operation" => json!({
            "type": "object",
            "properties": {
                "operation": { "enum": BOOLEAN_OPS },
                "targets": { "type": "array", "items": { "type": "string" }, "description": "tool solids (SOLID references)" },
                "mergeCoplanarFaces": { "type": "boolean" }
            },
            "additionalProperties": false
        }),
        "transform" => {
            let default = spec.get("default_value");
            let rigid = default
                .map(|d| d.get("translate").is_some() || d.get("rotateEulerDeg").is_some())
                .unwrap_or(false);
            let vec3 = json!({ "type": "array", "items": { "oneOf": [{"type":"number"},{"type":"string"}] }, "minItems": 3, "maxItems": 3 });
            if rigid {
                json!({
                    "type": "object",
                    "properties": { "translate": vec3, "rotateEulerDeg": vec3 },
                    "additionalProperties": false
                })
            } else {
                let properties: serde_json::Map<String, Value> = modeling_transform_keys(spec)
                    .into_iter()
                    .map(|key| (key.to_string(), vec3.clone()))
                    .collect();
                json!({
                    "type": "object",
                    "properties": properties,
                    "additionalProperties": false
                })
            }
        }
        _ => return None,
    };
    if !description.is_empty() && schema.get("description").is_none() {
        schema["description"] = json!(description);
    }
    if let Some(default) = spec.get("default_value") {
        schema["default"] = default.clone();
    }
    schema["x-paramType"] = json!(ty);
    // When the param takes effect at all: the form does not draw it otherwise
    // and the feature ignores it (the kernel's `declared_hidden_params`).
    if let Some(rule) = spec.get("appliesWhen") {
        schema["x-appliesWhen"] = rule.clone();
    }
    if let Some(parts) = spec.get("appliesWhenParts") {
        schema["x-appliesWhenParts"] = parts.clone();
    }
    Some(schema)
}

/// An `appliesWhen` rule in words, for the docs: `section is Rectangle`,
/// `datum is empty and placement is not Tangent to face`.
pub fn applies_when_text(rule: &Value) -> String {
    let words = |condition: &Value| -> String {
        let field = condition["field"].as_str().unwrap_or("?");
        let list = |values: &Value| {
            values
                .as_array()
                .map(|values| {
                    values
                        .iter()
                        .map(|value| value.as_str().map(str::to_string).unwrap_or_else(|| value.to_string()))
                        .collect::<Vec<_>>()
                        .join(" or ")
                })
                .unwrap_or_default()
        };
        if condition.get("is").is_some() {
            format!("{field} is {}", list(&condition["is"]))
        } else if condition.get("isNot").is_some() {
            format!("{field} is not {}", list(&condition["isNot"]))
        } else if let Some(empty) = condition["empty"].as_bool() {
            format!("{field} is {}", if empty { "empty" } else { "set" })
        } else {
            condition.to_string()
        }
    };
    match rule {
        Value::Array(all) => all.iter().map(words).collect::<Vec<_>>().join(" and "),
        one => words(one),
    }
}

/// The keys a MODELING `transform` param (`{position, rotationEuler, scale}`)
/// takes: those its schema `default_value` carries, the same discriminator the
/// form engine reads. A rigid-motion feature (Transform Face) omits `scale`
/// from its default, and so has no `scale` here — neither offered in the tool
/// schema nor accepted by the validator. A default that names none of the three
/// keeps all three.
pub(crate) fn modeling_transform_keys(spec: &Value) -> Vec<&'static str> {
    const ALL: [&str; 3] = ["position", "rotationEuler", "scale"];
    let default = spec.get("default_value");
    let declared: Vec<&'static str> = ALL
        .into_iter()
        .filter(|key| default.is_some_and(|d| d.get(key).is_some()))
        .collect();
    if declared.is_empty() { ALL.to_vec() } else { declared }
}

/// A feature's default `inputParams` (one key per schema param, seeded from
/// `default_value`; `id` is `null` until the engine assigns one).
pub fn defaults(feature_type: &str) -> Value {
    features::feature_default_params(feature_type)
}

/// Defaults from a document-owned schema, including an installed plugin.
pub fn defaults_from_entry(entry: &Value) -> Value {
    let params = entry["inputParamsSchema"].as_object();
    // The common `suppress` and `colour` fields are written only once they
    // are set (as in `feature_default_params`).
    Value::Object(params.into_iter().flatten().filter(|(key, _)| !matches!(key.as_str(), "suppress" | "colour")).map(|(key, spec)| {
        (key.clone(), spec.get("default_value").cloned().unwrap_or(Value::Null))
    }).collect())
}

/// Does this feature carry a SKETCH in its `persistentData`?
///
/// The two type codes the engine's own catalogue answers to for the sketch
/// producer (`brep_render::features` matches the same pair for its icon), so
/// this asks the catalogue rather than carrying a list of sketch-ish features.
pub fn carries_sketch(feature_type: &str) -> bool {
    matches!(feature_type, "S" | "SKETCH")
}

/// The JSON Schema of a sketch feature's `persistentData` — the block a caller
/// must supply to build a profile, and the one thing `inputParamsSchema` cannot
/// describe (it covers `inputParams` only, so `sketchPlane` and `projectedEdges`
/// were all a caller could see; the geometry lived in an undocumented sibling).
///
/// Shaped after `brep_render::sketch::SketchDoc` — points, geometries and
/// constraints — and pinned to it by `the_sketch_example_round_trips`, which
/// parses [`sketch_example`] with the real type and requires an identical
/// re-serialisation. A change to the type that this schema does not follow
/// fails that test.
pub fn sketch_persistent_schema() -> Value {
    json!({
        "type": "object",
        "description": "A sketch feature's persistentData. `sketch` holds the profile geometry; `basis` gives the plane when `inputParams.sketchPlane` is null.",
        "properties": {
            "basis": {
                "type": "object",
                "description": "The sketch plane's frame in world space, used when `inputParams.sketchPlane` names nothing. Sketch coordinates are (u, v) in this frame: `origin + u*x + v*y`.",
                "properties": {
                    "origin": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "x": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "y": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "z": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }
                }
            },
            "sketch": {
                "type": "object",
                "description": "The profile. Geometry references POINT IDS, never inline coordinates, so two segments meet exactly when they name the same point id — which is also what makes a loop closed. An open chain is a path (a sweep spine), not a face: a solid needs a closed loop.",
                "properties": {
                    "points": {
                        "type": "array",
                        "description": "The sketch's points, in plane-local (u, v) millimetres.",
                        "items": {
                            "type": "object",
                            "properties": {
                                "id": { "description": "Stable id, referenced by `geometries[].points`. A number in practice; a string is legal." },
                                "x": { "type": "number", "description": "u, in mm" },
                                "y": { "type": "number", "description": "v, in mm" },
                                "fixed": { "type": "boolean", "description": "Retired: a point is held by a `⏚` ground constraint, never by a flag, and the flag is never written back. On input, `true` adds a `⏚` to a point no constraint names; on a constrained point it is dropped with a notice." },
                                "construction": { "type": "boolean" },
                                "externalReference": { "type": "boolean", "description": "Adopted from a picked edge endpoint." }
                            },
                            "required": ["id", "x", "y"]
                        }
                    },
                    "geometries": {
                        "type": "array",
                        "description": "The segments, each naming point ids: line = [start, end]; arc = [centre, start, end] (counter-clockwise start→end); circle = [centre, radiusPoint]; ellipse = [centre, majorEnd, minorEnd]; ellipseArc = [centre, majorEnd, minorEnd, start, end] (the ellipse's arc, counter-clockwise start→end, both on the ellipse; fixed: the solver does not move its points); bezier = [p0, p1, p2, p3, …] (every three ids a further cubic span).",
                        "items": {
                            "type": "object",
                            "properties": {
                                "id": { "description": "Stable id. A revolve axis names a sketch line as `{sketchFeatureId}:G{id}`." },
                                "type": { "type": "string", "enum": ["line", "arc", "circle", "ellipse", "ellipseArc", "bezier"] },
                                "points": { "type": "array", "description": "Point ids, in the order this geometry type defines." },
                                "construction": { "type": "boolean", "description": "Constrains but never models: excluded from profiles, drawn dashed." }
                            },
                            "required": ["id", "type", "points"]
                        }
                    },
                    "constraints": {
                        "type": "array",
                        "description": "Solver constraints, each `{id, type, points, value?}`. `[]` is valid for geometry authored by coordinates: the solve does not move an unconstrained point. `{\"id\": 1, \"type\": \"⏚\", \"points\": [pointId]}` grounds a point where it is.",
                        "items": { "type": "object" }
                    }
                },
                "required": ["points", "geometries"]
            }
        }
    })
}

/// A minimal, real sketch `persistentData`: a closed unit square on the world
/// XY plane with no constraints. Parsed back through the engine's own
/// `SketchDoc` by the test below, so it cannot describe a shape the type does
/// not accept.
pub fn sketch_example() -> Value {
    json!({
        "basis": { "origin": [0.0, 0.0, 0.0], "x": [1.0, 0.0, 0.0], "y": [0.0, 1.0, 0.0], "z": [0.0, 0.0, 1.0] },
        "sketch": {
            "points": [
                { "id": 1, "x": 0.0, "y": 0.0, "construction": false, "externalReference": false },
                { "id": 2, "x": 10.0, "y": 0.0, "construction": false, "externalReference": false },
                { "id": 3, "x": 10.0, "y": 10.0, "construction": false, "externalReference": false },
                { "id": 4, "x": 0.0, "y": 10.0, "construction": false, "externalReference": false }
            ],
            "geometries": [
                { "id": 10, "type": "line", "points": [1, 2], "construction": false },
                { "id": 11, "type": "line", "points": [2, 3], "construction": false },
                { "id": 12, "type": "line", "points": [3, 4], "construction": false },
                { "id": 13, "type": "line", "points": [4, 1], "construction": false }
            ],
            "constraints": []
        },
        "dimOffsets": {},
        "externalRefs": []
    })
}

/// The whole catalogue rendered: `{version, features: [{type, shortName,
/// longName, displayBuilder, schema, defaults}]}`. What `brep://schema/features`
/// serves and what `brep-mcp schema` prints.
pub fn all() -> Value {
    let cat = catalogue();
    all_from_catalogue(&cat)
}

/// Convert a live document's owned catalogue using the same public schema
/// contract as the sessionless built-in resources.
pub fn all_from_catalogue(cat: &Value) -> Value {
    let features: Vec<Value> = cat["features"].as_array().into_iter().flatten()
        .map(|e| {
            let id = identity(e);
            let mut entry = json!({
                "type": id.feature_type,
                "shortName": id.short_name,
                "longName": id.long_name,
                "displayBuilder": id.display_builder,
                "schema": to_json_schema(e),
                "defaults": defaults_from_entry(e),
            });
            // Only the features that HAVE one carry the key: a `null` on every
            // other feature is noise in a checked-in file.
            if carries_sketch(&id.feature_type) {
                entry["persistentData"] = sketch_persistent_schema();
                entry["persistentDataExample"] = sketch_example();
            }
            entry
        })
        .collect();
    json!({
        "version": cat.get("version").cloned().unwrap_or(Value::Null),
        "features": features,
    })
}

