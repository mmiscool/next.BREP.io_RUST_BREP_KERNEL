//! Versioned transfer of native weld definitions for a matching preparation.
use brep_render::brep_kernel::{self, feature_pipeline::weldment::View, AffineTransform};
use brep_render::engine_state::EngineState;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};

const FORMAT: &str = "brep-weld-json";
const VERSION: u32 = 1;
const UNITS: &str = "mm";
const SPACE: &str = "DOCUMENT_WORLD";
const STAGE: &str = "AS_MACHINED";
const POSE_TOLERANCE: f64 = 1e-8;

#[derive(Deserialize, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct WeldPacket {
    format: String,
    version: u32,
    units: String,
    coordinate_space: String,
    stage: String,
    preparation_sha256: String,
    occurrences: Vec<Occurrence>,
    welds: Vec<Definition>,
}

#[derive(Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PacketExport {
    pub packet: WeldPacket,
}

#[derive(Deserialize, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct Occurrence {
    path: String,
    model_from_occurrence: [f64; 16],
}

#[derive(Deserialize, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct Definition {
    id: String,
    kind: String,
    parameters: BTreeMap<String, Value>,
    references: Vec<Reference>,
}

#[derive(Deserialize, PartialEq, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
struct Reference {
    name: String,
    kind: String,
}

#[derive(Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ImportedWelds {
    imported: Vec<String>,
}

fn check_scene(state: &EngineState) -> Result<(), String> {
    if state.run_pending() || state.history.busy().is_some() {
        return Err("Finish rebuilding before transferring welds".into());
    }
    if state.expression_preview().is_some() {
        return Err("Close the expression preview before transferring welds".into());
    }
    if state.history.rollback() < state.history.len().saturating_sub(1) {
        return Err("Roll to the end of history before transferring welds".into());
    }
    state.body_readable()?;
    let weldment = state.weldment_state();
    if weldment.view != View::AsMachined || weldment.machining_start.is_some() {
        return Err("Weld JSON version 1 requires As machined without a machining boundary".into());
    }
    Ok(())
}

fn plugin_pins(document: &Value, parts: &Value) -> Value {
    let children = parts
        .as_object()
        .into_iter()
        .flatten()
        .map(|(name, entry)| {
            let child = &entry["document"];
            (name, plugin_pins(child, &child["partsLibrary"]))
        })
        .collect::<BTreeMap<_, _>>();
    json!([document["plugins"], children])
}

fn preparation_digest(state: &EngineState, first_weld: usize) -> String {
    let mut document = state.history.prefix_request();
    document["features"] = json!(&state.history.features()[..first_weld]);
    document["stopAtId"] = Value::Null;
    document["stopBeforeId"] = Value::Null;
    document["weldment"] = Value::Null;
    let parts = state.history.parts_library();
    super::weld_inspections::fingerprint(json!([
        super::weld_inspections::inputs(&document, parts),
        plugin_pins(&document, parts)
    ]))
}

fn checked_pose(path: &str, elements: [f64; 16]) -> Result<AffineTransform, String> {
    let pose = AffineTransform { elements };
    if !pose.is_rigid(POSE_TOLERANCE) {
        return Err(format!(
            "Occurrence '{path}' must have a finite proper rigid pose"
        ));
    }
    Ok(pose)
}

fn occurrences(state: &EngineState) -> Result<BTreeMap<String, [f64; 16]>, String> {
    let mut output = BTreeMap::new();
    for component in state.assembly_components() {
        let pose = checked_pose(&component.id, component.transform)?;
        output.insert(component.id.clone(), pose.elements);
        for (nested, matrix) in &component.nested_poses {
            let path = format!("{}:{nested}", component.id);
            let local = checked_pose(&path, *matrix)?;
            output.insert(path, pose.compose(&local)?.elements);
        }
    }
    Ok(output)
}

fn check_poses(state: &EngineState, packet: &[Occurrence]) -> Result<(), String> {
    let mut live = occurrences(state)?;
    for occurrence in packet {
        let path = &occurrence.path;
        let supplied = checked_pose(path, occurrence.model_from_occurrence)?;
        let expected = live
            .remove(path)
            .ok_or_else(|| format!("Missing or repeated occurrence '{path}'"))?;
        if expected
            .iter()
            .zip(supplied.elements)
            .any(|(a, b)| (a - b).abs() > POSE_TOLERANCE)
        {
            return Err(format!("Occurrence '{path}' has a different model pose"));
        }
    }
    if let Some(path) = live.keys().next() {
        return Err(format!("Packet is missing occurrence '{path}'"));
    }
    Ok(())
}

fn reference_field(kind: &str) -> Result<&'static str, String> {
    match kind {
        "WELD" | "WELD.GROOVE" => Ok("seam"),
        "WELD.CUSTOM" => Ok("filler"),
        _ => Err(format!(
            "Unsupported weld kind '{kind}' for Weld JSON version 1"
        )),
    }
}

fn parameters(
    state: &EngineState,
    kind: &str,
    authored: &BTreeMap<String, Value>,
) -> Result<BTreeMap<String, Value>, String> {
    let schema = state
        .feature_schema(kind)
        .ok_or_else(|| format!("Missing schema for '{kind}'"))?;
    let fields = schema["inputParamsSchema"]
        .as_object()
        .ok_or("Missing weld parameter schema")?;
    if let Some(key) = authored
        .keys()
        .find(|key| *key == "id" || !fields.contains_key(*key))
    {
        return Err(format!("Unsupported weld parameter '{key}'"));
    }
    Ok(fields
        .iter()
        .filter(|(key, _)| *key != "id")
        .map(|(key, field)| {
            let value = authored.get(key).unwrap_or(&field["default_value"]);
            (key.clone(), value.clone())
        })
        .collect())
}

fn references(
    kind: &str,
    parameters: &BTreeMap<String, Value>,
    live: &BTreeMap<&str, &'static str>,
) -> Result<Vec<Reference>, String> {
    let field = reference_field(kind)?;
    let names = brep_kernel::reference_names(parameters.get(field));
    if names.is_empty() || (kind == "WELD.CUSTOM" && names.len() != 1) {
        return Err(format!("Missing or invalid picks in '{field}'"));
    }
    names
        .into_iter()
        .map(|name| {
            let kind_at_name = live
                .get(name.as_str())
                .copied()
                .ok_or_else(|| format!("Missing weld reference '{name}'"))?;
            let accepted = match kind {
                "WELD.GROOVE" => matches!(kind_at_name, "EDGE" | "FACE"),
                "WELD.CUSTOM" => kind_at_name == "SOLID",
                _ => matches!(
                    kind_at_name,
                    "EDGE" | "PATH" | "FACE" | "SOLID" | "COMPONENT"
                ),
            };
            if !accepted {
                return Err(format!(
                    "Weld reference '{name}' has unsupported kind {kind_at_name}"
                ));
            }
            Ok(Reference {
                name,
                kind: kind_at_name.into(),
            })
        })
        .collect()
}

fn check_id(id: &str, used: &mut BTreeSet<String>) -> Result<(), String> {
    brep_kernel::validate_feature_name(id)
        .map_err(|error| format!("Invalid weld ID '{id}': {error}"))?;
    if !used.insert(id.into()) {
        return Err(format!("Duplicate weld ID '{id}'"));
    }
    Ok(())
}

pub fn export(state: &EngineState) -> Result<WeldPacket, String> {
    check_scene(state)?;
    let features = state.history.features();
    let first_weld = features
        .iter()
        .position(|f| brep_kernel::is_weld_type(f["type"].as_str().unwrap_or_default()))
        .ok_or("The document has no welds to transfer")?;
    let mut used = features[..first_weld]
        .iter()
        .filter_map(|feature| feature["inputParams"]["id"].as_str().map(str::to_owned))
        .collect();
    let live = state.weld_preparation_reference_kinds();
    let applied = state
        .weld_joint_rows()
        .into_iter()
        .map(|row| (row.id, row.status))
        .collect::<BTreeMap<_, _>>();
    let mut welds = Vec::new();
    for feature in &features[first_weld..] {
        let kind = feature["type"].as_str().unwrap_or_default();
        if !brep_kernel::is_weld_type(kind) {
            return Err("Weld JSON version 1 requires a trailing group of welds".into());
        }
        reference_field(kind)?;
        let mut authored: BTreeMap<String, Value> =
            serde_json::from_value(feature["inputParams"].clone())
                .map_err(|error| format!("Invalid weld parameters: {error}"))?;
        let id = authored
            .remove("id")
            .and_then(|value| value.as_str().map(str::to_owned))
            .ok_or("Missing weld ID")?;
        check_id(&id, &mut used)?;
        if !feature["persistentData"].is_null()
            && !feature["persistentData"]
                .as_object()
                .is_some_and(|data| data.is_empty())
        {
            return Err(format!("Weld '{id}' contains unsupported persistent data"));
        }
        let status = applied.get(&id).map(String::as_str).unwrap_or("UNRESOLVED");
        if !matches!(status, "MODELED" | "ANNOTATION" | "CUSTOM") {
            return Err(format!("Weld '{id}' is {status} and cannot be transferred"));
        }
        let parameters =
            parameters(state, kind, &authored).map_err(|error| format!("Weld '{id}': {error}"))?;
        let references = references(kind, &parameters, &live)
            .map_err(|error| format!("Weld '{id}': {error}"))?;
        welds.push(Definition {
            id,
            kind: kind.into(),
            parameters,
            references,
        });
    }
    Ok(WeldPacket {
        format: FORMAT.into(),
        version: VERSION,
        units: UNITS.into(),
        coordinate_space: SPACE.into(),
        stage: STAGE.into(),
        preparation_sha256: preparation_digest(state, first_weld),
        occurrences: occurrences(state)?
            .into_iter()
            .map(|(path, model_from_occurrence)| Occurrence {
                path,
                model_from_occurrence,
            })
            .collect(),
        welds,
    })
}

/// Preflight the complete packet before the batch can touch live history.
pub fn import_batch(state: &EngineState, packet: WeldPacket) -> Result<Value, String> {
    if packet.format != FORMAT || packet.version != VERSION {
        return Err("Unsupported weld JSON format or version".into());
    }
    if packet.units != UNITS {
        return Err("Weld JSON version 1 requires millimetres (mm)".into());
    }
    if packet.coordinate_space != SPACE || packet.stage != STAGE {
        return Err("Weld JSON version 1 requires DOCUMENT_WORLD and AS_MACHINED".into());
    }
    if packet.welds.is_empty() {
        return Err("The weld packet is empty".into());
    }
    check_scene(state)?;
    let current = state.history.features();
    let mut used = current
        .iter()
        .filter_map(|feature| feature["inputParams"]["id"].as_str().map(str::to_owned))
        .collect();
    for weld in &packet.welds {
        check_id(&weld.id, &mut used)?;
    }
    if current
        .iter()
        .any(|feature| brep_kernel::is_weld_type(feature["type"].as_str().unwrap_or_default()))
    {
        return Err("Select the matching weld-free preparation document".into());
    }
    check_poses(state, &packet.occurrences)?;
    if packet.preparation_sha256 != preparation_digest(state, current.len()) {
        return Err("The target preparation does not match the weld packet".into());
    }
    let live = state.weld_preparation_reference_kinds();
    let mut filler = BTreeSet::new();
    let mut features = Vec::new();
    for row in packet.welds {
        reference_field(&row.kind)?;
        let parameters = parameters(state, &row.kind, &row.parameters)
            .map_err(|error| format!("Weld '{}': {error}", row.id))?;
        let references = references(&row.kind, &parameters, &live)
            .map_err(|error| format!("Weld '{}': {error}", row.id))?;
        if row.references != references {
            return Err(format!(
                "Weld '{}' has a different reference list or kind",
                row.id
            ));
        }
        if row.kind == "WELD.CUSTOM" && !filler.insert(references[0].name.clone()) {
            return Err(format!("Duplicate custom filler '{}'", references[0].name));
        }
        features.push(json!({"id":row.id, "type":row.kind, "inputParams":parameters}));
    }
    Ok(json!({"features":features, "rollback_on_error":true}))
}

pub fn import_result(result: Value) -> Result<ImportedWelds, String> {
    let items = result["items"]
        .as_array()
        .ok_or("Missing weld batch results")?;
    if result["success"] == true && result["rolledBack"] == false {
        let imported = items
            .iter()
            .map(|item| {
                item["id"]
                    .as_str()
                    .map(str::to_owned)
                    .ok_or("Missing imported weld ID")
            })
            .collect::<Result<_, _>>()?;
        return Ok(ImportedWelds { imported });
    }
    let detail = items
        .iter()
        .find(|item| item["status"] == "failed")
        .map(|item| {
            let id = item["id"].as_str().unwrap_or("unknown ID");
            format!("weld '{id}': {}", item["error"])
        })
        .unwrap_or_else(|| "the preparation or weld result did not evaluate".into());
    Err(format!("Weld import rolled back: {detail}"))
}
