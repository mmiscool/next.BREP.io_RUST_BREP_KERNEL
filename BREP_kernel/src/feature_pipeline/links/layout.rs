//! Assembly-owned geometry is a read-only upstream source. A temporary
//! entry exists only during resolution, never in the saved parts library.
use super::*;

pub(super) const ROOT: &str = "\0assembly";

pub(super) fn split(source: &str) -> Result<(&str,&str),String> {
    let (id,name) = source.split_once(':').ok_or("Use an occurrence or @assembly followed by a colon and the entity name")?;
    if name.is_empty() || id.is_empty() { return Err("Select a source entity".into()); }
    Ok((if id == "@assembly" { "" } else { id },name))
}

fn dependency(v: &Value, excluded: &BTreeSet<String>) -> bool {
    match v {
        Value::String(s) => {
            let head = s.split(':').next().unwrap_or("");
            excluded.contains(head) || crate::ComponentNamespace::new().is_component(head)
        }
        Value::Array(values) => values.iter().any(|v| dependency(v,excluded)),
        Value::Object(fields) => fields.values().any(|v| dependency(v,excluded)),
        _ => false,
    }
}

pub(super) fn document(req: &HistoryRequest) -> Value {
    // A layout cannot read back a receiving occurrence, even indirectly
    // through an attached sketch. Never fall back to its saved projection.
    let mut excluded = BTreeSet::new();
    for f in &req.features {
        if library::is_acomp_type(&f.feature_type) || matches!(f.feature_type.as_str(),"APAT"|"PATTERN COMPONENT") {
            excluded.insert(extract_id(&f.input_params));
        }
    }
    let mut layout = Vec::new();
    for f in &req.features {
        let id = extract_id(&f.input_params);
        if excluded.contains(&id) || dependency(&f.input_params,&excluded) || dependency(&f.persistent_data,&excluded) {
            excluded.insert(id);
            continue;
        }
        layout.push(f);
    }
    let mut out = json!({"features":layout,"expressions":req.expressions,"configurator":req.configurator,"plugins":req.plugins});
    // The features keep their places in the table of what once followed them,
    // so the table and its rule go with them.
    if req.later_rule != 0 { out["laterRule"] = json!(req.later_rule); }
    if req.rim_rule != 0 { out["rimRule"] = json!(req.rim_rule); }
    if let Some(table) = &req.held_later { out["heldLater"] = table.clone(); }
    out
}

pub(super) fn add(req: &HistoryRequest, map: &mut PartsLibraryMap, occ: &mut Occurrences, requested: bool) -> Result<(),String> {
    if !requested && !map.values().any(|e| features(&e.document).iter().any(|f|
        f["type"] == "LINK" && f["inputParams"]["source"]["occurrence"] == "")) { return Ok(()); }
    if map.contains_key(ROOT) { return Err("Invalid assembly source name".into()); }
    let mut entry = PartsLibraryEntry::default();
    entry.document = document(req);
    entry.source_key = "@assembly".into();
    entry.doc_hash = library::stable_json_hash(&entry.document);
    map.insert(ROOT.into(),entry);
    occ.insert(String::new(), Occurrence { frame_layout:None, frame_index:None, part:ROOT.into(), pose:crate::pose_params_to_transform(&Value::Null)?, context:Value::Null });
    Ok(())
}

/// Only independent construction geometry is offered as an assembly source.
pub fn assembly_options(doc: &Value) -> Result<Vec<(String,String)>,String> {
    let req: HistoryRequest = crate::feature_pipeline::request_of(doc).map_err(|e| e.to_string())?;
    source_options(&document(&req))
}

/// One source for a new linked part. All links use assembly position so
/// inserting the part at the identity preserves the selected geometry.
pub struct Input<'a> {
    pub source: &'a str,
    pub selection: Selection<'a>,
}

pub(super) fn check_part_name(doc: &Value, name: &str) -> Result<(), String> {
    if name.trim().is_empty() || name != name.trim() || name.chars().any(|c| c.is_control() || "/\\:".contains(c)) {
        return Err("Choose a part name without path separators".into());
    }
    if doc["partsLibrary"].as_object().is_some_and(|entries| entries.keys().any(|key| key.eq_ignore_ascii_case(name))) {
        return Err(format!("Part '{name}' already exists"));
    }
    Ok(())
}

pub fn create_part(doc: &mut Value, context: &str, name: &str, occurrence: &str, inputs: &[Input]) -> Result<Vec<String>,String> {
    check_part_name(doc, name)?;
    if inputs.is_empty() { return Err("Select geometry for the linked part".into()); }
    if occurrence.is_empty() || occurrence.contains(':') || features(doc).iter().any(|f| extract_id(&f["inputParams"]) == occurrence) {
        return Err("Choose a unique component id".into());
    }
    let mut staged = doc.clone();
    let first = !features(doc).iter().any(|f| library::is_acomp_type(text(f,"type")));
    staged["partsLibrary"][name] = json!({"document":{"features":[],"featureCounter":0,"laterRule":crate::feature_pipeline::later_features::LATER_RULE,"rimRule":crate::feature_pipeline::rim_halves::RIM_RULE},"sourceKey":"","sourceSignature":""});
    staged["features"].as_array_mut().ok_or("Missing feature history")?.push(json!({
        "type":"ACOMP","inputParams":{"id":occurrence,"partName":name,"isFixed":first,
            "transform":{"translate":[0,0,0],"rotateEulerDeg":[0,0,0]}},"persistentData":{}
    }));
    let mut ids = Vec::new();
    for input in inputs {
        ids.push(append_selection(&mut staged,context,input.source,occurrence,ASSEMBLY,true,None,input.selection)?);
    }
    *doc = staged;
    Ok(ids)
}
