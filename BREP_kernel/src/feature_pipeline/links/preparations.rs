//! Assembly-owned groove preparations. Each manufacturing part uses ordinary
//! LINK snapshots and subtracts. The source resolver handles the welds.
use super::*;
use crate::feature_pipeline::features::{common, weld::groove};
use crate::{BrepSolid, Vec3};

const SOURCE: &str = "weldPreparation";

fn managed(feature: &Value) -> bool {
    feature["type"] == "LINK" && feature["inputParams"]["source"][SOURCE]["version"] == 1
}

pub fn is_prepared_part(document: &Value) -> bool {
    features(document).iter().any(managed)
}

fn stock_link(document: &Value) -> Option<&Value> {
    features(document)
        .iter()
        .find(|f| managed(f) && f["inputParams"]["source"][SOURCE]["cut"].is_null())
}

fn saved_state(feature: &Value) -> &Value {
    &feature["persistentData"]["linkCache"][SOURCE]
}

pub(super) fn row(feature: &Value, part: Option<&str>, owner: bool) -> Value {
    let p = &feature["inputParams"];
    let state = saved_state(feature);
    let reason = text(state, "reason");
    let status = if owner {
        state["status"].as_str().unwrap_or("OUT OF DATE")
    } else {
        "CACHED"
    };
    let warnings = if !owner {
        let mut warnings = vec!["Source unavailable · showing the cached preparation"];
        if !reason.is_empty() {
            warnings.push(reason);
        }
        warnings
    } else if !reason.is_empty() {
        vec![reason]
    } else {
        vec![]
    };
    let mut row = json!({"id":extract_id(p), "kind":"BODY","status":status, "warnings":warnings,
        "source":p["source"], "placement":p["placement"]});
    if let Some(part) = part {
        row["part"] = json!(part);
    }
    if p["source"][SOURCE]["cut"].is_null() && state["dimensions"].is_array() {
        row["preparation"] = state["dimensions"].clone();
    }
    row
}

pub fn drawing_data(document: &Value, owner_available: bool) -> Option<Value> {
    drawing_data_for(features(document), owner_available)
}

pub fn drawing_data_for(history: &[Value], owner_available: bool) -> Option<Value> {
    let stock = history
        .iter()
        .find(|f| managed(f) && f["inputParams"]["source"][SOURCE]["cut"].is_null())?;
    let state = saved_state(stock);
    let status = if !owner_available {
        "Source unavailable"
    } else if state["status"] == "UP TO DATE" {
        "Current"
    } else {
        "Stale"
    };
    Some(json!({"status":status, "reason":state["reason"], "dimensions":state["dimensions"]}))
}

fn component<'a>(
    scene: &'a SceneMap,
    member: &str,
) -> Result<&'a super::super::ComponentRecord, String> {
    let record = scene
        .owning_component(member)
        .ok_or_else(|| format!("{member}: choose a resident top-level component body"))?;
    if record.id.contains(':')
        || record.pattern.is_some()
        || record.flexible.is_some()
        || !record.solids.iter().any(|body| body == member)
        || !record.transform.is_rigid(1e-9)
    {
        return Err(format!(
            "{member}: preparation requires a rigid top-level member"
        ));
    }
    Ok(record)
}

fn at_end(request: &HistoryRequest) -> bool {
    request.stop_before_id.is_none()
        && request.stop_at_id.as_deref().is_none_or(|stop| {
            request
                .features
                .last()
                .is_some_and(|feature| extract_id(&feature.input_params) == stop)
        })
}

fn cut(
    request: &HistoryRequest,
    env: &Env,
    nominal: &SceneMap,
    member: &str,
    weld: &str,
) -> Result<groove::Cut, String> {
    let f = request
        .features
        .iter()
        .find(|f| extract_id(&f.input_params) == weld)
        .filter(|f| f.feature_type == "WELD.GROOVE" && f.input_params["suppress"] != true)
        .ok_or_else(|| format!("{weld}: groove was removed, suppressed or replaced"))?;
    let ctx = FeatureContext {
        id: weld.into(),
        feature_type: f.feature_type.clone(),
        params: &f.input_params,
        persistent: &f.persistent_data,
        env,
        scene: nominal,
        later_inputs: None,
        rejoin_references: None,
        rim_halves: false,
    };
    groove::preparation(&ctx, member).map_err(|e| format!("{weld}: {e}"))
}

fn local_dimensions(mut value: Value, inverse: Pose) -> Result<Value, String> {
    let get = |value: &Value, name: &str| {
        serde_json::from_value::<Vec3>(value[name].clone()).map_err(|e| e.to_string())
    };
    let zero = inverse.point(Vec3::new(0., 0., 0.));
    for key in ["sectionNormal", "opening", "across"] {
        value[key] = json!(inverse.point(get(&value, key)?).sub(zero));
    }
    value["sectionPoint"] = json!(inverse.point(get(&value, "sectionPoint")?));
    Ok(value)
}

struct Source {
    weld: String,
    index: usize,
    snapshot: String,
}

struct Solved {
    stock: String,
    sources: Vec<Source>,
    dimensions: Vec<Value>,
}

impl Solved {
    fn fingerprint(&self) -> String {
        format!(
            "{:016x}",
            library::stable_json_hash(&json!({
                "stock":self.stock, "dimensions":self.dimensions,
                "tools":self.sources.iter().map(|source| (&source.weld, source.index, &source.snapshot)).collect::<Vec<_>>(),
            }))
        )
    }
}

fn solve(
    request: &HistoryRequest,
    env: &Env,
    scene: &SceneMap,
    member: &str,
    welds: &[String],
) -> Result<Solved, String> {
    if welds.is_empty() {
        return Err("Select at least one groove preparation".into());
    }
    if !at_end(request) {
        return Err("Roll to the end of the assembly history to solve preparations".into());
    }
    let nominal = scene.nominal_weld_stock();
    let record = component(&nominal, member)?;
    let inverse = record.transform.rigid_inverse()?;
    let blank = crate::registered_solid_clone(
        *nominal
            .solids
            .get(member)
            .ok_or("Member body is unavailable")?,
    )?;
    let volume = crate::solid_signed_volume(&blank)?.abs();
    let tolerance = (volume * 1e-9).max(1e-8);
    let mut body = blank.clone();
    let mut previous_volume = volume;
    let mut backing = Vec::new();
    let mut solved = Solved {
        stock: crate::snapshot_solids(&[(
            "Body",
            &crate::transform_brep(&blank, inverse, false)?,
        )])?,
        sources: vec![],
        dimensions: vec![],
    };
    for weld in welds {
        let cut = cut(request, env, &nominal, member, weld)?;
        let previous = solved
            .dimensions
            .iter()
            .map(|row| text(row, "weld"))
            .collect::<Vec<_>>()
            .join(", ");
        let mut alone = (welds.len() > 1).then(|| blank.clone());
        for (index, tool) in cut.tools.into_iter().enumerate() {
            let local = crate::transform_brep(&tool, inverse, false)?;
            solved.sources.push(Source {
                weld: weld.clone(),
                index,
                snapshot: crate::snapshot_solids(&[("Body", &local)])?,
            });
            if let Some(single) = alone.take() {
                alone = Some(
                    common::subtract_solid(single, tool.clone())
                        .map_err(|e| format!("{weld}: {e}"))?,
                );
            }
            body = common::subtract_solid(body, tool).map_err(|e| {
                if previous.is_empty() {
                    format!("{weld}: preparation of {member} failed: {e}")
                } else {
                    format!("{weld}: could not combine its cutter with {previous} on {member}: {e}")
                }
            })?;
        }
        if body.shells.len() != blank.shells.len() {
            return Err(format!(
                "{weld}: combined preparation would split or remove {member}"
            ));
        }
        let remaining = crate::solid_signed_volume(&body)?.abs();
        if let Some(alone) = alone {
            let stand_alone_removal = volume - crate::solid_signed_volume(&alone)?.abs();
            if stand_alone_removal - (previous_volume - remaining) > tolerance {
                return Err(format!(
                    "{weld}: its cutter overlaps preparation from {previous} on {member}"
                ));
            }
        }
        if previous_volume - remaining <= tolerance {
            return Err(format!(
                "{weld}: no measurable material was removed from {member}"
            ));
        }
        previous_volume = remaining;
        solved
            .dimensions
            .push(local_dimensions(cut.dimensions, inverse)?);
        backing.extend(cut.backing.into_iter().map(|slab| (weld, slab)));
    }
    for (weld, slab) in backing {
        groove::check_backing(&slab, &body).map_err(|reason| {
            format!("{weld}: combined cuts on {member} remove backing: {reason}")
        })?;
    }
    Ok(solved)
}

fn with_scene<T>(
    request: &HistoryRequest,
    f: impl FnOnce(&HistoryRequest, &Env, &SceneMap) -> Result<T, String>,
) -> Result<T, String> {
    if !at_end(request) {
        return Err("Roll to the end of the assembly history to solve preparations".into());
    }
    let env = Env::build(&request.expressions, &request.configurator)?;
    super::super::assembly::with_settled_scene(|scene| f(request, &env, scene))
}

fn names_member(value: &Value, member: &str) -> bool {
    match value {
        Value::String(name) => {
            name == member
                || name
                    .strip_prefix(member)
                    .is_some_and(|tail| tail.starts_with([':', '_']))
        }
        Value::Array(values) => values.iter().any(|value| names_member(value, member)),
        Value::Object(values) => values.values().any(|value| names_member(value, member)),
        _ => false,
    }
}

/// Review includes refused rows. Selecting a subset always triggers the
/// combined cut check again before a linked definition can be created.
pub fn review(request: &HistoryRequest, member: &str) -> Result<Value, String> {
    with_scene(request, |request, env, scene| {
        let nominal = scene.nominal_weld_stock();
        let record = component(&nominal, member)?;
        let inverse = record.transform.rigid_inverse()?;
        let handle = nominal.solids.get(member).copied();
        let mut rows = Vec::new();
        for f in request
            .features
            .iter()
            .filter(|f| f.feature_type == "WELD.GROOVE")
        {
            let weld = extract_id(&f.input_params);
            match cut(request, env, &nominal, member, &weld) {
                Ok(cut) => rows.push(
                    json!({"weld":weld, "dimensions":local_dimensions(cut.dimensions, inverse)?}),
                ),
                Err(reason)
                    if names_member(&f.input_params["seam"], member)
                        || common::reference_names(f.input_params.get("seam"))
                            .iter()
                            .any(|name| {
                                nominal
                                    .resolve_face_group(name)
                                    .iter()
                                    .any(|face| Some(face.handle) == handle)
                            }) =>
                {
                    rows.push(json!({"weld":weld,"reason":reason}))
                }
                Err(_) => {}
            }
        }
        let key = library::stable_json_hash(&json!({"member":member, "part":record.part_name,
            "document":request, "rows":rows}));
        Ok(
            json!({"member":member, "part":record.part_name, "previewKey":format!("{key:016x}"),"rows":rows}),
        )
    })
}

fn cache(feature: &mut Value, solved: &Solved, fingerprint: &str) -> Result<(), String> {
    let p = &feature["inputParams"];
    let spec = &p["source"][SOURCE];
    let snapshot = if spec["cut"].is_null() {
        &solved.stock
    } else {
        let weld = text(spec, "weld");
        solved
            .sources
            .iter()
            .find(|source| source.weld == weld && spec["cut"].as_u64() == Some(source.index as u64))
            .map(|source| &source.snapshot)
            .ok_or_else(|| {
                format!("{weld}: cutter layout changed. Create a new prepared variant")
            })?
    };
    feature["persistentData"]["linkCache"] = json!({
        "snapshot":snapshot, "fingerprint":fingerprint, "sourceKey":p["source"]["document"],
        "entity":p["source"]["entity"], "kernel":library::kernel_source_stamp().unwrap_or(env!("CARGO_PKG_VERSION")),
        (SOURCE):{"status":"UP TO DATE","dimensions":solved.dimensions}
    });
    Ok(())
}

fn link(source: &Value, owner: &str, id: &str, role: &str) -> Value {
    json!({"type":"LINK","inputParams":{"id":id,"source":source,
        "context":{"document":owner,"occurrence":source["occurrence"]},
        "associative":true,"placement":ORIGIN,"freeze":false,
        "bodyRoles":{(format!("{id}:Body")):role}},"persistentData":{}})
}

pub fn create(
    doc: &mut Value,
    request: &HistoryRequest,
    owner: &str,
    name: &str,
    member: &str,
    welds: &[String],
    preview_key: &str,
) -> Result<(), String> {
    layout::check_part_name(doc, name)?;
    if review(request, member)?["previewKey"] != preview_key {
        return Err("The preparation preview changed. Review the member again".into());
    }
    let selected: BTreeSet<_> = welds.iter().collect();
    if selected.len() != welds.len() {
        return Err("Choose each groove once".into());
    }
    let welds: Vec<_> = request
        .features
        .iter()
        .map(|f| extract_id(&f.input_params))
        .filter(|id| selected.contains(id))
        .collect();
    if welds.len() != selected.len() {
        return Err("A selected groove is unavailable. Review the member again".into());
    }
    let (solved, occurrence, part) = with_scene(request, |request, env, scene| {
        let record = component(scene, member)?;
        Ok((
            solve(request, env, scene, member, &welds)?,
            record.id.clone(),
            record.part_name.clone(),
        ))
    })?;
    let entry = request
        .parts_library
        .get(&part)
        .ok_or_else(|| format!("{member}: source part '{part}' is unavailable"))?;
    let mut staged = doc.clone();
    let placement = staged["features"]
        .as_array_mut()
        .into_iter()
        .flatten()
        .find(|f| {
            library::is_acomp_type(text(f, "type")) && extract_id(&f["inputParams"]) == occurrence
        })
        .ok_or_else(|| format!("{member}: choose a member owned by this assembly"))?;
    let existing = placement["persistentData"]["linkContext"]
        .as_str()
        .unwrap_or(owner)
        .to_owned();
    placement["persistentData"]["linkContext"] = json!(existing);
    let mut source = json!({"document":entry.source_key,"occurrence":occurrence,"entity":member,
        "lineage":lineage(entry,&part), (SOURCE):{"version":1,"member":member,"part":part,"welds":welds}});
    let mut history = vec![link(&source, &existing, "LINK1", "PRODUCT")];
    for (index, tool) in solved.sources.iter().enumerate() {
        let n = 2 + index * 2;
        let id = format!("LINK{n}");
        source["entity"] = json!(format!("{}:Cutter{}", tool.weld, tool.index + 1));
        source[SOURCE]["weld"] = json!(tool.weld);
        source[SOURCE]["cut"] = json!(tool.index);
        history.push(link(&source, &existing, &id, "TOOL"));
        history.push(json!({"type":"B","inputParams":{"id":format!("B{}",n+1),"targetSolid":"LINK1:Body",
            "resultName":"targetSolid","boolean":{"operation":"SUBTRACT","targets":[format!("{id}:Body")]}}}));
    }
    let fingerprint = solved.fingerprint();
    for f in history.iter_mut().filter(|f| managed(f)) {
        cache(f, &solved, &fingerprint)?;
    }
    let mut entry = PartsLibraryEntry {
        document: json!({"featureCounter":history.len(),"features":history,"laterRule":crate::feature_pipeline::later_features::LATER_RULE,"rimRule":crate::feature_pipeline::rim_halves::RIM_RULE}),
        ..Default::default()
    };
    rebuild(&mut entry).map_err(|e| format!("{member}: linked variant did not rebuild: {e}"))?;
    entry.source_signature = format!("{:016x}", entry.doc_hash);
    staged["partsLibrary"][name] = serde_json::to_value(entry).map_err(|e| e.to_string())?;
    *doc = staged;
    Ok(())
}

fn settled(
    request: &HistoryRequest,
    env: &Env,
    scene: &SceneMap,
    map: &PartsLibraryMap,
    entry: &PartsLibraryEntry,
) -> Result<Solved, String> {
    let stock = stock_link(&entry.document).ok_or("Missing nominal stock link")?;
    let p = &stock["inputParams"];
    let s = &p["source"];
    let spec = &s[SOURCE];
    let member = text(spec, "member");
    let record = component(scene, member)?;
    let placement = request
        .features
        .iter()
        .find(|f| extract_id(&f.input_params) == record.id)
        .ok_or_else(|| format!("{member}: owning placement is unavailable"))?;
    if placement.persistent_data["linkContext"] != p["context"]["document"] {
        return Err(format!(
            "{member}: owning assembly context no longer matches"
        ));
    }
    let source = map.get(&record.part_name).ok_or_else(|| {
        format!(
            "{member}: source part '{}' is unavailable",
            record.part_name
        )
    })?;
    let keys = lineage(source, &record.part_name);
    // Saving an embedded part gives it its first source key. The stamped
    // owner placement and its library name still identify the same stock.
    let promoted = s["document"] == "" && text(spec, "part") == record.part_name;
    if !promoted
        && !s["lineage"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(Value::as_str)
            .any(|key| keys.contains(key))
    {
        return Err(format!(
            "{member}: '{}' was replaced by '{}'",
            text(spec, "part"),
            record.part_name
        ));
    }
    let welds: Vec<String> =
        serde_json::from_value(spec["welds"].clone()).map_err(|e| e.to_string())?;
    solve(request, env, scene, member, &welds)
}

fn apply_state(entry: &mut PartsLibraryEntry, status: &str, reason: Option<String>) {
    for f in entry.document["features"]
        .as_array_mut()
        .into_iter()
        .flatten()
        .filter(|f| managed(f))
    {
        let Some(persistent) = f["persistentData"].as_object_mut() else {
            continue;
        };
        persistent.remove("updateRequested");
        let Some(state) = persistent
            .get_mut("linkCache")
            .and_then(|cache| cache.get_mut(SOURCE))
            .and_then(Value::as_object_mut)
        else {
            continue;
        };
        state.insert("status".into(), json!(status));
        state.insert("reason".into(), json!(reason));
    }
}

fn refresh_entry(
    request: &HistoryRequest,
    env: &Env,
    scene: &SceneMap,
    map: &PartsLibraryMap,
    entry: &PartsLibraryEntry,
) -> PartsLibraryEntry {
    let mut next = entry.clone();
    let Some(stock) = stock_link(&entry.document) else {
        return next;
    };
    let links = features(&entry.document).iter().filter(|f| managed(f));
    let force = links
        .clone()
        .any(|f| f["persistentData"]["updateRequested"] == true);
    let result = settled(request, env, scene, map, entry).and_then(|solved| {
        let fingerprint = solved.fingerprint();
        let old = stock["persistentData"]["linkCache"]["fingerprint"].as_str();
        if old == Some(fingerprint.as_str()) { return Ok(("UP TO DATE", None)); }
        if request.delay_link_update && !force {
            return Ok(("OUT OF DATE", Some(format!("{}: stock or groove geometry changed. Update the prepared links", text(&stock["inputParams"]["source"][SOURCE], "member")))));
        }
        if links.count() != solved.sources.len() + 1 {
            return Err("The selected grooves now produce a different cutter layout. Create a new prepared variant".into());
        }
        for f in next.document["features"].as_array_mut().into_iter().flatten().filter(|f| managed(f)) {
            cache(f, &solved, &fingerprint)?;
        }
        rebuild(&mut next).map_err(|e| format!("Prepared part cannot be rebuilt: {e}"))?;
        Ok(("UP TO DATE", None))
    });
    match result {
        Ok((status, reason)) => apply_state(&mut next, status, reason),
        Err(reason) => {
            next = entry.clone();
            apply_state(&mut next, "BROKEN", Some(reason));
        }
    }
    next
}

/// Runs after stock links, assembly mates and in-context welds settle. The
/// manufacturing definitions are unplaced in their owner, so their updates
/// cannot feed back into the assembly or require another history pass.
pub(in crate::feature_pipeline) fn settle(request: &HistoryRequest, env: &Env, scene: &SceneMap) {
    if !at_end(request)
        || request
            .weldment
            .as_ref()
            .is_some_and(|state| state.view != super::super::weldment::View::AsMachined)
    {
        return;
    }
    let Some(map) = library::preparation_library() else {
        return;
    };
    let placed: BTreeSet<_> = request
        .features
        .iter()
        .filter(|f| library::is_acomp_type(&f.feature_type))
        .filter_map(|f| f.input_params["partName"].as_str())
        .collect();
    let mut changes = PartsLibraryMap::new();
    for (name, entry) in map.iter().filter(|(name, entry)| {
        !placed.contains(name.as_str()) && is_prepared_part(&entry.document)
    }) {
        let mut next = refresh_entry(request, env, scene, &map, entry);
        if next.document == entry.document {
            continue;
        }
        next.doc_hash = library::stable_json_hash(&next.document);
        next.source_signature = format!("{:016x}", next.doc_hash);
        next.save_rows();
        changes.insert(name.clone(), next);
    }
    if !changes.is_empty() {
        library::commit_links(changes);
    }
}

pub(super) fn request_update(doc: &mut Value, id: Option<&str>) -> bool {
    let belongs = id.is_none_or(|id| {
        features(doc)
            .iter()
            .any(|f| managed(f) && extract_id(&f["inputParams"]) == id)
    });
    if !belongs {
        return false;
    }
    if let Some(stock) = doc["features"]
        .as_array_mut()
        .into_iter()
        .flatten()
        .find(|f| managed(f) && f["inputParams"]["source"][SOURCE]["cut"].is_null())
    {
        stock["persistentData"]["updateRequested"] = json!(true);
        return true;
    }
    false
}

pub(super) fn is_managed(feature: &Value) -> bool {
    managed(feature)
}

