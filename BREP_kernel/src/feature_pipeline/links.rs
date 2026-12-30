//! Inter-part body links. Only the assembly resolver reads another document.
//! LINK itself is a pure snapshot feature, including during isolated rebuilds.
use super::{extract_id, features::assembly_component::instance_pose, parts_library as library,
    Env, FeatureContext, FeatureResult, HistoryRequest, PartsLibraryEntry, PartsLibraryMap, SceneMap};
use crate::AffineTransform as Pose;
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};

mod geometry;
mod layout;
pub mod members;
pub mod preparations;
pub use layout::{assembly_options, create_part, Input};

fn kind(p: &Value) -> &str { p["kind"].as_str().unwrap_or("BODY") }

/// An occurrence-local entity with optional history cutoff and joined curve
/// segments. Additional segments are local to the same occurrence.
#[derive(Clone, Copy)]
pub struct Selection<'a> {
    pub kind: &'a str,
    pub at_feature: Option<&'a str>,
    pub join: &'a [String],
}
impl Default for Selection<'_> {
    fn default() -> Self { Self { kind:"BODY", at_feature:None, join:&[] } }
}

pub const ASSEMBLY: &str = "IN ASSEMBLY POSITION";
pub const ORIGIN: &str = "AT SOURCE ORIGIN";

fn features(doc: &Value) -> &[Value] {
    doc["features"].as_array().map(Vec::as_slice).unwrap_or_default()
}

pub fn has_links(doc: &Value) -> bool {
    features(doc).iter().any(|f| f["type"] == "LINK")
}

/// A role is keyed by the persistent body name, so a multi-body producer
/// can designate just one tool. LINK outputs are tools even in older files.
pub fn tools(doc: &Value) -> BTreeSet<String> {
    tool_names(features(doc))
}

pub fn tool_names(history: &[Value]) -> BTreeSet<String> {
    let mut names = BTreeSet::new();
    for f in history {
        let p = &f["inputParams"];
        if f["type"] == "LINK" && matches!(kind(p), "BODY" | "FACE") {
            names.insert(format!("{}:Body", extract_id(p)));
        }
        for members in p["referenceSets"].as_object().into_iter().flat_map(|sets| sets.values()) {
            if let Some(members) = members.as_object() { names.extend(members.keys().cloned()); }
        }
        if let Some(roles) = p["bodyRoles"].as_object() {
            for (name, role) in roles {
                if role == "TOOL" { names.insert(name.clone()); }
                else if role == "PRODUCT" { names.remove(name); }
            }
        }
    }
    names
}

/// Reference sets are additive to the product. Membership belongs to the
/// producing feature, while visibility belongs to each placed occurrence.
pub fn reference_sets(doc: &Value) -> BTreeMap<String, BTreeMap<String, String>> {
    let mut sets = BTreeMap::<String, BTreeMap<String, String>>::new();
    for f in features(doc) {
        for (set, members) in f["inputParams"]["referenceSets"].as_object().into_iter().flatten() {
            for (body, action) in members.as_object().into_iter().flatten() {
                sets.entry(set.clone()).or_default().insert(body.clone(), action.as_str().unwrap_or("").into());
            }
        }
    }
    sets
}

pub(super) fn hidden_tools(doc: &Value, visible: Option<&Value>) -> BTreeSet<String> {
    let mut hidden = tools(doc);
    if !library::in_isolated_run() && !hidden.is_empty() {
        if let Some(visible) = visible.and_then(Value::as_array) {
            for (set, members) in reference_sets(doc) {
                if visible.iter().any(|v| v == &set) {
                    for name in members.keys() { hidden.remove(name); }
                }
            }
        }
    }
    hidden
}

fn fixed_status(p: &Value) -> Option<&'static str> {
    if p["associative"] == false { Some("COPY") }
    else if p["freeze"] == true { Some("FROZEN") }
    else { None }
}

pub(super) fn execute(ctx: &FeatureContext) -> FeatureResult {
    let cache = &ctx.persistent["linkCache"];
    if !matches!(kind(ctx.params), "BODY" | "FACE") {
        let mut result = FeatureResult::empty(&ctx.id, "LINK");
        if let Err(e) = geometry::restore(&mut result, text(cache,"snapshot")) { return ctx.fail(e); }
        result.notes.push(fixed_status(ctx.params).unwrap_or("CACHED").into());
        return result;
    }
    let mut snapshot = match crate::restore_solids(cache["snapshot"].as_str().unwrap_or("")) {
        Ok(s) if s.solids.len() == 1 => s,
        _ => return ctx.fail("LINK needs a readable single-body cache"),
    };
    let mut body = snapshot.solids.remove(0).solid;
    if kind(ctx.params) == "FACE" {
        for face in body.shells.iter_mut().flat_map(|shell| &mut shell.faces) {
            face.name = Some("Face".into());
        }
    }
    let mut result = FeatureResult::empty(&ctx.id, "LINK");
    result.added.push(super::component::register_context_member(body, &format!("{}:Body", ctx.id)));
    result.notes.push(fixed_status(ctx.params).unwrap_or("CACHED").into());
    result
}

struct Occurrence {
    frame_layout: Option<String>,
    frame_index: Option<u64>,
    part: String,
    context: Value,
    pose: Pose,
}
type Occurrences = BTreeMap<String, Occurrence>;

fn occurrences(request: &HistoryRequest, env: &Env, scene: Option<&SceneMap>, map: &PartsLibraryMap) -> Result<Occurrences, String> {
    let mut out = Occurrences::new();
    for f in &request.features {
        if !library::is_acomp_type(&f.feature_type) || f.input_params["suppress"] == true { continue; }
        let id = extract_id(&f.input_params);
        let Some(part) = f.input_params["partName"].as_str() else { continue };
        let Some(entry) = map.get(part) else { continue };
        let mut pose = match scene {
            Some(scene) => match scene.components.get(&id) {
                Some(record) => record.transform,
                None => continue,
            },
            None => instance_pose(env, f.input_params.get("transform"))?,
        };
        if let Some(mount) = super::part_mount::part_mount(&entry.document)? {
            pose = pose.compose(&mount)?;
        }
        out.insert(id, Occurrence { frame_layout: f.input_params["frameLayout"].as_str().map(str::to_owned),
            frame_index: f.input_params["frameIndex"].as_u64(), part: part.into(), pose,
            context: f.persistent_data["linkContext"].clone() });
    }
    Ok(out)
}

fn lineage(entry: &PartsLibraryEntry, name: &str) -> BTreeSet<String> {
    let mut keys = BTreeSet::new();
    if entry.source_key.is_empty() {
        keys.insert(format!("embedded:{name}"));
    } else {
        keys.insert(entry.source_key.clone());
    }
    for key in entry.document["derivedFrom"].as_array().into_iter().flatten().filter_map(Value::as_str) {
        if !key.is_empty() { keys.insert(key.into()); }
    }
    if let Some(family) = entry.document["familySource"]["family"].as_str().filter(|s| !s.is_empty()) {
        keys.insert(format!("family:{family}"));
    }
    keys
}

fn text<'a>(v: &'a Value, key: &str) -> &'a str { v[key].as_str().unwrap_or("") }

fn endpoints<'a>(p: &Value, name: &str, occ: &'a Occurrences, map: &PartsLibraryMap)
    -> Result<(&'a Occurrence, &'a Occurrence), &'static str>
{
    let context = &p["context"];
    let target = occ.get(text(context, "occurrence")).ok_or("CACHED")?;
    if target.part != name || target.context != context["document"] { return Err("CACHED"); }
    let source = &p["source"];
    let from = occ.get(text(source, "occurrence")).ok_or("CACHED")?;
    if let Some(cope) = source.get("frameCope") {
        // FRAME regrouping may split a repeated source into another library
        // part. The owned layout and occurrence index still identify it.
        let layout = cope["layout"].as_str().ok_or("BROKEN")?;
        if from.frame_layout.as_deref() == Some(layout) && target.frame_layout == from.frame_layout
            && from.frame_index.is_some() && from.frame_index == cope["index"].as_u64()
            && features(&map[&from.part].document).iter().any(|feature| {
                feature["type"] == "LINK" && text(&feature["inputParams"]["source"], "entity")
                    .split_once(':').is_some_and(|(owner,entity)| owner == layout && entity.starts_with('M'))
            })
        {
            return Ok((from, target));
        }
        return Err("BROKEN");
    }
    let keys = lineage(&map[&from.part], &from.part);
    if !source["lineage"].as_array().into_iter().flatten().filter_map(Value::as_str).any(|key| keys.contains(key)) {
        return Err("BROKEN");
    }
    Ok((from, target))
}

fn order(occ: &Occurrences, map: &PartsLibraryMap) -> Result<Vec<String>, String> {
    fn visit(name: &str, occ: &Occurrences, map: &PartsLibraryMap, stack: &mut Vec<String>, done: &mut Vec<String>) -> Result<(), String> {
        if name == layout::ROOT || done.iter().any(|s| s == name) { return Ok(()); }
        if let Some(i) = stack.iter().position(|s| s == name) {
            return Err(format!("LINK cycle: {} -> {name}", stack[i..].join(" -> ")));
        }
        stack.push(name.into());
        for f in features(&map[name].document).iter().filter(|f| f["type"] == "LINK") {
            if preparations::is_managed(f) { continue; }
            let p = &f["inputParams"];
            if fixed_status(p).is_some() { continue; }
            if let Ok((source, _)) = endpoints(p, name, occ, map) {
                visit(&source.part, occ, map, stack, done)?;
            }
        }
        stack.pop();
        done.push(name.into());
        Ok(())
    }
    let mut done = Vec::new();
    for name in map.keys().filter(|name| has_links(&map[*name].document)) {
        visit(name, occ, map, &mut Vec::new(), &mut done)?;
    }
    Ok(done)
}

fn rebuild(entry: &mut PartsLibraryEntry) -> Result<(), String> {
    let built = library::rebuild_part(&entry.document)?;
    entry.doc_hash = library::stable_json_hash(&entry.document);
    entry.snapshot = built.snapshot;
    entry.snapshot_producer = library::kernel_source_stamp().unwrap_or_default().into();
    entry.ports = built.ports;
    entry.nested_constraints = Some(built.nested_constraints);
    entry.nested_poses = built.nested_poses;
    entry.dirty = false;
    entry.save_rebuilt_rows(built.snapshot_warnings);
    Ok(())
}

fn differs(a: &[f64; 16], b: &Value) -> bool {
    a.iter().enumerate().any(|(i, x)| b[i].as_f64().is_none_or(|y| (x-y).abs() > 1e-10))
}

fn resolve(f: &mut Value, name: &str, occ: &Occurrences, map: &PartsLibraryMap,
           update: bool) -> Result<(&'static str, bool, Vec<String>), String> {
    let p = &f["inputParams"];
    let old = &f["persistentData"]["linkCache"];
    let existing = old["snapshot"].is_string();
    let fixed = fixed_status(p);
    if existing && fixed.is_some() { return Ok((fixed.unwrap(), false, vec![])); }
    let (from, to) = match endpoints(p, name, occ, map) {
        Ok(pair) => pair,
        Err(_) if p["source"]["frameCope"].is_object() => {
            let source = &p["source"];
            return Err(format!("{name}: cope neighbour '{}' ({}) is unavailable in this layout",
                text(&source["frameCope"], "line"), text(source, "occurrence")));
        }
        Err(status) if existing => return Ok((status, false, vec![])),
        Err(_) => return Err(format!("{name}: LINK source unavailable and no cached body")),
    };
    let entry = &map[&from.part];
    let source = &p["source"];
    let entity = text(source, "entity");
    let mut warnings = Vec::new();
    let transform = if p["placement"] == ORIGIN {
        crate::pose_params_to_transform(&Value::Null)?
    } else {
        for (id, other) in occ {
            if to.frame_layout.is_some() && to.frame_layout == other.frame_layout { continue; }
            if other.part == name && other.pose.elements.iter().zip(to.pose.elements).any(|(a,b)| (a-b).abs() > 1e-10) {
                warnings.push(format!("{id} does not match the link's position"));
            }
        }
        to.pose.rigid_inverse()?.compose(&from.pose)?
    };
    let mut prefix;
    let mut stop = None;
    let document = if let Some(id) = p["atFeature"].as_str() {
        let Some(index) = features(&entry.document).iter().position(|f| extract_id(&f["inputParams"]) == id) else {
            if existing { return Ok(("BROKEN",false,warnings)); }
            return Err(format!("Missing source feature '{id}'"));
        };
        stop = Some(index+1);
        prefix = entry.document.clone();
        prefix["features"].as_array_mut().unwrap().truncate(index+1);
        &prefix
    } else { &entry.document };
    let direct = from.part != layout::ROOT && kind(p) == "BODY" && p["atFeature"].is_null();
    let print = |hash: u64| if direct { format!("{hash:016x}") } else {
        format!("{hash:016x}:{:016x}",library::stable_json_hash(&json!([kind(p),p["atFeature"],p["joinCurves"]])))
    };
    let fingerprint = print(if stop.is_none() { entry.doc_hash } else { library::stable_json_hash(document) });
    // A link made before opening wrote down what followed its source's features is still of that source.
    let made_before = || {
        let std::borrow::Cow::Owned(mut document) = super::hold_later::before_held(&entry.document) else { return false };
        if let (Some(stop), Some(features)) = (stop, document["features"].as_array_mut()) { features.truncate(stop); }
        old["fingerprint"] == print(library::stable_json_hash(&document))
    };
    if existing && (old["fingerprint"] == fingerprint || made_before()) && old["sourceKey"] == entry.source_key
        && old["entity"] == entity && !differs(&transform.elements, &old["transform"]) {
        return Ok(("UP TO DATE", false, warnings));
    }
    let payload = if direct {
        let snapshot = crate::restore_solids(&entry.snapshot)?;
        let Some(body) = snapshot.solids.into_iter().find(|s| s.name == entity) else {
            if source["frameCope"].is_object() {
                return Err(format!("{name}: cope neighbour '{}' ({}) has no solved body",
                    text(&source["frameCope"], "line"), text(source, "occurrence")));
            }
            if existing { return Ok(("BROKEN", false, warnings)); }
            return Err(format!("{} has no body '{entity}'", from.part));
        };
        if !update { return Ok(("OUT OF DATE", false, warnings)); }
        let placed = crate::transform_brep(&body.solid, transform, false)?;
        crate::snapshot_solids(&[("Body", &placed)])?
    } else {
        let payload = match geometry::capture(document,p,transform) {
            Ok(value) => value,
            Err(message) if existing => { warnings.push(message); return Ok(("BROKEN",false,warnings)); }
            Err(message) => return Err(message),
        };
        if !update { return Ok(("OUT OF DATE",false,warnings)); }
        payload
    };
    let cache = json!({
        "snapshot":payload, "transform":transform.elements, "fingerprint":fingerprint,
        "entity":entity, "sourceKey":entry.source_key, "revision":entry.source_key.split_once("/rev/").map(|(_,rev)| rev),
        "sourcePose":from.pose.elements, "targetPose":to.pose.elements,
        "resolvedAt":web_time::UNIX_EPOCH.elapsed().unwrap_or_default().as_millis(),
        "kernel":library::kernel_source_stamp().unwrap_or(env!("CARGO_PKG_VERSION"))
    });
    f["persistentData"]["linkCache"] = cache;
    Ok((fixed.unwrap_or("UP TO DATE"), true, warnings))
}

#[derive(Default)]
pub(super) struct Report {
    pub rows: Vec<Value>,
    pub changed: BTreeSet<String>,
}

#[derive(Clone, Copy, PartialEq)]
enum Policy<'a> {
    Inspect,
    Delayed,
    All,
    One(&'a str, &'a str),
}

fn automatic(delayed: bool) -> Policy<'static> {
    if delayed { Policy::Delayed } else { Policy::All }
}

fn evaluate(occ: &Occurrences, map: &mut PartsLibraryMap, policy: Policy<'_>) -> Result<Report, String> {
    let mut report = Report::default();
    for name in order(occ, map)? {
        let mut doc = map[&name].document.clone();
        let mut changed = false;
        for f in doc["features"].as_array_mut().into_iter().flatten().filter(|f| f["type"] == "LINK") {
            if preparations::is_managed(f) {
                let owned = !occ.values().any(|occurrence| occurrence.part == name);
                report.rows.push(preparations::row(f, Some(&name), owned));
                continue;
            }
            let id = extract_id(&f["inputParams"]);
            // New links always need their initial cache, even in a delayed assembly.
            let update = policy == Policy::All || policy == Policy::One(&name, &id)
                || (policy != Policy::Inspect && !f["persistentData"]["linkCache"]["snapshot"].is_string());
            let (status, refreshed, warnings) = resolve(f, &name, occ, map, update)?;
            changed |= refreshed;
            let p = &f["inputParams"];
            report.rows.push(json!({"id":extract_id(p), "part":name, "kind":kind(p), "status":status,
                "target":p["context"]["occurrence"],"source":p["source"], "placement":p["placement"], "warnings":warnings}));
        }
        let entry = map.get_mut(&name).unwrap();
        if policy != Policy::Inspect && (changed || entry.dirty || entry.snapshot.is_empty() || library::snapshot_is_stale(entry)) {
            entry.document = doc;
            rebuild(entry).map_err(|e| format!("LINK {name}: {e}"))?;
            if changed { entry.source_signature = format!("{:016x}", entry.doc_hash); }
            report.changed.insert(name);
        }
    }
    Ok(report)
}

pub(super) fn refresh(req: &HistoryRequest, env: &Env, scene: Option<&SceneMap>) -> Result<Option<Report>, String> {
    let Some(mut map) = library::linked_library() else { return Ok(None) };
    let mut occ = occurrences(req, env, scene, &map)?;
    layout::add(req,&mut map,&mut occ,false)?;
    let report = evaluate(&occ, &mut map, automatic(req.delay_link_update))?;
    if !report.changed.is_empty() {
        map.retain(|name, _| report.changed.contains(name));
        library::commit_links(map);
    }
    Ok(Some(report))
}

fn parse(doc: &Value) -> Result<(Occurrences, PartsLibraryMap), String> {
    parse_for(doc,false)
}

fn parse_for(doc: &Value, root: bool) -> Result<(Occurrences, PartsLibraryMap), String> {
    let mut req: HistoryRequest = super::request_of(doc).map_err(|e| e.to_string())?;
    let env = Env::build(&req.expressions, &req.configurator).unwrap_or_else(Env::poisoned);
    let mut map = std::mem::take(&mut req.parts_library);
    let mut occ = occurrences(&req, &env, None, &map)?;
    layout::add(&req,&mut map,&mut occ,root)?;
    Ok((occ, map))
}

pub fn list(doc: &Value) -> Result<Vec<Value>, String> {
    list_in_context(doc, false)
}

pub fn list_in_context(doc: &Value, preparation_owner_available: bool) -> Result<Vec<Value>, String> {
    let (occ, mut map) = parse(doc)?;
    for entry in map.values_mut() { entry.doc_hash = library::stable_json_hash(&entry.document); }
    let mut rows = evaluate(&occ, &mut map, Policy::Inspect)?.rows;
    for f in features(doc).iter().filter(|f| f["type"] == "LINK") {
        if preparations::is_managed(f) {
            rows.push(preparations::row(f, None, preparation_owner_available));
            continue;
        }
        let p = &f["inputParams"];
        rows.push(json!({"id":extract_id(p), "kind":kind(p), "source":p["source"],
            "placement":p["placement"], "status":fixed_status(p).unwrap_or("CACHED")}));
    }
    Ok(rows)
}

/// Stage an edit on a document copy. The caller commits it as one undo step.
/// An optional ordinary B feature consumes the tool immediately.
pub fn append(doc: &mut Value, context: &str, source: &str, target: &str, placement: &str,
              associative: bool, subtract: Option<&str>) -> Result<String, String> {
    append_selection(doc, context, source, target, placement, associative, subtract, Selection::default())
}

#[allow(clippy::too_many_arguments)]
pub fn append_selection(doc: &mut Value, context: &str, source: &str, target: &str, placement: &str,
              associative: bool, subtract: Option<&str>, selection: Selection) -> Result<String, String> {
    if selection.kind != "BODY" && subtract.is_some() { return Err("Subtract requires a body link".into()); }
    if selection.kind != "CURVE" && !selection.join.is_empty() { return Err("Join requires a curve link".into()); }
    if !matches!(placement, ASSEMBLY | ORIGIN) { return Err("Unknown link placement".into()); }
    let (id, entity) = layout::split(source)?;
    let (occ, map) = parse_for(doc,id.is_empty())?;
    append_group(doc, context, id, target, placement, associative, subtract, &[(entity, "SUBTRACT")], selection, occ, map)
        .map(|ids| ids[0].clone())
}

/// One transaction for the whole mounting interface. Build additions first
/// so a through-cut can also remove material from a newly added boss.
pub fn cutout(doc: &mut Value, context: &str, id: &str, target: &str, body: &str) -> Result<Vec<String>, String> {
    let (occ, map) = parse(doc)?;
    let part = &occ.get(id).ok_or("Select a top-level source component")?.part;
    let sets = reference_sets(&map[part].document);
    let members = sets.get("CUT OUT").filter(|m| !m.is_empty()).ok_or("Source has no CUT OUT bodies")?;
    let mut actions = Vec::new();
    for (name, action) in members {
        if !matches!(action.as_str(), "UNION" | "SUBTRACT") {
            return Err(format!("CUT OUT body '{name}' needs UNION or SUBTRACT"));
        }
        actions.push((name.as_str(), action.as_str()));
    }
    actions.sort_by_key(|(_, op)| *op != "UNION");
    append_group(doc, context, id, target, ASSEMBLY, true, Some(body), &actions, Selection::default(), occ, map)
}

#[allow(clippy::too_many_arguments)]
fn append_group(doc: &mut Value, context: &str, id: &str, target: &str, placement: &str,
                associative: bool, subtract: Option<&str>, actions: &[(&str, &str)],
                selection: Selection, mut occ: Occurrences, mut map: PartsLibraryMap) -> Result<Vec<String>, String> {
    let from = occ.get(id).ok_or("Unknown source component")?.part.clone();
    if target.is_empty() { return Err("Select a top-level target occurrence".into()); }
    let name = occ.get(target).ok_or("Unknown target component")?.part.clone();
    if from == name { return Err(format!("LINK cycle: {name} -> {name}")); }
    let context = occ.values().find_map(|o| o.context.as_str()).unwrap_or(context).to_owned();
    occ.get_mut(target).unwrap().context = json!(context);
    for entry in map.values_mut() { entry.doc_hash = library::stable_json_hash(&entry.document); }
    let entry = &map[&from];
    let namespace = crate::component_namespace(&entry.document);
    if actions.iter().map(|(name,_)| *name).chain(selection.join.iter().map(String::as_str)).any(|entity| entity.split_once(':').is_some_and(|(prefix,_)| namespace.is_component(prefix))) {
        return Err("LINK needs a top-level body. Nested occurrences are unsupported".into());
    }
    let mut source = json!({"document":entry.source_key,"occurrence":id,
        "revision":entry.source_key.split_once("/rev/").map(|(_,r)| r), "lineage":lineage(entry,&from)});
    let receiver = map.get_mut(&name).unwrap();
    let body = subtract.map(|b| b.strip_prefix(&format!("{target}:")).unwrap_or(b));
    if let Some(body) = body {
        if tools(&receiver.document).contains(body) || !crate::restore_solids(&receiver.snapshot)?.solids.iter().any(|s| s.name == body) {
            return Err(format!("Select a product body in {target}"));
        }
        if body.split_once(':').is_some_and(|(prefix,_)| crate::component_namespace(&receiver.document).is_component(prefix)) {
            return Err("Cutout needs a top-level target body".into());
        }
    }
    let mut counter = receiver.document["featureCounter"].as_u64().unwrap_or_default();
    let history = receiver.document["features"].as_array_mut().ok_or("Target has no history")?;
    for f in history.iter() {
        let id = extract_id(&f["inputParams"]);
        let suffix = id.trim_start_matches(|c: char| !c.is_ascii_digit());
        counter = counter.max(suffix.parse().unwrap_or_default());
    }
    let mut ids = Vec::new();
    for &(entity, operation) in actions {
        source["entity"] = json!(entity);
        counter = counter.checked_add(1).ok_or("Feature id overflow")?;
        let link = format!("LINK{counter}");
        history.push(json!({"type":"LINK","inputParams":{"id":link,"source":source,"context":{"document":context,"occurrence":target},
            "associative":associative,"placement":placement,"freeze":false},"persistentData":{}}));
        let params = &mut history.last_mut().unwrap()["inputParams"];
        if selection.kind != "BODY" { params["kind"] = json!(selection.kind); }
        if let Some(stop) = selection.at_feature { params["atFeature"] = json!(stop); }
        if !selection.join.is_empty() { params["joinCurves"] = json!(selection.join); }
        if let Some(body) = body {
            counter = counter.checked_add(1).ok_or("Feature id overflow")?;
            history.push(json!({"type":"B","inputParams":{"id":format!("B{counter}"),"targetSolid":body,
                "resultName":"targetSolid","boolean":{"operation":operation,"targets":[format!("{link}:Body")]}}}));
        }
        ids.push(link);
    }
    receiver.document["featureCounter"] = json!(counter);
    receiver.dirty = true;
    evaluate(&occ, &mut map, automatic(doc["delayLinkUpdate"] == true))?;
    let target_feature = doc["features"].as_array_mut().unwrap().iter_mut()
        .find(|f| extract_id(&f["inputParams"]) == target).unwrap();
    target_feature["persistentData"]["linkContext"] = json!(context);
    doc["partsLibrary"][&name] = serde_json::to_value(&map[&name]).map_err(|e| e.to_string())?;
    Ok(ids)
}

/// Manager edits preserve feature and output names so downstream references survive.
#[derive(Clone, Copy, PartialEq)]
pub enum Action<'a> {
    UpdateAll,
    Update,
    Freeze,
    Resume,
    Break,
    Replace(&'a str),
}

fn change(params: &mut Value, action: Action) -> Result<(), String> {
    if params["source"]["frameCope"].is_object() && action != Action::Update {
        return Err("A compound cope cutter must follow its named neighbour in the frame layout".into());
    }
    if params["associative"] == false { return Err("A copy has no live link".into()); }
    match action {
        Action::Freeze => params["freeze"] = json!(true),
        Action::Resume => params["freeze"] = json!(false),
        Action::Break => {
            params["associative"] = json!(false);
            params["freeze"] = json!(false);
        }
        Action::Update if params["freeze"] == true => return Err("Resume a frozen link before updating it".into()),
        _ => {}
    }
    Ok(())
}

fn feature<'a>(doc: &'a mut Value, id: &str) -> Result<&'a mut Value, String> {
    doc["features"].as_array_mut().into_iter().flatten()
        .find(|f| f["type"] == "LINK" && extract_id(&f["inputParams"]) == id)
        .ok_or_else(|| format!("No link named '{id}'"))
}

/// Stage the complete edit before publishing any refreshed definition. A part
/// name scopes the id, since independent parts can both contain e.g. LINK1.
pub fn manage(doc: &mut Value, part: &str, id: &str, action: Action) -> Result<Vec<String>, String> {
    if part.is_empty() && action != Action::UpdateAll {
        if !matches!(action, Action::Break | Action::Freeze | Action::Resume) {
            return Err("Open the context assembly to resolve the source".into());
        }
        let f = feature(doc, id)?;
        if preparations::is_managed(f) { return Err("Manage preparation sources in their owning assembly".into()); }
        change(&mut f["inputParams"], action)?;
        return Ok(Vec::new());
    }
    let (occ, mut map) = parse_for(doc,matches!(action,Action::Replace(s) if s.starts_with("@assembly:")))?;
    for entry in map.values_mut() { entry.doc_hash = library::stable_json_hash(&entry.document); }
    let mut edited = BTreeSet::new();
    if action == Action::UpdateAll {
        for (name, entry) in &mut map {
            if !occ.values().any(|occurrence| occurrence.part == *name) && preparations::request_update(&mut entry.document, None) {
                entry.dirty = true;
                edited.insert(name.clone());
            }
        }
    }
    if action != Action::UpdateAll {
        let mut receiver = map.get(part).ok_or("Unknown receiving part")?.document.clone();
        let f = feature(&mut receiver, id)?;
        if preparations::is_managed(f) {
            if action != Action::Update || occ.values().any(|occurrence| occurrence.part == part) {
                return Err("Update preparation sources together from their owning assembly".into());
            }
            preparations::request_update(&mut receiver, Some(id));
            let entry = map.get_mut(part).unwrap();
            entry.document = receiver;
            entry.dirty = true;
            edited.insert(part.to_owned());
        } else {
            let p = &mut f["inputParams"];
            change(p, action)?;
            if let Action::Replace(selection) = action {
                let (source, entity) = layout::split(selection)?;
                let from = occ.get(source).ok_or("Select a top-level source")?;
                let entry = &map[&from.part];
                if entity.split_once(':').is_some_and(|(prefix,_)| crate::component_namespace(&entry.document).is_component(prefix)) {
                    return Err("Nested occurrences are unsupported".into());
                }
                p["source"] = json!({"document":entry.source_key, "entity":entity, "occurrence":source,
                    "revision":entry.source_key.split_once("/rev/").map(|(_,r)| r), "lineage":lineage(entry,&from.part)});
                p["freeze"] = json!(false);
                // Never silently replace a broken source with another broken one.
                f["persistentData"]["linkCache"] = Value::Null;
            }
            if action != Action::Update {
                let entry = map.get_mut(part).unwrap();
                entry.document = receiver;
                entry.dirty = true;
                edited.insert(part.to_owned());
            }
        }
    }
    let policy = if action == Action::UpdateAll || doc["delayLinkUpdate"] != true {
        Policy::All
    } else if matches!(action, Action::Resume | Action::Replace(_) | Action::Update) {
        Policy::One(part, id)
    } else { Policy::Delayed };
    let report = evaluate(&occ, &mut map, policy)?;
    let mut staged = Vec::new();
    for name in report.changed {
        let entry = map.get_mut(&name).unwrap();
        if edited.contains(&name) { entry.source_signature = format!("{:016x}", entry.doc_hash); }
        if doc["partsLibrary"][&name]["document"] != entry.document {
            staged.push((name, serde_json::to_value(entry).map_err(|e| e.to_string())?));
        }
    }
    let mut parts = Vec::new();
    for (name, value) in staged {
        doc["partsLibrary"][&name] = value;
        parts.push(name);
    }
    Ok(parts)
}

/// The source part's names, including sketches and datums absent from the
/// assembly display snapshot. Load on demand, never from the render loop.
pub fn source_options(document: &Value) -> Result<Vec<(String,String)>,String> {
    library::inspect_part(document, |scene| {
        let mut names = BTreeSet::new();
        let mut add = |kind: &str,key: &String| { names.insert((kind.to_owned(),key.clone())); };
        for key in scene.solids.keys() { add("BODY",key); }
        for key in scene.faces.keys() { add("FACE",key); }
        for key in scene.paths.keys().chain(scene.edges.keys()) { add("CURVE",key); }
        for key in scene.frames.keys().chain(scene.axes.keys()) { add("DATUM",key); }
        for key in scene.points.keys() { add("POINT",key); }
        for f in features(document) {
            if matches!(f["type"].as_str(),Some("S"|"SKETCH"|"S3D"|"SKETCH3D")) {
                add("SKETCH",&extract_id(&f["inputParams"]));
            }
        }
        Ok(names.into_iter().collect())
    })
}
