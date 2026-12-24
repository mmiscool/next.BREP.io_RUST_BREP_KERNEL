//! Assembly geometry linking and named auxiliary geometry. UI and automation
//! stage exactly the same library edit and use the owned-document Save path.
use crate::document::Documents;
use crate::ui_kit::{self, Button};
use crate::form_view::{form_view, FormViewSpec};
use crate::ui_kit::chrome_parts::FitScreen;
use brep_render::brep_kernel::feature_pipeline::links;
use brep_render::engine_state::{EngineState, SelectionFilter};
use brep_render::style::{FieldKind, FormField};
use eframe::egui;
use serde_json::{json, Value};

fn writable(engine: &EngineState) -> Result<(), String> {
    if let Some(reason) = engine.history.locked() { return Err(reason.into()); }
    if engine.run_pending() { return Err("Wait for the current rebuild to finish".into()); }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
pub fn create(docs: &mut Documents, source: &str, target: &str, placement: &str,
              associative: bool, body: Option<&str>, cutout: bool, selection: links::Selection) -> Result<Vec<String>, String> {
    let context = context_name(docs);
    let engine = docs.engine_mut();
    writable(engine)?;
    let part = engine.assembly_components().iter().find(|c| c.id == target)
        .ok_or("Select the receiving component")?.part_name.clone();
    let mut doc = engine.history.request_value();
    let ids = if cutout {
        links::cutout(&mut doc, &context, source, target, body.ok_or("Select a target body")?)?
    } else {
        vec![links::append_selection(&mut doc, &context, source, target, placement, associative, body, selection)?]
    };
    let parts = [part];
    let capture = engine.capture_part_edit(&engine.components_of_parts(&parts))?;
    engine.commit_part_edit(capture, doc, &parts)?;
    Ok(ids)
}

pub(super) fn context_name(docs: &Documents) -> String {
    docs.active().name().map(str::to_owned).unwrap_or_else(|| {
        let now = web_time::SystemTime::now().duration_since(web_time::UNIX_EPOCH).unwrap_or_default();
        format!("assembly-{}-{}", docs.active_id(), now.as_nanos())
    })
}

#[derive(Clone, serde::Deserialize)]
#[cfg_attr(feature="automation",derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Source {
    /// ACOMP2:Part or @assembly:Layout:G1.
    pub source: String,
    pub kind: Option<String>,
    pub at_feature: Option<String>,
    pub join_curves: Option<Vec<String>>,
}

pub fn linked_part(docs: &mut Documents, name: &str, sources: &[Source]) -> Result<(String,Vec<String>),String> {
    let context = context_name(docs);
    let engine = docs.engine_mut();
    writable(engine)?;
    let mut doc = engine.history.request_value();
    let id = engine.history.clone().next_feature_id("ACOMP");
    let inputs: Vec<_> = sources.iter().map(|s| links::Input {
        source:&s.source,
        selection:links::Selection { kind:s.kind.as_deref().unwrap_or("BODY"), at_feature:s.at_feature.as_deref(),
            join:s.join_curves.as_deref().unwrap_or_default() },
    }).collect();
    let ids = links::create_part(&mut doc,&context,name,&id,&inputs)?;
    // Only reserve the id after all selections built successfully.
    engine.next_feature_id("ACOMP");
    engine.edit_document_through_end(doc)?;
    Ok((id,ids))
}

pub fn prepared_part(docs: &mut Documents, name: &str, member: &str, welds: &[String], key: &str) -> Result<(), String> {
    let context = context_name(docs);
    let engine = docs.engine_mut();
    writable(engine)?;
    engine.create_prepared_variant(&context, name, member, welds, key)
}

#[derive(serde::Deserialize,serde::Serialize)]
#[cfg_attr(feature="automation",derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields,rename_all="camelCase")]
pub struct MemberSection {
    pub profile:String,
    pub width:Option<f64>,
    /// Embedded version 1 JSON for a COMPANY section.
    pub section_data:Option<String>,
    /// Center, Centroid or a named company datum.
    pub insertion:Option<String>,
    pub height:Option<f64>,
    pub wall:Option<f64>,
    pub roll:Option<f64>,
    pub offset_x:Option<f64>,
    pub offset_y:Option<f64>,
}

#[derive(serde::Deserialize,serde::Serialize)]
#[cfg_attr(feature="automation",derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields,rename_all="camelCase")]
pub struct NodeRule {
    pub line:String,
    /// START or END on the named sketch segment.
    pub end:String,
    /// PRIORITY, MITER, SQUARE or COMPOUND COPE.
    pub corner:String,
    pub through:Option<String>,
    pub gap:Option<f64>,
    /// Two ordered neighbour sketch lines for COMPOUND COPE.
    pub tools:Option<[String;2]>,
}

#[derive(serde::Deserialize,serde::Serialize)]
#[cfg_attr(feature="automation",derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields,rename_all="camelCase")]
pub struct Members {
    /// Replacement section by selected sketch line.
    pub sections:Option<std::collections::BTreeMap<String,MemberSection>>,
    /// One rule per meeting node. The layout gap is inherited when omitted.
    pub corners:Option<Vec<NodeRule>>,
    /// Required to create a frame with a compound cope after preview.
    pub preview_key:Option<String>,
    /// Prefix for generated part names.
    pub name:String,
    /// Local sketch segment names, in butt priority order.
    pub lines:Vec<String>,
    pub profile:String,
    pub width:Option<f64>,
    /// Embedded version 1 JSON for a COMPANY section.
    pub section_data:Option<String>,
    /// Center, Centroid or a named company datum.
    pub insertion:Option<String>,
    pub height:Option<f64>,
    pub wall:Option<f64>,
    pub roll:Option<f64>,
    pub offset_x:Option<f64>,
    pub offset_y:Option<f64>,
    pub corner:String,
    pub gap:Option<f64>,
}

fn stage_members(engine:&EngineState,context:&str,args:&Members) -> Result<(Value,Vec<String>,Option<links::members::CompoundReview>),String> {
    let mut staged = engine.history.clone();
    let mut ids = vec![staged.next_feature_id("FL")];
    ids.extend(args.lines.iter().map(|_|staged.next_feature_id("ACOMP")));
    let mut doc = engine.history.request_value();
    let mut params = json!({"lines":args.lines,"corner":args.corner,"gap":args.gap.unwrap_or_default(),
        "section":{"profile":args.profile,"width":args.width.unwrap_or(40.),"height":args.height.unwrap_or(20.),
        "wall":args.wall.unwrap_or(2.),"roll":args.roll.unwrap_or_default(),
        "offsetX":args.offset_x.unwrap_or_default(),"offsetY":args.offset_y.unwrap_or_default()}});
    if args.profile=="COMPANY" {
        params["section"]["sectionData"]=json!(args.section_data.as_deref().unwrap_or_default());
        params["section"]["insertion"]=json!(args.insertion.as_deref().unwrap_or("Center"));
    }
    if let Some(sections)=&args.sections {
        for (line,s) in sections {
            let mut value=json!(s);
            value.as_object_mut().unwrap().retain(|_,v| !v.is_null());
            params["sections"][line]=value;
        }
    }
    if let Some(rules)=args.corners.as_ref().filter(|r| !r.is_empty()) {
        let mut values=Vec::new();
        for rule in rules {
            if !matches!(rule.corner.as_str(),"PRIORITY"|"MITER"|"SQUARE"|"COMPOUND COPE") ||
                (rule.through.is_some() && !matches!(rule.corner.as_str(),"PRIORITY"|"COMPOUND COPE")) {
                return Err("Choose Priority, Miter, Square or Compound cope for this end".into());
            }
            let mut value=json!(rule);
            value.as_object_mut().unwrap().retain(|_,v| !v.is_null());
            values.push(value);
        }
        params["corners"]=json!(values);
    }
    let review = links::members::create(&mut doc,context,&args.name,&ids,&params)?;
    Ok((doc,ids,review))
}

pub fn preview_members(docs:&Documents,args:Members) -> Result<links::members::CompoundReview,String> {
    let engine = docs.engine();
    if engine.run_pending() { return Err("Finish rebuilding before previewing the compound cope".into()); }
    let (_,_,review) = stage_members(engine,&context_name(docs),&args)?;
    review.ok_or_else(|| "Choose a compound cope to preview".into())
}

pub fn create_members(docs:&mut Documents,args:Members) -> Result<Vec<String>,String> {
    let context = context_name(docs);
    let engine = docs.engine_mut();
    writable(engine)?;
    let (doc,ids,review) = stage_members(engine,&context,&args)?;
    if let Some(review)=review {
        if args.preview_key.as_deref()!=Some(review.preview_key.as_str()) {
            return Err(format!("{} {}: preview the current compound cope before creating members",review.branch,review.end));
        }
    }
    engine.next_feature_id("FL");
    for _ in &args.lines { engine.next_feature_id("ACOMP"); }
    engine.edit_document_through_end(doc)?;
    Ok(ids)
}

fn qualified(engine: &EngineState, name: String) -> String {
    if name.is_empty() || name.starts_with("@assembly:") ||
        name.split_once(':').is_some_and(|(prefix,_)| engine.component_ids().iter().any(|id| id == prefix)) {
        name
    } else { format!("@assembly:{name}") }
}

pub fn delay(engine: &mut EngineState, enabled: bool) -> Result<(), String> {
    writable(engine)?;
    if !engine.history_has_assembly() && engine.prepared_parts().is_empty() { return Err("Open an assembly to delay updates".into()); }
    engine.history.set_document_block("delayLinkUpdate", enabled.then(|| json!(true)), None);
    engine.rebuild_current_history();
    Ok(())
}

pub fn manage(engine: &mut EngineState, part: &str, id: &str, action: links::Action) -> Result<(), String> {
    writable(engine)?;
    let mut doc = engine.history.request_value();
    let affected = links::manage(&mut doc, part, id, action)?;
    if affected.is_empty() {
        if part.is_empty() && action != links::Action::UpdateAll {
            engine.edit_document(doc)?;
        } else {
            engine.rebuild_current_history();
        }
        return Ok(());
    }
    let capture = engine.capture_part_edit(&engine.components_of_parts(&affected))?;
    engine.commit_part_edit(capture, doc, &affected)
}

pub fn membership(engine: &mut EngineState, body: &str, set: &str, operation: &str) -> Result<(), String> {
    writable(engine)?;
    let set = set.trim();
    if set.is_empty() || engine.component_of_solid(body).is_some() {
        return Err("Choose a body in its own part and give the set a name".into());
    }
    if operation != "REMOVE" && !(if set == "CUT OUT" { matches!(operation,"SUBTRACT"|"UNION") } else { operation == "SHOW" }) {
        return Err("Use SUBTRACT or UNION for CUT OUT, SHOW for other sets, or REMOVE".into());
    }
    let (id, _) = engine.creating_feature(body).ok_or("Select a body")?;
    if !engine.scene.solid(body).is_some_and(|s| !s.is_sketch) { return Err("Select a solid body".into()); }
    let mut doc = engine.history.request_value();
    let index = engine.history.index_of(&id).ok_or("Body has no history feature")?;
    // A later feature may now own a body that kept its original name.
    for f in doc["features"].as_array_mut().unwrap() {
        if let Some(members) = f.pointer_mut("/inputParams/referenceSets")
            .and_then(|sets| sets.get_mut(set)).and_then(Value::as_object_mut) {
            members.remove(body);
        }
    }
    if operation != "REMOVE" {
        doc["features"][index]["inputParams"]["referenceSets"][set][body] = json!(operation);
    }
    engine.edit_document(doc).map(|_| ())
}

pub fn visibility(engine: &mut EngineState, id: &str, set: &str, show: bool) -> Result<(), String> {
    writable(engine)?;
    let index = engine.history.index_of(id).ok_or("Unknown occurrence")?;
    let mut p = engine.history.feature_params(index).ok_or("Missing placement")?;
    let part = p["partName"].as_str().ok_or("Select a top-level component")?;
    if !links::reference_sets(&engine.history.parts_library()[part]["document"]).contains_key(set) {
        return Err(format!("'{part}' has no reference set '{set}'"));
    }
    let mut visible = p["visibleReferenceSets"].as_array().cloned().unwrap_or_default();
    visible.retain(|v| v != set);
    if show { visible.push(json!(set)); }
    p["visibleReferenceSets"] = Value::Array(visible);
    engine.update_feature_params(id, &p.to_string()).map(|_| ())
}

#[derive(Default)]
pub struct Window {
    mode: String,
    values: Value,
    error: String,
    previous_filter: Option<SelectionFilter>,
    rows: Vec<Value>,
    generation: Option<u64>,
    replacement: String,
    options: Vec<(String,String)>,
    cutoff: String,
    join: String,
    part_name: String,
    queued: Vec<Source>,
    lines: Vec<String>,
    preparation: Value,
    selected_grooves: std::collections::BTreeSet<String>,
    members_preview: Option<(Value,links::members::CompoundReview)>,
}

enum MembersAction { Preview, Create }

fn choice(key: &str, label: &str, variants: Vec<String>) -> FormField {
    FormField { path: vec![key.into()], label: label.into(), group: "Parameters".into(),
        kind: FieldKind::Enum { variants, labels: Vec::new() } }
}

impl Window {
    pub fn open(&mut self, mode: &str, engine: &mut EngineState) {
        self.stop_pick(engine);
        let selection = engine.emphasis.selected_solids.iter().next().cloned().unwrap_or_default();
        let source = engine.component_of_solid(&selection).unwrap_or_default();
        let target = engine.assembly_components().iter().find(|c| c.id != source)
            .map(|c| c.id.clone()).unwrap_or_default();
        self.replacement.clear();
        self.options.clear();
        self.cutoff.clear();
        self.join.clear();
        self.queued.clear();
        self.part_name.clear();
        self.lines.clear();
        self.preparation = Value::Null;
        self.selected_grooves.clear();
        self.members_preview = None;
        let selection = if matches!(mode,"assembly.link_geometry"|"assembly.create_linked_part") {
            qualified(engine,selection)
        } else { selection };
        self.mode = mode.into();
        self.values = json!({"source":selection,"component":source,"target":target,
            "kind":"BODY","placement":links::ASSEMBLY,"associative":true,"body":"","set":"CUT OUT","action":"SUBTRACT"});
        self.error.clear();
        if mode=="assembly.create_members" {
            self.part_name = "Member".into();
            self.values = json!({"profile":"TUBE","width":40,"height":20,"wall":2,"roll":0,
                "offsetX":0,"offsetY":0,"corner":"MITER","gap":0});
            match links::members::lines(&engine.history.request_value()) {
                Ok(lines) => self.options = lines.into_iter().map(|line|("CURVE".into(),line)).collect(),
                Err(e) => self.error = e,
            }
        }
        self.generation = None;
    }

    fn stop_pick(&mut self, engine: &mut EngineState) {
        if let Some(filter) = self.previous_filter.take() { engine.set_selection_filter(filter); }
    }

    pub fn show(&mut self, ctx: &egui::Context, docs: &mut Documents) {
        let title = match self.mode.as_str() {
            "assembly.links" => "Link manager",
            "assembly.cutout" => "Cutout",
            "assembly.reference_sets" => "Reference sets",
            "assembly.link_geometry" => "Link geometry",
            "assembly.create_members" => "Create members",
            "assembly.create_linked_part" => "Create linked part",
            "welding.prepare_variant" => "Create prepared variant",
            "welding.prepared_parts" => "Prepared variants",
            _ => return,
        };
        let mut open = true;
        egui::Window::new(title).open(&mut open).fit_default_size(ctx,[415.,460.]).vscroll(true).show(ctx, |ui| {
            let engine = docs.engine_mut();
            if matches!(self.mode.as_str(), "assembly.links" | "welding.prepared_parts") {
                if self.generation != Some(engine.applied_generation()) {
                    match engine.link_rows() {
                        Ok(rows) => { self.rows = rows; self.error.clear(); }
                        Err(e) => self.error = e,
                    }
                    self.generation = Some(engine.applied_generation());
                }
                let mut open_part = None;
                for part in engine.prepared_parts() {
                    if ui.add(Button::new(&format!("Open {part}"))).clicked() { open_part = Some(part); }
                }
                if let Some(part) = open_part {
                    match docs.open_prepared_part(&part) {
                        Ok(_) => self.mode.clear(),
                        Err(reason) => self.error = reason,
                    }
                } else if let Err(message) = self.manager(ui, engine) { self.error = message; }
            } else if self.mode == "assembly.reference_sets" {
                if let Err(e) = self.sets(ui,engine) { self.error = e; }
            } else if self.mode=="assembly.create_members" {
                if let Some(action)=self.members_form(ui,engine) {
                    let mut values = self.members_values();
                    match action {
                        MembersAction::Preview => {
                            match serde_json::from_value(values.clone()).map_err(|e|e.to_string())
                                .and_then(|args|preview_members(docs,args)) {
                                Ok(review) => { self.members_preview=Some((values,review)); self.error.clear(); }
                                Err(e) => { self.members_preview=None; self.error=e; }
                            }
                        }
                        MembersAction::Create => {
                            if let Some((_,review))=&self.members_preview { values["previewKey"]=json!(review.preview_key); }
                            match serde_json::from_value(values).map_err(|e|e.to_string())
                                .and_then(|args|create_members(docs,args)) {
                                Ok(_) => self.mode.clear(),
                                Err(e) => { self.members_preview=None; self.error=e; }
                            }
                        }
                    }
                }
            } else if self.mode == "welding.prepare_variant" {
                if self.preparation_form(ui, engine) {
                    let member = self.values["source"].as_str().unwrap_or_default();
                    let welds: Vec<_> = self.selected_grooves.iter().cloned().collect();
                    let key = self.preparation["previewKey"].as_str().unwrap_or_default();
                    match prepared_part(docs, self.part_name.trim(), member, &welds, key) {
                        Ok(_) => { self.mode = "welding.prepared_parts".into(); self.generation = None; self.error.clear(); }
                        Err(e) => self.error = e,
                    }
                }
            } else if self.form(ui,engine) {
                let cutout = self.mode == "assembly.cutout";
                let value = |key: &str| self.values[key].as_str().unwrap_or("");
                let source = value(if cutout { "component" } else { "source" });
                let body = value("body");
                let join: Vec<_> = self.join.split(';').map(str::trim).filter(|s| !s.is_empty()).map(str::to_owned).collect();
                let selection = links::Selection { kind:value("kind"),
                    at_feature:(!self.cutoff.trim().is_empty()).then_some(self.cutoff.trim()),
                    join:if value("kind") == "CURVE" { &join } else { &[] } };
                let result = if self.mode == "assembly.create_linked_part" {
                    let mut sources = self.queued.clone();
                    if !source.is_empty() { sources.push(self.current_source()); }
                    linked_part(docs,self.part_name.trim(),&sources).map(|(_,ids)| ids)
                } else {
                    create(docs,source,value("target"),value("placement"),self.values["associative"] == true,
                    (value("kind") == "BODY" && !body.is_empty()).then_some(body),cutout,selection)
                };
                match result {
                    Ok(_) => { self.mode = "assembly.links".into(); self.generation = None; self.error.clear(); }
                    Err(e) => self.error = e,
                }
            }
            if !self.error.is_empty() { ui.label(&self.error); }
        });
        if !open || self.mode.is_empty() {
            self.stop_pick(docs.engine_mut());
            self.mode.clear();
        }
    }

    fn preparation_form(&mut self, ui: &mut egui::Ui, engine: &mut EngineState) -> bool {
        if self.previous_filter.is_some() {
            if let Some(name) = engine.emphasis.selected_solids.iter().next().cloned() {
                self.values["source"] = json!(name);
                self.preparation = Value::Null;
                self.stop_pick(engine);
            }
        }
        let fields = [FormField { path:vec!["source".into()], label:"Member body".into(), group:"References".into(),
            kind:FieldKind::Reference { filter:vec!["SOLID".into()], multiple:false } }];
        let spec = FormViewSpec { title:"Groove preparations", subtitle:None, fields:&fields, hidden:None, help:None,
            banner:None, trailing:None, extra:None, exit_label:"Cancel", rollback:false, hits_prefix:"links:preparation:",
            read_only:engine.history.locked(), picking:None };
        let before = self.values["source"].clone();
        let out = form_view(ui, &spec, &mut self.values, None);
        if out.exit_clicked { self.mode.clear(); return false; }
        if out.ref_activate.is_some() && self.previous_filter.is_none() {
            self.previous_filter = Some(engine.selection_filter());
            engine.clear_selection();
            engine.set_selection_filter(SelectionFilter::from_ref_filter(&["SOLID".into()]));
        }
        if before != self.values["source"] { self.preparation = Value::Null; }
        if self.previous_filter.is_some() { ui.label("Pick a component body in the viewport"); }
        let member = self.values["source"].as_str().unwrap_or_default();
        if ui.add(Button::new("Review grooves").enabled(!member.is_empty() && !engine.run_pending())).clicked() {
            match engine.review_prepared_variant(member) {
                Ok(review) => {
                    self.preparation = review;
                    self.selected_grooves = self.preparation["rows"].as_array().into_iter().flatten()
                        .filter(|row| row["reason"].is_null()).filter_map(|row| row["weld"].as_str().map(str::to_owned)).collect();
                    self.error.clear();
                }
                Err(reason) => { self.preparation = Value::Null; self.error = reason; }
            }
        }
        let Some(rows) = self.preparation["rows"].as_array() else { return false };
        if rows.is_empty() { ui.label("No groove preparations found on this member"); return false; }
        for row in rows {
            let weld = row["weld"].as_str().unwrap_or_default();
            if let Some(reason) = row["reason"].as_str() { ui.label(reason); continue; }
            let mut selected = self.selected_grooves.contains(weld);
            let d = &row["dimensions"];
            let side = d["side"].as_u64().unwrap_or_default();
            let label = if let (Some(angle),Some(land)) = (d["bevelDegrees"].as_f64(),d["rootLandMm"].as_f64()) {
                format!("{weld} · Side {side} · {angle:.3}° bevel · {land:.3} mm land")
            } else { format!("{weld} · Side {side} · Thickness transition") };
            if ui_kit::checkbox(ui, &mut selected, &label).changed() {
                if selected { self.selected_grooves.insert(weld.into()); } else { self.selected_grooves.remove(weld); }
            }
        }
        ui.label("Variant name");
        crate::form::text_input(ui, &mut self.part_name, 240.);
        ui.add(Button::primary("Create prepared variant").enabled(!self.selected_grooves.is_empty()
            && !self.part_name.trim().is_empty() && !engine.run_pending() && engine.history.locked().is_none())).clicked()
    }

    fn manager(&mut self, ui: &mut egui::Ui, engine: &mut EngineState) -> Result<(), String> {
        use links::Action;
        if engine.history_has_assembly() || !engine.prepared_parts().is_empty() {
            let mut delayed = engine.history.document_block("delayLinkUpdate") == Some(&Value::Bool(true));
            if ui_kit::checkbox(ui,&mut delayed,"Delay updates until requested").changed() {
                return delay(engine,delayed);
            }
            if ui.add(Button::primary("Update all links")).clicked() {
                return manage(engine,"","",Action::UpdateAll);
            }
        }
        if self.rows.is_empty() { ui.label("No linked bodies"); }
        let mut edit = None;
        for row in &self.rows {
            let part = row["part"].as_str().unwrap_or("");
            let id = row["id"].as_str().unwrap_or("");
            let status = row["status"].as_str().unwrap_or("");
            let prepared = row["source"]["weldPreparation"]["version"] == 1;
            if self.mode == "welding.prepared_parts" && !prepared { continue; }
            ui.separator();
            if prepared {
                let label = match status { "UP TO DATE" => "Current", "CACHED" => "Source unavailable", _ => "Stale" };
                ui.strong(format!("{}{id} · {label}", if part.is_empty() { String::new() } else { format!("{part} · ") }));
            } else {
                ui.strong(format!("{id} · {} · {status}", row["kind"].as_str().unwrap_or("")));
            }
            let from = row["source"]["occurrence"].as_str().filter(|s| !s.is_empty()).unwrap_or("@assembly");
            ui.label(format!("{}:{} → {}", from,
                row["source"]["entity"].as_str().unwrap_or(""), row["target"].as_str().unwrap_or("This part")));
            for warning in row["warnings"].as_array().into_iter().flatten() { ui.label(warning.as_str().unwrap_or("")); }
            if prepared {
                if !part.is_empty() && status != "CACHED" && row["source"]["weldPreparation"]["cut"].is_null()
                    && ui.add(Button::new("Update preparation")).clicked() { edit = Some((part,id,Action::Update)); }
                continue;
            }
            if status == "COPY" { continue; }
            ui.push_id((part,id), |ui| {
                ui.horizontal_wrapped(|ui| {
                    if !part.is_empty() && status != "FROZEN" && ui.add(Button::new("Update")).clicked() {
                        edit = Some((part,id,Action::Update));
                    }
                    let frozen = status == "FROZEN";
                    if ui.add(Button::new(if frozen { "Resume" } else { "Freeze" })).clicked() {
                        edit = Some((part,id,if frozen { Action::Resume } else { Action::Freeze }));
                    }
                    if ui.add(Button::new("Break link")).on_hover_text("Keep this cache as a copy").clicked() {
                        edit = Some((part,id,Action::Break));
                    }
                });
                if !part.is_empty() {
                    ui.collapsing("Replace source", |ui| {
                        ui.label("Enter a source such as ACOMP3:Bore or select a body.");
                        crate::form::text_input(ui, &mut self.replacement, 220.);
                        if let Some(name) = engine.emphasis.selected_solids.iter().next() {
                            if ui.add(Button::new(&format!("Use {name}"))).clicked() {
                                self.replacement = name.clone();
                            }
                        }
                        if ui.add(Button::primary("Replace and update")).clicked() {
                            edit = Some((part,id,Action::Replace("")));
                        }
                    });
                }
            });
        }
        if let Some((part,id,action)) = edit {
            let action = if matches!(action,Action::Replace(_)) { Action::Replace(self.replacement.trim()) } else { action };
            manage(engine,part,id,action)?;
            self.replacement.clear();
            self.error.clear();
        }
        Ok(())
    }

    fn sets(&mut self, ui: &mut egui::Ui, engine: &mut EngineState) -> Result<(), String> {
        let mut change = None;
        for c in engine.assembly_components() {
            let Some(index) = engine.history.index_of(&c.id) else { continue };
            let p = &engine.history.features()[index]["inputParams"];
            let sets = links::reference_sets(&engine.history.parts_library()[&c.part_name]["document"]);
            if sets.is_empty() { continue; }
            ui.strong(format!("{} · {}", c.id,c.part_name));
            for (set, members) in sets {
                let mut shown = p["visibleReferenceSets"].as_array().is_some_and(|v| v.contains(&json!(set)));
                if ui_kit::checkbox(ui, &mut shown, &format!("{set} ({})",members.len())).changed() {
                    change = Some((c.id.clone(),set,shown));
                }
            }
        }
        if let Some((id,set,shown)) = change { visibility(engine,&id,&set,shown)?; }
        ui.separator();
        ui.label("In a part, assign an auxiliary body to a set. Only product bodies contribute to mass and exports.");
        let bodies: Vec<_> = engine.scene.solids().iter().filter(|s| !s.is_sketch && engine.component_of_solid(&s.name).is_none())
            .map(|s| s.name.clone()).collect();
        if bodies.is_empty() { ui.label("Open a part to edit its sets."); return Ok(()); }
        let mut body = self.values["source"].as_str().unwrap_or("").to_owned();
        let choices: Vec<_> = bodies.iter().map(|n| (n.clone(),n.as_str(),n.as_str())).collect();
        ui.horizontal(|ui| {
            ui.label("Body");
            crate::form::enum_dropdown(ui, "set-body", &choices, &mut body, None, None);
        });
        self.values["source"] = json!(body);
        let mut set = self.values["set"].as_str().unwrap_or("").to_owned();
        ui.horizontal(|ui| { ui.label("Set name"); crate::form::text_input(ui, &mut set, 180.); });
        self.values["set"] = json!(set);
        let mut action = "SHOW";
        if set.trim() == "CUT OUT" {
            let mut add = self.values["action"] == "UNION";
            ui.horizontal(|ui| {
                ui.label("Operation");
                crate::form::enum_dropdown(ui, "mount-mode", &[(false,"cut","Subtract"), (true,"add","Union")], &mut add, None, None);
            });
            action = if add { "UNION" } else { "SUBTRACT" };
            self.values["action"] = json!(action);
        }
        if ui.add(Button::primary("Assign body")).clicked() { membership(engine,&body,&set,action)?; self.error.clear(); }
        for (set,members) in links::reference_sets(&json!({"features":engine.history.features()})) {
            for (name, op) in members {
                ui.horizontal(|ui| {
                    ui.label(format!("{set} · {name} · {op}"));
                    if ui.add(Button::ghost("Remove")).clicked() {
                        if let Err(e) = membership(engine,&name,&set,"REMOVE") { self.error = e; }
                    }
                });
            }
        }
        Ok(())
    }

    fn members_values(&self) -> Value {
        let mut values = self.values.clone();
        values["lines"] = json!(self.lines);
        values["name"] = json!(self.part_name.trim());
        values
    }

    fn members_form(&mut self,ui:&mut egui::Ui,engine:&EngineState) -> Option<MembersAction> {
        ui.label("Part name prefix");
        crate::form::text_input(ui,&mut self.part_name,220.);
        if self.options.is_empty() {
            ui.label("Finish a 2D or 3D assembly sketch with straight lines first.");
            return None;
        }
        ui.label("Select lines in order. Butt priority follows the order shown.");
        egui::ScrollArea::vertical().max_height(140.).show(ui,|ui| {
            for (_,line) in &self.options {
                let index = self.lines.iter().position(|key|key==line);
                let label = index.map_or_else(||line.clone(),|i|format!("{}. {line}",i+1));
                let mut selected = index.is_some();
                if ui_kit::checkbox(ui,&mut selected,&label).changed() {
                    if selected { self.lines.push(line.clone()); } else { self.lines.retain(|s|s!=line); }
                }
            }
        });
        if !Self::section_form(ui,engine,&mut self.values,true) { self.mode.clear(); return None; }
        self.overrides(ui,engine);
        ui.label("Matching members share a part. Save the assembly to write the part files.");
        let compound = self.values["corners"].as_array().into_iter().flatten().any(|rule|rule["corner"]=="COMPOUND COPE");
        if self.members_preview.as_ref().is_some_and(|(inputs,_)| *inputs!=self.members_values()) {
            self.members_preview=None;
        }
        if compound && ui.add(Button::new("Preview compound cope")).clicked() {
            return Some(MembersAction::Preview);
        }
        if let Some((_,review))=&self.members_preview {
            ui.label(format!("{} {} · {} and {}",review.branch,review.end,review.neighbours[0],review.neighbours[1]));
            ui.label(format!("Saw blank {:.4} mm · {:.4} mm³ removed",review.blank_mm,review.removed_mm3));
        }
        ui.add(Button::primary("Create members").enabled(!compound || self.members_preview.is_some()))
            .clicked().then_some(MembersAction::Create)
    }

    fn section_form(ui:&mut egui::Ui,engine:&EngineState,values:&mut Value,default:bool) -> bool {
        let number = |key:&str,label:&str,min:f64| FormField { path:vec![key.into()],label:label.into(),
            group:"Parameters".into(),kind:FieldKind::Number{min,max:1e6,step:1.} };
        let mut fields = vec![choice("profile","Profile",["TUBE","PIPE","ANGLE","CHANNEL","I_BEAM","FLAT","COMPANY"].map(String::from).to_vec()),
            number("width","Width or diameter",0.)];
        if values["profile"]!="PIPE" { fields.push(number("height","Height",0.)); }
        if values["profile"]!="FLAT" { fields.push(number("wall","Wall",0.)); }
        if values["profile"]=="COMPANY" {
            fields.truncate(1);
            if !values["insertion"].is_string() { values["insertion"]="Center".into(); }
            fields.push(choice("insertion","Insertion datum",vec![]));
            super::stock::editor(ui,engine,values,&mut fields,"create-members");
        }
        fields.extend([number("roll","Roll (degrees)",-1e6),number("offsetX","Width offset",-1e6),number("offsetY","Height offset",-1e6)]);
        if default {
            fields.push(choice("corner","Corners",["MITER","BUTT FIRST","BUTT SECOND","SQUARE","PRIORITY"].map(String::from).to_vec()));
            if values["corner"]!="SQUARE" { fields.push(number("gap","Gap",0.)); } else { values["gap"]=json!(0); }
        }
        let spec = FormViewSpec { title:"Member section",subtitle:None,fields:&fields,hidden:None,help:None,banner:None,
            trailing:None,exit_label:if default {"Cancel"} else {"Use default"},extra:None,rollback:false,hits_prefix:"members:",read_only:engine.history.locked(),picking:None };
        !form_view(ui,&spec,values,None).exit_clicked
    }

    fn overrides(&mut self,ui:&mut egui::Ui,engine:&EngineState) {
        let lines=&self.lines;
        let mut sections=self.values["sections"].take().as_object().cloned().unwrap_or_default();
        let mut rules=self.values["corners"].take().as_array().cloned().unwrap_or_default();
        sections.retain(|line,_|lines.contains(line));
        rules.retain(|rule|lines.iter().any(|l|rule["line"]==l.as_str()) &&
            (rule["through"].is_null() || lines.iter().any(|l|rule["through"]==l.as_str())));
        ui.collapsing("Line sections and end rules",|ui| {
            ui.label("Set one rule per meeting. A continuous rail runs through a T.");
            for line in lines {
                ui.collapsing(line,|ui| {
                    let mut own=sections.contains_key(line);
                    if ui_kit::checkbox(ui,&mut own,"Override section").changed() && own {
                        let mut section=self.values.clone();
                        section.as_object_mut().unwrap().retain(|k,_|!matches!(k.as_str(),"corner"|"gap"|"sections"|"corners"));
                        sections.insert(line.clone(),section);
                    }
                    if !own || sections.get_mut(line).is_some_and(|s|!Self::section_form(ui,engine,s,false)) {
                        sections.remove(line);
                    }
                    for end in ["START","END"] {
                        ui.push_id(end,|ui| {
                            let at=rules.iter().position(|v|v["line"]==line.as_str() && v["end"]==end);
                            let mut active=at.is_some();
                            if ui_kit::checkbox(ui,&mut active,&format!("Override {end}")).changed() {
                                if let Some(i)=at { rules.remove(i); }
                                else { rules.push(json!({"line":line,"end":end,"corner":"PRIORITY","gap":self.values["gap"]})); }
                            }
                            if !active { return; }
                            let i=at.unwrap_or(rules.len()-1);
                            let rule=&mut rules[i];
                            egui::ComboBox::from_label("Treatment").selected_text(rule["corner"].as_str().unwrap_or("")).show_ui(ui,|ui| {
                                for mode in ["PRIORITY","MITER","SQUARE","COMPOUND COPE"] { ui.selectable_value(&mut rule["corner"],json!(mode),mode); }
                            });
                            if rule["corner"]=="PRIORITY" || rule["corner"]=="COMPOUND COPE" {
                                egui::ComboBox::from_label("Through").selected_text(rule["through"].as_str().unwrap_or("Automatic")).show_ui(ui,|ui| {
                                    ui.selectable_value(&mut rule["through"],Value::Null,"Automatic");
                                    for l in lines { ui.selectable_value(&mut rule["through"],json!(l),l.as_str()); }
                                });
                            } else { rule["through"]=Value::Null; }
                            let compound = rule["corner"]=="COMPOUND COPE";
                            if compound {
                                if !rule["tools"].is_array() { rule["tools"]=json!(["",""]); }
                                for (slot,label) in ["First neighbour","Second neighbour"].into_iter().enumerate() {
                                    egui::ComboBox::from_label(label).selected_text(rule["tools"][slot].as_str().filter(|s|!s.is_empty()).unwrap_or("Choose line"))
                                        .show_ui(ui,|ui| {
                                            for neighbour in lines.iter().filter(|neighbour|*neighbour!=line) {
                                                ui.selectable_value(&mut rule["tools"][slot],json!(neighbour),neighbour);
                                            }
                                        });
                                }
                            } else {
                                rule.as_object_mut().unwrap().remove("tools");
                            }
                            let mut gap=rule["gap"].as_f64().unwrap_or_default();
                            if rule["corner"]!="SQUARE" && !compound {
                                ui.add(egui::DragValue::new(&mut gap).speed(0.1).range(0.0..=1e6).prefix("Gap ").suffix(" mm"));
                            } else { gap=0.; }
                            rule["gap"]=json!(gap);
                        });
                    }
                });
            }
        });
        self.values["sections"]=Value::Object(sections);
        self.values["corners"]=Value::Array(rules);
    }

    fn current_source(&self) -> Source {
        Source {
            source:self.values["source"].as_str().unwrap_or("").to_owned(),
            kind:self.values["kind"].as_str().map(str::to_owned),
            at_feature:(!self.cutoff.trim().is_empty()).then(|| self.cutoff.trim().to_owned()),
            join_curves:(self.values["kind"] == "CURVE").then(|| self.join.split(';')
                .map(str::trim).filter(|s| !s.is_empty()).map(str::to_owned).collect()),
        }
    }

    fn pick_kind(&self) -> &'static str {
        match self.values["kind"].as_str() {
            Some("FACE") => "FACE", Some("CURVE") => "EDGE",
            Some("DATUM") => "PLANE", Some("SKETCH") => "SKETCH", Some("POINT") => "VERTEX",
            _ => "SOLID",
        }
    }

    fn form(&mut self, ui: &mut egui::Ui, engine: &mut EngineState) -> bool {
        let cutout = self.mode == "assembly.cutout";
        let components = engine.component_ids();
        let new_part = self.mode == "assembly.create_linked_part";
        if new_part {
            ui.label("Part name");
            crate::form::text_input(ui,&mut self.part_name,220.);
            ui.label("Save the assembly to give this part its own file.");
            self.queued.retain(|s| !ui.add(Button::ghost(&format!("Remove {}",s.source))).clicked());
        } else if components.is_empty() || (cutout && components.len() < 2) {
            ui.label("Insert the source and receiving parts first.");
            return false;
        }
        let mut fields = Vec::new();
        if cutout {
            fields.push(choice("component","Source component",components.clone()));
            ui.label("Use all CUT OUT bodies. Add mounting material before cutting clearance.");
            if let Some(c) = engine.assembly_components().iter().find(|c| self.values["component"] == c.id) {
                let sets = links::reference_sets(&engine.history.parts_library()[&c.part_name]["document"]);
                if let Some(members) = sets.get("CUT OUT") {
                    for (body, op) in members { ui.label(format!("{op} · {body}")); }
                } else {
                    ui.label("This component has no CUT OUT set.");
                }
            }
        } else {
            fields.push(choice("kind","Geometry",["BODY","FACE","CURVE","SKETCH","DATUM","POINT"]
                .into_iter().map(str::to_owned).collect()));
            if self.previous_filter.is_some() {
                let picked = match self.values["kind"].as_str() {
                    Some("FACE") => &engine.emphasis.selected_faces,
                    Some("CURVE") => &engine.emphasis.selected_edges,
                    Some("DATUM") => &engine.emphasis.selected_datums,
                    _ => &engine.emphasis.selected_solids,
                }.iter().next().cloned();
                if let Some(name) = picked {
                    self.values["source"] = json!(qualified(engine,name));
                    self.stop_pick(engine);
                }
            }
            fields.push(FormField { path:vec!["source".into()],label:"Source geometry".into(),group:"References".into(),
                kind:FieldKind::Reference { filter:vec![self.pick_kind().into()],multiple:false } });
            ui.collapsing("Choose by name or history", |ui| {
                let mut source = self.values["source"].as_str().unwrap_or("").to_owned();
                ui.label("Source name, including occurrence");
                crate::form::text_input(ui,&mut source,240.);
                ui.label("Through feature (blank for latest)");
                crate::form::text_input(ui,&mut self.cutoff,160.);
                if ui.add(Button::new("List assembly geometry")).clicked() {
                    match links::assembly_options(&engine.history.request_value()) {
                        Ok(items) => self.options = items.into_iter().map(|(kind,name)| (kind,format!("@assembly:{name}"))).collect(),
                        Err(message) => { self.options.clear(); self.error = message; }
                    }
                }
                ui.label("List a part’s geometry");
                for c in engine.assembly_components() {
                    if ui.add(Button::new(&format!("{} · {}",c.id,c.part_name))).clicked() {
                        match links::source_options(&engine.history.parts_library()[&c.part_name]["document"]) {
                            Ok(items) => self.options = items.into_iter().map(|(kind,name)| (kind,format!("{}:{name}",c.id))).collect(),
                            Err(message) => { self.options.clear(); self.error = message; }
                        }
                    }
                }
                egui::ScrollArea::vertical().max_height(150.).show(ui, |ui| {
                    for (kind,name) in &self.options {
                        if self.values["kind"] == *kind && ui.add(Button::new(name)).clicked() {
                            source = name.clone();
                        }
                    }
                });
                self.values["source"] = json!(source);
            });
            if self.values["kind"] == "CURVE" {
                ui.label("Join other local curves (separate names with a semicolon)");
                crate::form::text_input(ui,&mut self.join,260.);
            }
            if self.values["kind"] == "BODY" { ui.collapsing("Choose a hidden reference body", |ui| {
                for c in engine.assembly_components() {
                    let doc = &engine.history.parts_library()[&c.part_name]["document"];
                    for (set,members) in links::reference_sets(doc) {
                        for name in members.keys() {
                            if ui.add(Button::new(&format!("{} · {set} · {name}", c.id))).clicked() {
                                self.values["source"] = json!(format!("{}:{name}",c.id));
                            }
                        }
                    }
                }
            }); }
        }
        if !new_part {
            fields.push(choice("target","Target component",components));
            let target = self.values["target"].as_str().unwrap_or("");
            let tools = engine.tool_bodies();
            let mut bodies = engine.component_members(target);
            bodies.retain(|n| !tools.contains(n));
            if !cutout {
                fields.push(choice("placement","Placement",vec![links::ASSEMBLY.into(),links::ORIGIN.into()]));
                fields.push(FormField { path:vec!["associative".into()],label:"Associative".into(),group:"Parameters".into(),kind:FieldKind::Bool });
                bodies.insert(0,String::new());
            }
            if !bodies.iter().any(|b| self.values["body"] == *b) { self.values["body"] = json!(bodies.first()); }
            if self.values["kind"] == "BODY" { fields.push(choice("body",if cutout { "Target body" } else { "Subtract from (optional)" },bodies)); }
        }
        let spec = FormViewSpec { title:"Geometry selection", subtitle:None, fields:&fields,hidden:None,help:None,
            banner:None,trailing:None,extra:None,exit_label:"Cancel",rollback:false,hits_prefix:"links:",read_only:engine.history.locked(),picking:None };
        let out = form_view(ui,&spec,&mut self.values,None);
        if out.exit_clicked { self.mode.clear(); return false; }
        if out.ref_activate.is_some() && self.values["kind"] == "POINT" {
            self.error = "Use Choose by name or history to select a named model point.".into();
        } else if out.ref_activate.is_some() && self.previous_filter.is_none() {
            self.previous_filter = Some(engine.selection_filter());
            engine.clear_selection();
            engine.set_selection_filter(SelectionFilter::from_ref_filter(&[self.pick_kind().into()]));
        }
        if self.previous_filter.is_some() { ui.label("Pick the source geometry in the viewport"); }
        if new_part && self.values["source"].as_str().is_some_and(|s| !s.is_empty()) &&
            ui.add(Button::new("Add selection and choose another")).clicked() {
            self.queued.push(self.current_source());
            self.values["source"] = json!("");
            self.join.clear();
            self.cutoff.clear();
        }
        let clicked = ui.add(Button::primary(if new_part { "Create linked part" }
            else if cutout { "Apply cutout" } else { "Create link" })).clicked();
        if clicked { self.stop_pick(engine); }
        clicked
    }
}

