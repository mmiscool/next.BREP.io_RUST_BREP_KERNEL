//! User-entered dispositions. No geometry result is an inspection decision.
use brep_render::engine_state::EngineState;
use eframe::egui;
use serde::{Deserialize,Serialize};
use serde_json::{json,Value};
use sha2::{Digest,Sha256};
use std::collections::{BTreeMap,BTreeSet};

const KEY: &str = "weldInspections";

#[derive(Clone,Default,Deserialize,Serialize)]
#[cfg_attr(feature="automation",derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Entry {
    pub weld: String,
    /// Current revision token from weld_inspections, including the prior log.
    pub revision: String,
    /// User decision. One of ACCEPTED, REJECTED, REWORK or HOLD.
    pub disposition: String,
    pub method: String,
    pub reviewer: String,
    /// Calendar date YYYY-MM-DD.
    pub date: String,
    /// Optional reference only. Never followed by the application.
    pub evidence: Option<String>,
}

#[derive(Clone,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
struct Saved {
    entry: Entry,
    model: String,
    procedure: Option<String>,
}

pub(super) fn valid_date(s:&str) -> bool {
    let bytes=s.as_bytes();
    if bytes.len()!=10 || bytes[4]!=b'-' || bytes[7]!=b'-' ||
        !bytes.iter().enumerate().all(|(i,b)| i==4 || i==7 || b.is_ascii_digit()) { return false; }
    let year=s[..4].parse::<u32>().unwrap_or(0);
    let month=s[5..7].parse::<u32>().unwrap_or(0);
    let day=s[8..].parse::<u32>().unwrap_or(0);
    let leap=year%4==0 && (year%100!=0 || year%400==0);
    let days=match month { 2 if leap=>29,2=>28,4|6|9|11=>30,1..=12=>31,_=>0 };
    year>0 && day>=1 && day<=days
}

fn validate(e:&Entry)->Result<(),String> {
    if !matches!(e.disposition.as_str(),"ACCEPTED"|"REJECTED"|"HOLD"|"REWORK") {
        return Err("Choose an inspection disposition".into());
    }
    if !valid_date(&e.date) { return Err("Enter a valid date in YYYY-MM-DD form".into()); }
    for text in [&e.weld,&e.revision,&e.method,&e.reviewer].into_iter().chain(e.evidence.iter()) {
        if text.trim().is_empty() || text.chars().any(char::is_control) {
            return Err("Enter the weld, revision, method and reviewer. Omit unused evidence".into());
        }
    }
    Ok(())
}

// Sort object keys so serialization order alone cannot invalidate a review.
pub(super) fn fingerprint(mut v:Value)->String {
    fn sort(v:&mut Value) {
        match v {
            Value::Object(map)=>{map.sort_keys();for child in map.values_mut(){sort(child);}},
            Value::Array(items)=>for item in items {sort(item);},
            _=>{}
        }
    }
    sort(&mut v);
    format!("{:x}",Sha256::digest(v.to_string().as_bytes()))
}

pub(super) fn inputs(doc:&Value, parts:&Value)->Value {
    let features:Vec<_>=doc["features"].as_array().into_iter().flatten().map(|f|
        json!([f["type"],f["inputParams"],f["persistentData"]])).collect();
    let mut library=BTreeMap::new();
    for (key,entry) in parts.as_object().into_iter().flatten() {
        let child=&entry["document"];
        let source=if child["features"].is_array() {
            inputs(child,&child["partsLibrary"])
        } else {
            json!([child,entry["snapshot"]])
        };
        library.insert(key,json!([source,entry["nestedPoses"],entry["nestedConstraints"]]));
    }
    json!([features,doc["expressions"],doc["configurator"],doc["assembly"],doc["weldment"],
        doc["partAttributes"],doc["stopAtId"],doc["stopBeforeId"],library])
}

fn load(state:&EngineState)->Result<Vec<Saved>,String> {
    let Some(block)=state.history.document_block(KEY) else {return Ok(vec![])};
    let records:Vec<Saved>=serde_json::from_value(block.clone()).map_err(|e|format!("Invalid inspection log: {e}"))?;
    for row in &records { validate(&row.entry)?; }
    Ok(records)
}

pub fn read(state:&EngineState)->Result<Value,String> {
    let records=load(state)?;
    let history=&state.history;
    let plan=history.document_block("weldProcedures").unwrap_or(&Value::Null);
    let base=fingerprint(inputs(&history.prefix_request(),history.parts_library()));
    let list=state.weld_list();
    let mut ids=BTreeSet::new();
    let mut welds=Vec::new();
    for id in list["welds"].as_array().into_iter().flatten().filter_map(|row|row["id"].as_str())
        .chain(records.iter().map(|r|r.entry.weld.as_str())) {
        if !ids.insert(id) {continue;}
        let source=list["welds"].as_array().into_iter().flatten().find(|row|row["id"]==id);
        let procedure=plan["assignments"][id].as_str();
        let record=procedure.map(|key|&plan["records"][key]);
        let status=if source.is_none() { "MISSING" }
            else if state.expression_preview().is_some() || state.run_pending() { "PENDING" }
            else if record.is_some_and(Value::is_null) { "MISSING_PROCEDURE" }
            else { source.and_then(|r|r["status"].as_str()).unwrap_or("UNRESOLVED") };
        let model=fingerprint(json!(["inspection-v1",base,id,procedure,record]));
        let past=records.iter().filter(|r|r.entry.weld==id).collect::<Vec<_>>();
        let revision=fingerprint(json!([model,past]));
        let entries=past.iter().enumerate().map(|(i,row)| {
            let state=if i+1 < past.len() { "SUPERSEDED" }
                else if status!="MODELED" { status }
                else if row.model!=model || row.procedure.as_deref()!=procedure { "STALE" }
                else { "CURRENT" };
            json!({"state":state,"procedure":row.procedure,"model":row.model,"disposition":row.entry.disposition,
                "method":row.entry.method,"reviewer":row.entry.reviewer,"date":row.entry.date,"evidence":row.entry.evidence})
        }).collect::<Vec<_>>();
        welds.push(json!({"weld":id,"status":status,"revision":revision,"procedure":procedure,"model":model,"entries":entries}));
    }
    Ok(json!({"welds":welds}))
}

pub fn append(state:&mut EngineState,entry:Entry)->Result<Value,String> {
    if let Some(reason)=state.history.locked().or_else(||state.history.busy()) { return Err(reason.into()); }
    validate(&entry)?;
    let report=read(state)?;
    let row=report["welds"].as_array().into_iter().flatten().find(|r|r["weld"]==entry.weld)
        .ok_or("Missing weld")?;
    if row["status"]!="MODELED" { return Err("Inspection requires a resolved modeled weld".into()); }
    if row["revision"]!=entry.revision { return Err("Stale inspection revision. Review the current weld first".into()); }
    let mut rows=load(state)?;
    rows.push(Saved {entry, model:row["model"].as_str().unwrap_or_default().into(),
        procedure:row["procedure"].as_str().map(str::to_owned)});
    state.history.set_document_block(KEY,Some(json!(rows)),None);
    state.dirty=true;
    read(state)
}

pub(super) fn editor(ui:&mut egui::Ui,state:&mut EngineState) {
    ui.collapsing("Weld inspections",|ui| {
        let report=match read(state) { Ok(v)=>v,Err(e)=>{ui.label(e);return;} };
        for weld in report["welds"].as_array().into_iter().flatten() {
            let id=weld["weld"].as_str().unwrap_or_default();
            let revision=weld["revision"].as_str().unwrap_or_default();
            let procedure=weld["procedure"].as_str().unwrap_or("No procedure");
            let entries=weld["entries"].as_array().unwrap();
            let label=entries.last().map(|r| if r["state"]=="CURRENT" {&r["disposition"]} else {&r["state"]})
                .and_then(Value::as_str).unwrap_or("Unreviewed");
            egui::CollapsingHeader::new(format!("{id} · {label}")).id_salt(id).show(ui,|ui|{
                ui.label(format!("{procedure} · {}",weld["status"].as_str().unwrap_or_default()));
                for row in entries.iter().rev() {
                    let field=|key:&str|row[key].as_str().unwrap_or("—");
                    ui.label(format!("{} · {} · {} · {}",field("state"),field("disposition"),field("date"),field("reviewer")));
                    ui.label(format!("{} · {} · {}",field("method"),field("procedure"),field("evidence")));
                }
                if weld["status"]!="MODELED" {return;}
                let key=ui.id().with(("inspection",state.history_revision(),id,revision));
                let mut draft=ui.data(|d|d.get_temp::<Entry>(key)).unwrap_or_else(||Entry{
                    weld:id.into(),revision:revision.into(),..Default::default()
                });
                egui::ComboBox::from_label("Disposition").selected_text(if draft.disposition.is_empty() {
                    "Choose"
                } else { &draft.disposition }).show_ui(ui,|ui|{
                    for s in ["HOLD","REWORK","REJECTED","ACCEPTED"] {
                        ui.selectable_value(&mut draft.disposition,s.to_owned(),s);
                    }
                });
                for (label,value) in [("Method",&mut draft.method),("Reviewer",&mut draft.reviewer),
                    ("Date (YYYY-MM-DD)",&mut draft.date),("Evidence reference",draft.evidence.get_or_insert_default())] {
                    ui.label(label);
                    ui.text_edit_singleline(value);
                }
                if draft.evidence.as_deref()==Some("") {draft.evidence=None;}
                if ui.button("Record inspection").clicked() {
                    if let Err(reason)=append(state,draft.clone()) {ui.data_mut(|d|d.insert_temp(key.with("error"),reason));}
                }
                if let Some(error)=ui.data(|d|d.get_temp::<String>(key.with("error"))) {ui.label(error);}
                ui.data_mut(|d|d.insert_temp(key,draft));
            });
        }
    });
}
