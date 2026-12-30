//! Document-owned shop instructions. Supplied values only, independent of
//! feature execution order, robot travel order and material databases.
use brep_render::engine_state::EngineState;
use eframe::egui;
use serde::{Deserialize,Serialize};
use serde_json::{Value,json};
use std::collections::{BTreeMap,BTreeSet};
const KEY:&str="weldProcedures";

#[derive(Default,Clone,Deserialize,Serialize,PartialEq)]
#[cfg_attr(feature="automation",derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields,rename_all="camelCase")]
pub struct Procedure {
    pub code:String,
    pub revision:String,
    pub process:Option<String>,
    pub filler:Option<String>,
    pub filler_revision:Option<String>,
    pub author:Option<String>,
    pub status:Option<String>,
    /// Document reference only. Never opened automatically.
    pub attachment:Option<String>,
    pub travel_mm_min:Option<f64>,
    pub density_g_cm3:Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wire_feed_m_min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wire_diameter_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shielding_gas_l_min: Option<f64>,
    pub allowance_percent:Option<f64>,
    pub setup_min:Option<f64>,
    pub rate_per_hour:Option<f64>,
    pub currency:Option<String>,
}

#[derive(Default,Clone,Deserialize,Serialize)]
#[cfg_attr(feature="automation",derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields,rename_all="camelCase")]
pub struct PlanEdit {
    /// Append an immutable procedure revision.
    pub record:Option<Procedure>,
    /// Pinned procedure key or empty string to clear.
    pub procedure:Option<String>,
    /// Apply the key to these weld feature IDs.
    pub welds:Option<Vec<String>>,
    /// Fabrication order. Omitted welds follow in model order.
    pub sequence:Option<Vec<String>>,
}

#[derive(Clone,Default,Deserialize,Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Plan {
    pub(super) records:BTreeMap<String,Procedure>,
    pub(super) assignments:BTreeMap<String,String>,
    pub(super) sequence:Vec<String>,
}

impl Procedure {
    fn key(&self)->Result<String,String> {
        for s in [&self.code,&self.revision] {
            if s.trim().is_empty() || s.trim()!=s || s.contains('@') || s.chars().any(char::is_control) {
                return Err("Enter a code and revision without @ or leading or trailing spaces".into());
            }
        }
        if let Some(status)=self.status.as_deref() {
            if !matches!(status,"DRAFT"|"REVIEW"|"APPROVED"|"SUPERSEDED") { return Err("Unknown record status".into()); }
        }
        if self.rate_per_hour.is_some() && self.currency.as_deref().unwrap_or("").trim().is_empty() {
            return Err("Name the currency for the supplied hourly rate".into());
        }
        for n in [self.travel_mm_min,self.density_g_cm3].into_iter().flatten() {
            if !n.is_finite() || n<=0. { return Err("Travel rate and density must be positive when supplied".into()); }
        }
        for (name, value) in [
            ("Wire feed", self.wire_feed_m_min),
            ("Wire diameter", self.wire_diameter_mm),
            ("Shielding gas flow", self.shielding_gas_l_min),
        ] {
            if value.is_some_and(|value| !value.is_finite() || value <= 0.0) {
                return Err(format!("{name} must be positive when supplied"));
            }
        }
        for n in [self.setup_min,self.allowance_percent,self.rate_per_hour].into_iter().flatten() {
            if !n.is_finite() || n<0. { return Err("Setup, allowance and cost rate must be nonnegative".into()); }
        }
        Ok(format!("{}@{}",self.code,self.revision))
    }
}

impl Plan {
    pub(super) fn load_for_job(state:&EngineState) -> Result<Self,String> {
        let Some(value)=state.history.document_block(KEY) else { return Ok(Self::default()) };
        let plan:Self=serde_json::from_value(value.clone()).map_err(|e|e.to_string())?;
        for (key,p) in &plan.records {
            if &p.key()?!=key { return Err("Mismatched procedure key".into()); }
        }
        Ok(plan)
    }

    fn load(state:&EngineState) -> Result<Self,String> {
        let plan = Self::load_for_job(state)?;
        if plan.assignments.values().any(|key|!plan.records.contains_key(key)) { return Err("Missing procedure revision".into()); }
        Ok(plan)
    }

    pub(super) fn sequence_index(&self, weld: &str) -> usize {
        self.sequence.iter().position(|id| id == weld).unwrap_or(usize::MAX)
    }

    fn apply(&mut self,ids:&BTreeSet<String>,edit:PlanEdit) -> Result<(),String> {
        if let Some(record)=edit.record {
            let key=record.key()?;
            if self.records.get(&key).is_some_and(|old|old!=&record) { return Err("Revision already exists. Give the edit a new revision".into()); }
            self.records.insert(key,record);
        }
        for welds in [&edit.sequence,&edit.welds].into_iter().flatten() {
            let mut seen=BTreeSet::new();
            for id in welds {
                if !ids.contains(id) || !seen.insert(id) { return Err(format!("Missing or repeated weld {id}")); }
            }
        }
        match (edit.procedure,edit.welds) {
            (Some(key),Some(welds)) if !welds.is_empty()=>{
                if !key.is_empty() && !self.records.contains_key(&key) { return Err("Choose an existing revision".into()); }
                for id in welds {
                    if key.is_empty() { self.assignments.remove(&id); } else { self.assignments.insert(id,key.clone()); }
                }
            }
            (None,None)=>{},
            _=>return Err("Provide a procedure and at least one weld together".into()),
        }
        if let Some(order)=edit.sequence { self.sequence=order; }
        Ok(())
    }
}

pub fn update(state:&mut EngineState,edit:PlanEdit) -> Result<Value,String> {
    let ids=state.history.features().iter().filter(|f|brep_render::brep_kernel::is_weld_type(f["type"].as_str().unwrap_or("")))
        .filter_map(|f|f["inputParams"]["id"].as_str().map(str::to_owned)).collect::<BTreeSet<_>>();
    let mut plan=Plan::load(state)?;
    if edit.record.is_some() || edit.sequence.is_some() || edit.procedure.is_some() || edit.welds.is_some() {
        if let Some(reason)=state.history.locked().or_else(||state.history.busy()) { return Err(reason.into()); }
        if state.run_pending() { return Err("Finish rebuilding before editing the fabrication plan".into()); }
        plan.apply(&ids,edit)?;
        let block=json!(plan);
        if state.history.document_block(KEY)!=Some(&block) {
            state.history.set_document_block(KEY,Some(block),None);
            state.dirty=true;
        }
    }
    let stale=plan.assignments.keys().chain(&plan.sequence).filter(|k|!ids.contains(*k)).collect::<BTreeSet<_>>();
    Ok(json!({"records":plan.records,"assignments":plan.assignments,"sequence":plan.sequence,"stale":stale}))
}

fn estimate(row:&Value,p:&Procedure) -> Value {
    let modeled=row["status"]=="MODELED";
    let resistance=matches!(row["type"].as_str(),Some("WELD.SPOT"|"WELD.RSEAM"));
    let arc=if modeled && !resistance { row["depositedLength"].as_f64().zip(p.travel_mm_min).map(|(length,rate)|length/rate) } else { None };
    let kg=if modeled && !resistance { row["volume"].as_f64().zip(p.density_g_cm3).map(|(mm3,d)|mm3*d*1e-6) } else { None };
    let allowance=kg.zip(p.allowance_percent).map(|(m,a)|m*a/100.);
    let cost=arc.zip(p.setup_min).zip(p.rate_per_hour).map(|((a,s),r)|(a+s)*r/60.);
    json!({"arcMin":arc,"setupMin":p.setup_min,"depositedKg":kg,"allowanceKg":allowance,"laborCost":cost,
        "currency":p.currency,"process":p.process,"filler":p.filler,"fillerRevision":p.filler_revision,"status":p.status})
}

pub(super) fn assignments(state: &EngineState) -> Result<BTreeMap<String, String>, String> {
    Ok(Plan::load(state)?.assignments)
}

fn cell(v:&Value)->String {
    match v {
        Value::Null=>String::new(),
        Value::String(s)=>s.clone(),
        _=>v.to_string(),
    }
}
fn quote(v:&Value)->String {
    let s=cell(v);
    let guard=if s.trim_start().starts_with(['=','+','-','@']) {"'"} else {""};
    format!("\"{guard}{}\"",s.replace('"',"\"\""))
}

pub fn schedule(state:&EngineState)->Result<Value,String> {
    state.body_readable()?;
    let mut list=state.weld_list();
    if state.history.document_block(KEY).is_none() { return Ok(list); }
    let plan=Plan::load(state)?;
    let rows=list["welds"].as_array_mut().ok_or("Missing weld schedule")?;
    rows.sort_by_key(|row| plan.sequence_index(row["id"].as_str().unwrap_or_default()));
    let stations = rows.iter().any(|row| row.get("stationRuns").is_some());
    let mut csv=String::from("Order,Weld,Kind,Status,Size,Run,Seam mm,Deposited mm,Bodies,Volume mm3,Mass,Joint solids,Prepared solids,Procedure,Process,Filler,Filler revision,Record status,Arc min,Setup min,Deposit kg,Allowance kg,Labor,Currency");
    if stations { csv.push_str(",Solved stations (mm)"); }
    csv.push_str("\r\n");
    for (i,row) in rows.iter_mut().enumerate() {
        let key=plan.assignments.get(row["id"].as_str().unwrap_or(""));
        let summary=key.and_then(|k|plan.records.get(k)).map(|p|estimate(row,p));
        row["order"]=json!(i+1);
        row["procedure"]=json!(key);
        row["estimate"]=json!(summary);
        let head=["order","id","name","status","size","run","seamLength","depositedLength","bodies","volume","mass","jointSolids","preparedSolids","procedure"];
        let tail=["process","filler","fillerRevision","status","arcMin","setupMin","depositedKg","allowanceKg","laborCost","currency"];
        let fields=head.iter().map(|k|quote(&row[*k])).chain(tail.iter().map(|k|quote(&row["estimate"][*k])));
        csv.push_str(&fields.collect::<Vec<_>>().join(","));
        if stations {
            csv.push(',');
            csv.push_str(&quote(&json!(brep_render::engine_state::weld_station_text(&row["stationRuns"]))));
        }
        csv.push_str("\r\n");
    }
    list["csv"]=json!(csv);
    Ok(list)
}

fn text_field(ui:&mut egui::Ui,label:&str,value:&mut String) {
    ui.label(label);
    crate::form::text_input(ui,value,ui.available_width().min(214.));
}
fn optional(ui:&mut egui::Ui,label:&str,field:&mut Option<String>) {
    let mut value=field.clone().unwrap_or_default();
    text_field(ui,label,&mut value);
    *field=(!value.is_empty()).then_some(value);
}
fn number(ui:&mut egui::Ui,label:&str,field:&mut Option<f64>) {
    let mut enabled=field.is_some();
    if crate::ui_kit::checkbox(ui,&mut enabled,label).changed() { *field=enabled.then_some(0.); }
    if let Some(v)=field { ui.add(egui::DragValue::new(v).range(0.0..=1e10).speed(0.1)); }
}

pub fn editor(ui:&mut egui::Ui,state:&mut EngineState,document_id:u64) {
    ui.collapsing("Procedures and fabrication order",|ui|{
        let plan=match Plan::load(state) { Ok(v)=>v,Err(e)=>{ui.label(e);return;} };
        let id=ui.id().with("shop-record");
        let mut record=ui.ctx().data_mut(|m|m.get_temp::<Procedure>(id)).unwrap_or_default();
        let mut action=None;
        ui.collapsing("New revision",|ui| {
            egui::ComboBox::from_label("Copy record").selected_text("Load draft").show_ui(ui,|ui|{
                for (key,p) in &plan.records {
                    if ui.button(key.as_str()).clicked() { record=p.clone();record.revision.clear();record.status=None; }
                }
            });
            text_field(ui,"Procedure",&mut record.code);
            text_field(ui,"Revision",&mut record.revision);
            optional(ui,"Process",&mut record.process);
            optional(ui,"Filler",&mut record.filler);
            optional(ui,"Filler revision",&mut record.filler_revision);
            optional(ui,"Author",&mut record.author);
            optional(ui,"Attachment reference",&mut record.attachment);
            egui::ComboBox::from_label("Recorded status").selected_text(record.status.as_deref().unwrap_or("Unspecified")).show_ui(ui,|ui|{
                ui.selectable_value(&mut record.status,None,"Unspecified");
                for v in ["DRAFT","REVIEW","APPROVED","SUPERSEDED"] { ui.selectable_value(&mut record.status,Some(v.into()),v); }
            });
            number(ui,"Travel mm/min",&mut record.travel_mm_min);
            number(ui,"Filler density g/cm³",&mut record.density_g_cm3);
            number(ui, "Wire feed (m/min)", &mut record.wire_feed_m_min);
            number(ui, "Wire diameter (mm)", &mut record.wire_diameter_mm);
            number(ui, "Shielding gas (L/min)", &mut record.shielding_gas_l_min);
            number(ui,"Extra allowance %",&mut record.allowance_percent);
            number(ui,"Setup min per weld",&mut record.setup_min);
            number(ui,"Labor per hour",&mut record.rate_per_hour);
            optional(ui,"Currency",&mut record.currency);
            if ui.button("Save immutable revision").clicked() {
                action=Some(PlanEdit{record:Some(record.clone()),..Default::default()});
            }
        });
        ui.ctx().data_mut(|m|m.insert_temp(id,record));
        let mut ids=state.history.features().iter().filter(|f|brep_render::brep_kernel::is_weld_type(f["type"].as_str().unwrap_or("")))
            .filter_map(|f|f["inputParams"]["id"].as_str().map(str::to_owned)).collect::<Vec<_>>();
        ids.sort_by_key(|id|plan.sequence.iter().position(|k|k==id).unwrap_or(usize::MAX));
        for (i,weld) in ids.iter().enumerate() {
            ui.push_id(weld,|ui|{
                ui.horizontal_wrapped(|ui|{
                    ui.label(format!("{}  {weld}",i+1));
                    for (label,j) in [("↑",i.checked_sub(1)),("↓",(i+1<ids.len()).then_some(i+1))] {
                        if let Some(j)=j {
                            if ui.small_button(label).clicked() {
                                let mut sequence=ids.clone();
                                sequence.swap(i,j);
                                action=Some(PlanEdit{sequence:Some(sequence),..Default::default()});
                            }
                        }
                    }
                    let old=plan.assignments.get(weld).cloned().unwrap_or_default();
                    let mut key=old.clone();
                    egui::ComboBox::from_id_salt("procedure").selected_text(if old.is_empty() {"Unassigned"} else {old.as_str()}).show_ui(ui,|ui| {
                        ui.selectable_value(&mut key,String::new(),"Unassigned");
                        for name in plan.records.keys() { ui.selectable_value(&mut key,name.clone(),name.as_str()); }
                    });
                    if key!=old { action=Some(PlanEdit{procedure:Some(key),welds:Some(vec![weld.clone()]),..Default::default()}); }
                });
            });
        }
        if let Some(edit)=action {
            if let Err(message)=update(state,edit) { state.push_notice(message); }
        }
        super::weld_qualification::editor(ui, state, document_id);
    });
}

