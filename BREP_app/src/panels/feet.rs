//! Named shop dimensions, copied by value. A template has no member references.
use brep_render::engine_state::EngineState;
use eframe::egui;
use serde::{Deserialize,Serialize};
use serde_json::{Value,json};
use std::collections::BTreeMap;

const KEY:&str="mountingFeet";
type Library=BTreeMap<String,Foot>;

#[derive(Clone,Default,PartialEq,Serialize,Deserialize)]
#[cfg_attr(feature="automation",derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields,rename_all="camelCase")]
pub struct Foot {
    pub name:String,
    pub revision:String,
    pub width:f64,
    pub height:f64,
    pub thickness:f64,
    pub pitch_x:f64,
    pub pitch_y:f64,
    pub clearance:f64,
    /// Shop size name. The diameter below is always explicit in mm.
    pub size:String,
    pub diameter:f64,
}

impl Foot {
    fn key(&self)->Result<String,String>{
        for s in [&self.name,&self.revision,&self.size] {
            if s.trim().is_empty() || s.trim()!=s || s.contains('@') || s.chars().any(char::is_control) {
                return Err("Supply a name, revision and shop size without @ or outer spaces".into());
            }
        }
        for n in [self.width,self.height,self.thickness,self.pitch_x,self.pitch_y,self.clearance,self.diameter] {
            if !n.is_finite() || n<=0. {return Err("Use positive dimensions in mm".into());}
        }
        if self.diameter<0.0002 || self.pitch_x.min(self.pitch_y)<self.diameter+self.clearance ||
            (self.width-self.pitch_x).min(self.height-self.pitch_y)<self.diameter+2.*self.clearance {
            return Err("Hole centres or plate edges are too close for the chosen size and clearance".into());
        }
        Ok(format!("{}@{}",self.name,self.revision))
    }
}

fn load(state:&EngineState)->Result<Library,String>{
    let Some(block)=state.history.document_block(KEY) else {return Ok(Library::new())};
    let records:Library=serde_json::from_value(block.clone()).map_err(|e|e.to_string())?;
    for (key,record) in &records {
        if record.key()? != *key {return Err("Invalid mounting foot key".into());}
    }
    Ok(records)
}

pub fn list(state:&EngineState)->Result<Value,String>{
    Ok(json!({"templates":load(state)?}))
}

pub fn save(state:&mut EngineState,record:Foot)->Result<Value,String>{
    if let Some(reason)=state.history.locked().or_else(||state.history.busy()) {return Err(reason.into());}
    if state.run_pending() {return Err("Wait for the current rebuild".into());}
    let mut records=load(state)?;
    let key=record.key()?;
    if let Some(existing)=records.get(&key) {
        if existing!=&record {return Err("Choose a new revision. Existing mounting feet keep their dimensions".into());}
    } else {
        records.insert(key,record);
        state.history.set_document_block(KEY,Some(json!(records)),None);
        state.dirty=true;
    }
    list(state)
}

pub fn place(state:&mut EngineState,key:&str,seat:&str,edge:&str)->Result<Value,String>{
    let library=load(state)?;
    let record=library.get(key).ok_or("Missing foot template")?;
    state.place_mounting_foot(key,&json!(record),seat,edge)
}

#[derive(Default,Clone)]
struct Panel { draft:Foot, key:String, message:String }

pub(super) fn editor(ui:&mut egui::Ui,state:&mut EngineState) {
    if state.history_has_assembly() { return; }
    ui.collapsing("Mounting feet",|ui| {
        let library=match load(state) {Ok(v)=>v,Err(e)=>{ui.label(e);return;}};
        let id=ui.id().with("mounting-feet");
        let mut panel=ui.data(|d|d.get_temp::<Panel>(id)).unwrap_or_default();
        egui::ComboBox::from_label("Template").selected_text(if panel.key.is_empty(){"Select"}else{&panel.key})
            .show_ui(ui,|ui|{
                for key in library.keys() {ui.selectable_value(&mut panel.key,key.clone(),key);}
            });
        if let Some(foot)=library.get(&panel.key) {
            ui.label(format!("{} × {} × {} mm · {} × {} pitch · 4 × {} (Ø{})",
                foot.width,foot.height,foot.thickness,foot.pitch_x,foot.pitch_y,foot.size,foot.diameter));
            ui.label("Select one rectangular seat face and one outer width edge in this part.");
            if ui.button("Place foot and Hole").clicked() {
                let selection=state.selection_value();
                let one=|key:&str|selection[key].as_array().filter(|a|a.len()==1).and_then(|a|a[0].as_str());
                panel.message=match (one("faces"),one("edges")) {
                    (Some(seat),Some(edge))=>match place(state,&panel.key,seat,edge) {
                        Ok(v)=>format!("Placed {} and {} · {:.3} mm³ net",v["plate"].as_str().unwrap_or_default(),
                            v["hole"].as_str().unwrap_or_default(),v["netVolumeMm3"].as_f64().unwrap_or_default()),
                        Err(e)=>e,
                    },
                    _=>"Select a seat and width edge".into(),
                };
            }
        }
        ui.collapsing("New template revision",|ui|{
            let f=&mut panel.draft;
            if let Some(source)=library.get(&panel.key) {
                if ui.button("Copy selected dimensions").clicked() { *f=source.clone(); f.revision.clear(); }
            }
            for (label,text) in [("Name",&mut f.name),("Revision",&mut f.revision),("Shop size",&mut f.size)] {
                ui.label(label);
                ui.text_edit_singleline(text);
            }
            for (label,value) in [("Width",&mut f.width),("Height",&mut f.height),("Thickness",&mut f.thickness),
                ("Pitch X",&mut f.pitch_x),("Pitch Y",&mut f.pitch_y),("Clearance",&mut f.clearance),("Diameter",&mut f.diameter)] {
                ui.horizontal(|ui|{ ui.label(label);ui.add(egui::DragValue::new(value).speed(0.1).suffix(" mm")); });
            }
            if ui.button("Save template").clicked() {
                panel.message=match save(state,f.clone()) {
                    Ok(_)=>{panel.key=f.key().unwrap_or_default();"Saved".into()},
                    Err(e)=>e,
                };
            }
        });
        if !panel.message.is_empty() {ui.label(&panel.message);}
        ui.data_mut(|d|d.insert_temp(id,panel));
    });
}
