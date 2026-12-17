//! Staged company section editor shared by FRAME and Create members.
//! The draft lives outside history until the entire section resolves.
use crate::ui_kit::Button;
use brep_render::{brep_kernel::feature_pipeline::frame_section::{Section,Shape,Units,Datum},
    engine_state::EngineState,style::{FieldKind,FormField}};
use eframe::egui;
use serde_json::Value;

#[derive(Clone)]
struct Draft {
    record:Section,
    import:String,
    message:String,
}

impl Draft {
    fn new(text:&str) -> Self {
        Self {record:Section::parse(text).unwrap_or_else(|_|Section {
            version:1,code:String::new(),revision:String::new(),source:String::new(),material:String::new(),
            shape:Shape::Box {width:30.,height:20.,radius:0.,wall:None},units:Units::Millimetres,datums:Vec::new()
        }),import:text.into(),message:String::new()}
    }
}

fn number(ui:&mut egui::Ui,label:&str,value:&mut f64) {
    ui.horizontal(|ui| {
        ui.label(label);
        ui.add(egui::DragValue::new(value).speed(0.1).max_decimals(7));
    });
}

fn name(ui:&mut egui::Ui,label:&str,value:&mut String) {
    ui.label(label);
    crate::form::text_input(ui,value,ui.available_width().min(215.));
}

fn pair(ui:&mut egui::Ui,p:&mut [f64;2]) {
    for (label,v) in ["X ","Y "].into_iter().zip(p) {
        ui.add(egui::DragValue::new(v).prefix(label).speed(0.1).max_decimals(7));
    }
}

fn ring(ui:&mut egui::Ui,points:&mut Vec<[f64;2]>) {
    let mut remove=None;
    for (i,p) in points.iter_mut().enumerate() {
        ui.horizontal_wrapped(|ui| {
            ui.label((i+1).to_string());
            pair(ui,p);
            if ui.small_button("Remove").clicked() { remove=Some(i); }
        });
    }
    if let Some(i)=remove { points.remove(i); }
    if ui.button("Add vertex").clicked() { points.push([0.;2]); }
}

fn edit_shape(ui:&mut egui::Ui,record:&mut Section) {
    name(ui,"Stock code",&mut record.code);
    name(ui,"Revision",&mut record.revision);
    name(ui,"Material",&mut record.material);
    name(ui,"Source",&mut record.source);
    let mut unit=match record.units {Units::Millimetres=>"mm",Units::Inches=>"in"};
    egui::ComboBox::from_label("Input units").selected_text(unit).show_ui(ui,|ui| {
        for item in ["mm","in"] { ui.selectable_value(&mut unit,item,item); }
    });
    record.units=if unit=="mm" {Units::Millimetres} else {Units::Inches};
    ui.small("Units apply to the entered values without converting them.");
    let original=match record.shape { Shape::Box{..}=>"Box",Shape::Round{..}=>"Round",Shape::Polygon{..}=>"Polygon" };
    let mut kind=original;
    egui::ComboBox::from_label("Shape").selected_text(kind).show_ui(ui,|ui| {
        for item in ["Box","Round","Polygon"] { ui.selectable_value(&mut kind,item,item); }
    });
    if kind!=original {
        record.shape=match kind {
            "Box"=>Shape::Box{width:30.,height:20.,radius:0.,wall:None},
            "Round"=>Shape::Round{diameter:20.,bore:0.},
            _=>Shape::Polygon{outer:vec![[0.,0.],[30.,0.],[30.,20.],[0.,20.]],holes:vec![]},
        };
    }
    match &mut record.shape {
        Shape::Box{width,height,radius,wall}=>{
            number(ui,"Width",width);
            number(ui,"Height",height);
            number(ui,"Outside radius",radius);
            let mut hollow=wall.is_some();
            if crate::ui_kit::checkbox(ui,&mut hollow,"Hollow").changed() { *wall=hollow.then_some(1.); }
            if let Some(t)=wall { number(ui,"Wall",t); }
        }
        Shape::Round{diameter,bore}=>{
            number(ui,"Diameter",diameter);
            number(ui,"Bore diameter",bore);
        }
        Shape::Polygon{outer,holes}=>{
            ui.collapsing("Outer vertices",|ui|ring(ui,outer));
            let mut remove=None;
            for (i,h) in holes.iter_mut().enumerate() {
                ui.collapsing(format!("Hole {}",i+1),|ui| {
                    ring(ui,h);
                    if ui.button("Delete hole").clicked() { remove=Some(i); }
                });
            }
            if let Some(i)=remove { holes.remove(i); }
            if ui.button("Add hole").clicked() { holes.push(vec![]); }
        }
    }
    ui.label("Insertion datums");
    let mut remove=None;
    for (i,d) in record.datums.iter_mut().enumerate() {
        ui.push_id(i,|ui| {
            crate::form::text_input(ui,&mut d.name,ui.available_width().min(215.));
            ui.horizontal_wrapped(|ui| {
                pair(ui,&mut d.point);
                if ui.small_button("Remove").clicked() { remove=Some(i); }
            });
        });
    }
    if let Some(i)=remove { record.datums.remove(i); }
    if ui.button("Add datum").clicked() { record.datums.push(Datum{name:String::new(),point:[0.;2]}); }
}

/// Reuse a document definition by value. Editing a copy never silently
/// redefines an already issued member in another part.
pub fn editor(ui:&mut egui::Ui,state:&EngineState,params:&mut Value,fields:&mut Vec<FormField>,id:&str) -> bool {
    if params["profile"]!="COMPANY" { return false; }
    let data=params["sectionData"].as_str().unwrap_or_default().to_owned();
    let key=ui.id().with(("company-section",id,&data));
    let mut accepted=None;
    ui.add_enabled_ui(state.history.locked().is_none(),|ui| {
        ui.collapsing("Company section editor",|ui| {
            let mut draft=ui.ctx().data_mut(|m|m.get_temp::<Draft>(key)).unwrap_or_else(||Draft::new(&data));
            egui::ScrollArea::vertical().id_salt("stock-scroll").max_height(340.).show(ui,|ui| {
                egui::ComboBox::from_label("From document").selected_text("Load a copy").show_ui(ui,|ui| {
                    let mut seen=std::collections::BTreeSet::new();
                    for f in state.history.features() {
                        let p=&f["inputParams"];
                        let src=match f["type"].as_str() {
                            Some("FRAME")=>p,
                            Some("FRAME_LAYOUT")=>&p["section"],
                            _=>continue,
                        };
                        let Some(text)=src["sectionData"].as_str() else { continue };
                        if src["profile"]!="COMPANY" || !seen.insert(text) { continue; }
                        if let Ok(s)=Section::parse(text) {
                            if ui.button(format!("{} [{}] · {}",s.code,s.revision,p["id"])).clicked() {
                                draft=Draft::new(text);
                            }
                        }
                    }
                });
                ui.collapsing("Import JSON",|ui| {
                    ui.add(egui::TextEdit::multiline(&mut draft.import).desired_rows(4).desired_width(f32::INFINITY));
                    if ui.button("Load draft").clicked() {
                        match Section::parse(&draft.import) {
                            Ok(section)=>{ draft.record=section; draft.message.clear(); }
                            Err(e)=>draft.message=e,
                        }
                    }
                    if !draft.message.is_empty() { ui.label(&draft.message); }
                });
                edit_shape(ui,&mut draft.record);
                match draft.record.resolve() {
                    Err(e)=>{ui.label(e);}
                    Ok(s)=>{
                        ui.label(format!("{:.3} × {:.3} mm · {:.4} mm²",s.size[0],s.size[1],s.area));
                        if ui.button("Copy section JSON").clicked() {
                            ui.ctx().copy_text(serde_json::json!(draft.record).to_string());
                        }
                        if ui.add(Button::primary("Apply section")).clicked() {
                            accepted=Some(serde_json::json!(draft.record).to_string());
                        }
                    }
                }
                if ui.button("Reset draft").clicked() { draft=Draft::new(&data); }
            });
            ui.ctx().data_mut(|m|m.insert_temp(key,draft));
        });
    });
    let changed=accepted.is_some();
    if let Some(text)=accepted {
        params["sectionData"]=Value::String(text);
    }
    let mut variants=vec!["Center".to_string(),"Centroid".to_string()];
    if let Ok(section)=Section::parse(params["sectionData"].as_str().unwrap_or_default()) {
        ui.label(format!("{} [{}]",section.code,section.revision));
        variants.extend(section.datums.into_iter().map(|d|d.name));
    }
    if changed && !variants.iter().any(|v|params["insertion"]==*v) { params["insertion"]="Center".into(); }
    fields.retain(|field|field.path!=["sectionData"]);
    if let Some(field)=fields.iter_mut().find(|field|field.path==["insertion"]) {
        field.kind=FieldKind::Enum{variants,labels:vec![]};
    }
    changed
}
