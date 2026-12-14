//! Weld path review, using the setup's resolved coordinate system.
use super::*;
use crate::document::cam::WeldPath;
use brep_cam::{post::weld::{self as post, Event, Review}, weld::{Angles,Joint}};
use brep_render::style::{FieldKind, FormField};

use brep_cam::weld::sequence::{Ordering,Sequence,Source,Strategy,plan_sequence};

use brep_cam::weld::layers::{self,LayerReview,Guide,Technique};

pub enum WeldReview { Single(Review), Multiple(Sequence), Layers(LayerReview) }

impl WeldReview {
    pub fn text(&self) -> Result<String,String> {
        let error = "weld review round trip failed";
        match self {
            Self::Single(r) => {
                let text = r.text();
                if post::parse(&text)?!=*r { return Err(error.into()); }
                Ok(text)
            }
            Self::Layers(r) => {
                let text = r.text();
                if post::parse_layers(&text)?!=*r { return Err(error.into()); }
                Ok(text)
            }
            Self::Multiple(s) => {
                let text = s.text();
                if post::parse_sequence(&text)?!=*s { return Err(error.into()); }
                Ok(text)
            }
        }
    }

    fn sequence(&self) -> Option<&Sequence> {
        match self {
            Self::Multiple(s) => Some(s),
            Self::Layers(r) => Some(&r.sequence),
            Self::Single(_) => None,
        }
    }

    fn events(&self) -> Vec<&Event> {
        match self {
            Self::Single(r) => r.events.iter().collect(),
            Self::Multiple(s)|Self::Layers(LayerReview{sequence:s,..}) => s.segments.iter().flat_map(|r| &r.review.events).collect(),
        }
    }

    pub fn summary(&self) -> Value {
        match self {
            Self::Single(r) => json!({"events":r.events.len(),"arc":r.arc.is_some()}),
            Self::Multiple(s)|Self::Layers(LayerReview{sequence:s,..}) => {
                let (root,air) = s.distances();
                let mut summary = json!({"events":self.events().len(),"arc":s.segments.iter().any(|r|r.review.arc.is_some()),
                    "sourceFingerprint":s.fingerprint,"depositedMm":root,"airMm":air,
                    "runIds":s.segments.iter().map(|r|&r.key).collect::<Vec<_>>()});
                if let Self::Layers(r) = self { summary["tipMm"]=json!(r.tip_distance()); }
                summary
            }
        }
    }
}

fn indices<T:std::str::FromStr>(s:&str) -> Result<Vec<T>,String> {
    if s.trim().is_empty() { return Ok(Vec::new()); }
    s.split(',').map(|v|v.trim().parse().map_err(|_| "Use comma-separated run numbers".into())).collect()
}

pub fn review_weld(state:&EngineState, doc:&CamDocument, id:&str, path:&WeldPath) -> Result<(WeldReview,RigidTransform),String> {
    if state.run_pending() { return Err("Waiting for model regeneration".into()); }
    let setup = doc.setup(id).ok_or("Select a CAM setup")?;
    let frame = setup_frame(state,doc,id)?.transform()?;
    if frame != setup.model_to_machine { return Err("Reopen the setup to resolve its changed frame".into()); }
    let runs = state.fitted_fillet_runs();
    let id_of_weld = runs.iter().find(|r|r.bead==path.weld).map(|r|r.joint.id.as_str()).unwrap_or(&path.weld);
    let angles = Angles { work_deg:path.work_deg,travel_deg:path.travel_deg,reverse:path.reverse,ctwd:path.ctwd };
    let technique = path.technique.unwrap_or_default();
    if technique==Technique::default() && path.run_order.is_empty() && path.locked.is_empty() && path.procedure.is_empty()
        && path.source_fingerprint.is_empty() && path.strategy.unwrap_or_default()==Strategy::Natural {
        if let Some(source) = state.fitted_fillets().iter().find(|j| j.id==id_of_weld) {
            let joint = Joint::from_fillet(source,&frame)?;
            return Ok((WeldReview::Single(post::plan(id,&joint,angles,path.speed,path.clearance)?),frame.inverse()));
        }
    }
    let sources = runs.iter().filter(|r|r.joint.id==id_of_weld)
        .map(|r|Source::fitted(r,&frame)).collect::<Result<Vec<_>,_>>()?;
    let fill = state.groove_fill(id_of_weld);
    if sources.is_empty() && fill.is_none() {
        return Err(state.weld_path_limit(id_of_weld).unwrap_or(
            "Pick a verified single seam, fitted chain or flush groove with every support and bead present").into());
    }
    let order = Ordering {strategy:path.strategy.unwrap_or_default(),manual:indices(&path.run_order)?,locked:indices(&path.locked)?};
    let procedure = if path.procedure.is_empty() { "UNSPECIFIED" } else { &path.procedure };
    let review = if fill.is_some() || technique!=Technique::default() {
        let guides = match fill {
            Some(fill) => layers::groove(fill,&frame,technique)?,
            None => sources.into_iter().map(|s|Guide::fillet(s,technique)).collect::<Result<Vec<_>,_>>()?,
        };
        WeldReview::Layers(layers::plan_layers(id,&guides,&order,procedure,angles,path.speed,path.clearance,technique)?)
    } else {
        WeldReview::Multiple(plan_sequence(id,&sources,&order,procedure,angles,path.speed,path.clearance)?)
    };
    if !path.source_fingerprint.is_empty() && review.sequence().is_some_and(|s|path.source_fingerprint!=s.fingerprint) {
        return Err("Joint geometry changed. Reset the run selection and review the new order.".into());
    }
    Ok((review,frame.inverse()))
}

fn overlay(events:&[&Event], to_model:&RigidTransform, station:usize) -> Value {
    let mut positions = Vec::<f64>::new();
    let mut colors = Vec::<f32>::new();
    let mut line = |a:Point3,b:Point3,c:[f32;3]| {
        for p in [a,b] {
            let p = to_model.apply_point(p);
            positions.extend([p.x,p.y,p.z]);
            colors.extend(c);
        }
    };
    let mut previous = None;
    for (i,&event) in events.iter().enumerate() {
        let pose = match event {
            Event::Approach(p)|Event::Deposit(p)|Event::Retract(p) => *p,
            _ => continue,
        };
        if let Some(last) = previous {
            let last:brep_cam::weld::Pose = last;
            if matches!(event,Event::Deposit(_)) {
                line(last.root,pose.root,[1.,0.5,0.1]);
                line(last.tip,pose.tip,[0.1,0.9,0.6]);
            } else {
                line(last.tip,pose.tip,[0.5,0.6,0.9]);
            }
        }
        if i==station || (i+1==station && matches!(events.get(station),Some(Event::On|Event::Off))) {
            line(pose.root,pose.tip,[0.2,0.6,1.]);
            for (v,c) in [(pose.x,[1.,0.2,0.1]),(pose.z.cross(pose.x),[0.2,1.,0.3]),(pose.z,[0.2,0.4,1.])] {
                line(pose.tip,pose.tip.add(v.scale(4.)),c);
            }
        }
        previous = Some(pose);
    }
    json!({"name":"cam-weld","renderOrder":6,"lines":{"positions":positions,"colors":colors}})
}

impl CamPanel {
    fn close_weld(&mut self, state:&mut EngineState) {
        if state.ref_select_field().is_some_and(|f|f.target==RefSelectTarget::Cam &&
            f.path.first().is_some_and(|key|key=="weldPaths")) { state.cancel_ref_select(); }
        self.weld_setup=None;
        self.weld_overlay=None;
        self.weld_station=0;
    }

    pub(super) fn show_weld(&mut self,ui:&mut egui::Ui,state:&mut EngineState,doc:&CamDocument,id:&str) {
        if ui.button("Close preview").clicked() || ui.input(|i|i.key_pressed(egui::Key::Escape)) {
            self.close_weld(state);
            self.push_overlay(state,doc,Some(id.into()));
            return;
        }
        let path = doc.weld_paths.get(id).cloned().unwrap_or_else(|| WeldPath {
            weld:state.selected_feature().unwrap_or_default().to_owned(),..Default::default()
        });
        let mut params = json!(path);
        params["strategy"]=json!(path.strategy.unwrap_or_default());
        params["procedure"]=json!(path.procedure);
        params["runOrder"]=json!(path.run_order);
        params["locked"]=json!(path.locked);
        let field = |key:&str,label:&str,kind| FormField {
            path:vec![key.into()],label:label.into(),group:"Torch".into(),kind
        };
        let scalar = |key,label| field(key,label,FieldKind::Scalar {step:0.5});
        params["technique"]=json!(path.technique.unwrap_or_default());
        let technique = |key:&str,label:&str,kind| FormField {
            path:vec!["technique".into(),key.into()],label:label.into(),group:"Layer and weave".into(),kind
        };
        let fields = [
            field("weld","Weld bead",FieldKind::Reference {filter:vec!["SOLID".into()],multiple:false}),
            field("reverse","Reverse travel",FieldKind::Bool),
            field("procedure","Procedure ID",FieldKind::Text {read_only:false}),
            field("strategy","Sequence",FieldKind::Enum {
                variants:["Natural","Skip","Backstep"].map(String::from).to_vec(),labels:vec![] }),
            field("runOrder","Run order (1, -3, 2)",FieldKind::Text {read_only:false}),
            field("locked","Locked positions",FieldKind::Text {read_only:false}),
            scalar("workDeg","Work offset (°)"),scalar("travelDeg","Push (+) or drag (−) °"),
            scalar("ctwd","Contact tip distance (mm)"),scalar("speed","Travel (mm/s)"),
            scalar("clearance","Approach and retract (mm)"),
            technique("layers","Groove layers (0 = one)",FieldKind::Scalar {step:1.}),
            technique("height","Height offset (mm)",FieldKind::Scalar {step:0.1}),
            technique("lateral","Lateral offset (mm)",FieldKind::Scalar {step:0.1}),
            technique("weave","Pattern",FieldKind::Enum {
                variants:["Straight","Triangle","Zigzag","Circle"].map(String::from).to_vec(),labels:vec![] }),
            technique("width","Total width (mm)",FieldKind::Scalar {step:0.1}),
            technique("hz","Frequency (Hz)",FieldKind::Scalar {step:0.1}),
            technique("dwell","Side dwell (s)",FieldKind::Scalar {step:0.01}),
        ];
        self.weld_overlay = None;
        ui.label("Offline review only. Clearance and machine reach are unverified.");
        let mut fingerprint = None;
        match review_weld(state,doc,id,&path) {
            Ok((review,transform)) => {
                let events = review.events();
                self.weld_station = self.weld_station.min(events.len()-1);
                ui.add(egui::Slider::new(&mut self.weld_station,0..=events.len()-1).text("Event"));
                if let WeldReview::Layers(r) = &review {
                    ui.label(format!("Tip travel on weld · {:.2} mm",r.tip_distance()));
                }
                if let Some(s) = review.sequence() {
                    let (root,air) = s.distances();
                    fingerprint = Some(s.fingerprint.clone());
                    ui.label(format!("{} runs · {root:.2} mm deposited · {air:.2} mm air",s.segments.len()));
                    let mut index = self.weld_station;
                    for run in &s.segments {
                        if index < run.review.events.len() {
                            ui.label(format!("{} · {} · {}",run.key,run.bead,if run.reverse {"Reverse"} else {"Forward"}));
                            break;
                        }
                        index -= run.review.events.len();
                    }
                }
                self.weld_overlay = Some(overlay(&events,&transform,self.weld_station));
                if ui.button("Copy review text").clicked() {
                    match review.text() {
                        Ok(text) => ui.ctx().copy_text(text),
                        Err(e) => self.refuse(state,e),
                    }
                }
            }
            Err(why) => { ui.label(why); }
        }
        if !path.source_fingerprint.is_empty() && ui.button("Reset run selection").clicked() {
            let mut edited = doc.clone();
            edited.weld_paths.insert(id.into(),WeldPath {source_fingerprint:String::new(),
                run_order:String::new(),locked:String::new(),strategy:None,..path.clone()});
            write_cam_document(state,&edited,None);
            self.weld_overlay=None;
            self.push_overlay(state,doc,Some(id.into()));
            return;
        }
        let pick = state.ref_select_field().filter(|f| f.target==RefSelectTarget::Cam && f.subject==id
            && f.path.first().is_some_and(|v|v=="weldPaths"));
        let picking = pick.as_ref().map(|f|crate::form::ActivePick {path:&fields[0].path,names:&f.names});
        if picking.is_some() { state.ref_select_claim(); }
        let spec = FormViewSpec {
            title:"Weld Path",subtitle:Some(id),fields:&fields,hidden:None,help:None,banner:None,
            trailing:None,exit_label:"Return to tree",extra:None,rollback:false,hits_prefix:"cam:",
            read_only:None,picking,
        };
        let out = form_view(ui,&spec,&mut params,Some(&mut self.hits));
        if out.changed || out.ref_activate.is_some() {
            if let Some(n) = params["technique"]["layers"].as_f64() {
                if n.fract()==0. && (0.0..=128.0).contains(&n) { params["technique"]["layers"]=json!(n as u32); }
                else { self.refuse(state,"Choose a whole layer count up to 128".into()); return; }
            }
            match serde_json::from_value::<WeldPath>(params) {
                Ok(mut next) => {
                    if next.technique.unwrap_or_default()==Technique::default() {next.technique=None;}
                    if next.technique!=path.technique {
                        next.source_fingerprint.clear();
                    } else if next.weld==path.weld {
                        if let Some(fp) = fingerprint { next.source_fingerprint = fp; }
                    }
                    let mut edited = doc.clone();
                    edited.weld_paths.insert(id.into(),next);
                    write_cam_document(state,&edited,Some(&format!("weld-path:{id}")));
                }
                Err(e) => self.refuse(state,e.to_string()),
            }
            self.weld_overlay = None;
        }
        if out.ref_activate.is_some() {
            state.begin_ref_select_for_cam(id,vec!["weldPaths".into(),id.into(),"weld".into()],
                "Fillet bead".into(),vec!["SOLID".into()],false,vec![]);
            state.ref_select_claim();
        }
        if let Some(index) = out.pick_remove { state.ref_select_remove(index); }
        if out.pick_done && !out.exit_clicked { state.finish_ref_select(); }
        if out.exit_clicked {
            self.close_weld(state);
        }
        self.push_overlay(state,doc,Some(id.into()));
    }
}

