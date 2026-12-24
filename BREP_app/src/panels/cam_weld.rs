//! Weld path review, using the setup's resolved coordinate system.
use super::*;
use crate::document::cam::{GrooveOpening, WeldPath};
use brep_cam::{post::weld::{self as post, Event, Review}, weld::{Angles,Joint}};
use brep_render::{brep_kernel::feature_pipeline::CircumferentialGroove, style::{FieldKind, FormField}};

use brep_cam::weld::sequence::{GravityStation, Ordering, PipeRotation, Sequence, Source, Strategy, WorkpieceMotion, WorkpieceReview, plan_pipe, plan_sequence};

use brep_cam::weld::layers::{self,LayerReview,Guide,PipeLayers,Technique};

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

    pub(super) fn sequence(&self) -> Option<&Sequence> {
        match self {
            Self::Multiple(s) => Some(s),
            Self::Layers(r) => Some(&r.sequence),
            Self::Single(_) => None,
        }
    }

    pub(super) fn pipe_layers(&self) -> Option<&PipeLayers> {
        match self {
            Self::Layers(review) => review.pipe_layers.as_ref(),
            _ => None,
        }
    }

    pub(super) fn events(&self) -> Vec<&Event> {
        match self {
            Self::Single(r) => r.events.iter().collect(),
            Self::Multiple(s)|Self::Layers(LayerReview{sequence:s,..}) => s.segments.iter().flat_map(|r| &r.review.events).collect(),
        }
    }

    pub(super) fn rotated_events(&self) -> Result<Option<Vec<Event>>, String> {
        match self {
            Self::Single(_) => Ok(None),
            Self::Multiple(sequence) => sequence.rotated_pipe_events(),
            Self::Layers(review) => review.rotated_pipe_events(),
        }
    }

    pub(super) fn overlay(&self, to_model: &RigidTransform, station: usize) -> Result<Value, String> {
        let material = self.events();
        if let Some(physical) = self.rotated_events()? {
            let events = physical.iter().collect::<Vec<_>>();
            let material_tick = self.pipe_rotation_at(station).and_then(|rotation| {
                let event = material.get(station)?;
                let (Event::Approach(pose) | Event::Deposit(pose) | Event::Retract(pose)) = event else { return None; };
                let radial = pose.root.sub(rotation.centre);
                let outward = radial.sub(rotation.axis.scale(radial.dot(rotation.axis))).normalized()?;
                Some([pose.root, pose.root.add(outward.scale(4.0))])
            });
            Ok(overlay(&events, to_model, station, material_tick))
        } else {
            Ok(overlay(&material, to_model, station, None))
        }
    }

    fn pipe_rotation_at(&self, mut event: usize) -> Option<PipeRotation> {
        let sequence = self.sequence()?;
        if let Some(pipe) = self.pipe_layers() {
            for (segment, pass) in sequence.segments.iter().zip(&pipe.passes) {
                if event < segment.review.events.len() { return pass.rotation; }
                event -= segment.review.events.len();
            }
            None
        } else {
            sequence.workpiece?.rotation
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
                if let Self::Layers(r) = self {
                    summary["tipMm"] = json!(r.tip_distance());
                    if let Some(pipe_layers) = &r.pipe_layers {
                        summary["pipeLayers"] = json!(pipe_layers);
                    }
                }
                if let Some(workpiece) = s.workpiece { summary["workpiece"] = json!(workpiece); }
                summary
            }
        }
    }
}

pub(super) fn workpiece_motion_label(motion: WorkpieceMotion) -> &'static str {
    match motion {
        WorkpieceMotion::FixedPipe => "Fixed pipe · torch travels around the joint",
        WorkpieceMotion::RotatedPipe => "Rotated pipe · torch stays at the crown",
    }
}

pub(super) fn pipe_rotation_label(rotation: PipeRotation) -> String {
    format!("Pipe index {:+.1}° · sweep {:+.1}° · {:+.1}°/s", rotation.index_deg, rotation.sweep_deg, rotation.rate_deg_sec)
}

fn show_workpiece_heading(ui: &mut egui::Ui, workpiece: &WorkpieceReview) {
    ui.label(workpiece_motion_label(workpiece.motion));
    ui.label("Torch angle to gravity (model −Z)");
    if let Some(rotation) = workpiece.rotation {
        ui.label(pipe_rotation_label(rotation));
    }
}

fn gravity_station_label(station: GravityStation) -> String {
    let label = format!("{}° travel · {:.1}° to gravity", station.travel_deg, station.torch_to_gravity_deg);
    match station.workpiece_deg {
        Some(angle) => format!("{label} · {angle:+.1}° pipe"),
        None => label,
    }
}

pub(super) fn show_workpiece(ui: &mut egui::Ui, workpiece: &WorkpieceReview) {
    show_workpiece_heading(ui, workpiece);
    for station in workpiece.stations {
        ui.label(gravity_station_label(station));
    }
}

pub(super) fn workpiece_station_picker(
    ui: &mut egui::Ui, sequence: &Sequence, station_index: &mut usize,
    prefix: &str, hits: &mut std::collections::HashMap<String, egui::Rect>,
) {
    let (Some(workpiece), Some(indices)) = (sequence.workpiece, sequence.workpiece_station_events()) else { return; };
    show_workpiece_heading(ui, &workpiece);
    if workpiece.rotation.is_some() {
        ui.label("Orange tick · material station on the reference circle");
    }
    for (station, event) in workpiece.stations.into_iter().zip(indices) {
        let button = ui.selectable_label(*station_index == event, gravity_station_label(station));
        let visible = button.rect.intersect(ui.clip_rect());
        if visible.is_positive() {
            hits.insert(format!("{prefix}:station:{}", station.travel_deg), visible);
        }
        if button.clicked() { *station_index = event; }
    }
}

fn indices<T:std::str::FromStr>(s:&str) -> Result<Vec<T>,String> {
    if s.trim().is_empty() { return Ok(Vec::new()); }
    s.split(',').map(|v|v.trim().parse().map_err(|_| "Use comma-separated run numbers".into())).collect()
}

pub(super) fn resolved_frame(state:&EngineState, doc:&CamDocument, id:&str) -> Result<RigidTransform,String> {
    if state.run_pending() { return Err("Waiting for model regeneration".into()); }
    let setup = doc.setup(id).ok_or("Select a CAM setup")?;
    let frame = setup_frame(state,doc,id)?.transform()?;
    if frame != setup.model_to_machine { return Err("Reopen the setup to resolve its changed frame".into()); }
    Ok(frame)
}

pub fn review_weld(state:&EngineState, doc:&CamDocument, id:&str, path:&WeldPath) -> Result<(WeldReview,RigidTransform),String> {
    let frame = resolved_frame(state,doc,id)?;
    let review = review_in_frame(state,id,path,&frame)?;
    Ok((review,frame.inverse()))
}

fn incompatible_pipe_technique(path: &WeldPath) -> bool {
    let technique = path.technique.unwrap_or_default();
    if technique.layers > 1 {
        (Technique { layers: 0, height: 0.0, lateral: 0.0, ..technique }) != Technique::default()
    } else {
        technique.layers > 1 || (Technique { layers: 0, ..technique }) != Technique::default()
    }
}

fn has_circumferential_order(path: &WeldPath) -> bool {
    path.groove_opening.is_some() || !path.run_order.is_empty() || !path.locked.is_empty()
        || path.strategy.unwrap_or_default() != Strategy::Natural
}

pub(super) fn pipe_layer_picker(
    ui: &mut egui::Ui, review: &WeldReview, station: &mut usize, prefix: &str,
    hits: &mut std::collections::HashMap<String, egui::Rect>,
) {
    let WeldReview::Layers(review) = review else { return; };
    let Some(pipe) = &review.pipe_layers else { return; };
    let mut first = 0;
    let starts = review.sequence.segments.iter().map(|segment| {
        let start = first;
        first += segment.review.events.len();
        start
    }).collect::<Vec<_>>();
    let mut active = starts.partition_point(|start| *start <= *station).saturating_sub(1);
    let label = |index: usize| format!("Layer {} of {}", index + 1, pipe.passes.len());
    let combo = egui::ComboBox::from_id_salt((prefix, "pipe-layer"))
        .selected_text(label(active))
        .show_ui(ui, |ui| {
            for (index, &start) in starts.iter().enumerate() {
                let button = ui.selectable_label(index == active, label(index));
                let visible = button.rect.intersect(ui.clip_rect());
                if visible.is_positive() {
                    hits.insert(format!("{prefix}:pipe-layer:{}", index + 1), visible);
                }
                if button.clicked() {
                    active = index;
                    *station = start + 1;
                }
            }
        });
    let visible = combo.response.rect.intersect(ui.clip_rect());
    if visible.is_positive() { hits.insert(format!("{prefix}:pipe-layers"), visible); }
    let pass = &pipe.passes[active];
    let start = starts[active];
    ui.label(workpiece_motion_label(pipe.motion));
    ui.label(format!("Radius {:.2} mm · height {:.2} mm · length {:.2} mm", pass.radius_mm, pass.height_mm, pass.length_mm));
    if let Some(rotation) = pass.rotation {
        ui.label(pipe_rotation_label(rotation));
        ui.label("Orange tick · material station on the reference circle");
    }
    if let Some(indices) = review.sequence.segments[active].pipe_station_events() {
        ui.label("Torch angle to gravity (model −Z)");
        for (reading, index) in pass.stations.into_iter().zip(indices) {
            let event = start + index;
            let button = ui.selectable_label(*station == event, gravity_station_label(reading));
            let visible = button.rect.intersect(ui.clip_rect());
            if visible.is_positive() {
                hits.insert(format!("{prefix}:pipe-layer-station:{}", reading.travel_deg), visible);
            }
            if button.clicked() { *station = event; }
        }
    }
}

fn review_circumferential(
    groove: &CircumferentialGroove,
    setup: &str,
    path: &WeldPath,
    frame: &RigidTransform,
) -> Result<WeldReview, String> {
    if has_circumferential_order(path) {
        return Err("Circumferential V review follows natural root-to-cap order. Clear opening and run order settings".into());
    }
    let source = Source::circumferential(groove, frame)?;
    let angles = Angles { work_deg: path.work_deg, travel_deg: path.travel_deg, reverse: path.reverse, ctwd: path.ctwd };
    let procedure = if path.procedure.is_empty() { "UNSPECIFIED" } else { &path.procedure };
    // Setup coordinates can rotate independently of the model's down direction.
    let gravity = frame.apply_vector(Point3::Z.scale(-1.0));
    let technique = path.technique.unwrap_or_default();
    let motion = path.pipe_motion.unwrap_or_default();
    let review = if technique.layers > 1 {
        WeldReview::Layers(layers::plan_pipe_layers(setup, &source, procedure, angles, path.speed, path.clearance, gravity, motion, technique)?)
    } else {
        if (Technique { layers: 0, ..technique }) != Technique::default() {
            return Err("Circumferential height and axial offsets require layers. Clear weave and offset settings for one stringer pass".into());
        }
        WeldReview::Multiple(plan_pipe(setup, &source, procedure, angles, path.speed, path.clearance, gravity, motion)?)
    };
    if !path.source_fingerprint.is_empty() && review.sequence().is_some_and(|s| path.source_fingerprint != s.fingerprint) {
        return Err("Joint geometry changed or pipe motion or layer settings were updated. Reset the run selection and review the new path.".into());
    }
    Ok(review)
}

pub(super) fn review_in_frame(state:&EngineState, id:&str, path:&WeldPath, frame:&RigidTransform) -> Result<WeldReview,String> {
    if let Some(groove) = state.circumferential_groove(&path.weld) {
        return review_circumferential(groove, id, path, frame)
            .map_err(|reason| format!("{}: {reason}", path.weld));
    }
    if path.pipe_motion.is_some() {
        let reason = state.weld_path_limit(&path.weld).unwrap_or("Pipe motion needs a verified circumferential V bead");
        return Err(format!("{}: {reason}", path.weld));
    }
    let opening = match (state.double_groove_fill(&path.weld), path.groove_opening) {
        (Some(pair), Some(side)) => Some((pair, side)),
        (Some(_), None) => return Err(format!("{}: choose one double-groove opening in Weld Path", path.weld)),
        (None, Some(_)) => return Err(format!("{}: {}", path.weld, state.weld_path_limit(&path.weld)
            .unwrap_or("Clear the groove opening. This weld has no verified double-groove pair"))),
        (None, None) => None,
    };
    let runs = state.fitted_fillet_runs();
    let id_of_weld = runs.iter().find(|r|r.bead==path.weld).map(|r|r.joint.id.as_str()).unwrap_or(&path.weld);
    let angles = Angles { work_deg:path.work_deg,travel_deg:path.travel_deg,reverse:path.reverse,ctwd:path.ctwd };
    let technique = path.technique.unwrap_or_default();
    if technique==Technique::default() && path.run_order.is_empty() && path.locked.is_empty() && path.procedure.is_empty()
        && path.source_fingerprint.is_empty() && path.strategy.unwrap_or_default()==Strategy::Natural {
        if let Some(source) = state.fitted_fillets().iter().find(|j| j.id==id_of_weld) {
            let joint = Joint::from_fillet(source,frame)?;
            return Ok(WeldReview::Single(post::plan(id,&joint,angles,path.speed,path.clearance)?));
        }
    }
    let sources = runs.iter().filter(|r|r.joint.id==id_of_weld)
        .map(|r|Source::fitted(r,frame)).collect::<Result<Vec<_>,_>>()?;
    let fill = opening.map(|(pair, side)| match side {
        GrooveOpening::OpeningFace => &pair.opening,
        GrooveOpening::OppositeFace => &pair.opposite,
    }).or_else(|| state.groove_fill(id_of_weld));
    if sources.is_empty() && fill.is_none() {
        return Err(state.weld_path_limit(id_of_weld).unwrap_or(
            "Pick a verified single seam, fitted chain or flush groove with every support and bead present").into());
    }
    let order = ordering(path)?;
    let procedure = if path.procedure.is_empty() { "UNSPECIFIED" } else { &path.procedure };
    let review = if fill.is_some() || technique!=Technique::default() {
        let mut guides = match fill {
            Some(fill) => layers::groove(fill,frame,technique)?,
            None => sources.into_iter().map(|s|Guide::fillet(s,technique)).collect::<Result<Vec<_>,_>>()?,
        };
        if let Some((pair, side)) = opening {
            for guide in &mut guides {
                guide.source.joint.id.clone_from(&pair.opening.id);
                guide.source.far = side == GrooveOpening::OppositeFace;
            }
        }
        WeldReview::Layers(layers::plan_layers(id,&guides,&order,procedure,angles,path.speed,path.clearance,technique)?)
    } else {
        WeldReview::Multiple(plan_sequence(id,&sources,&order,procedure,angles,path.speed,path.clearance)?)
    };
    if !path.source_fingerprint.is_empty() && review.sequence().is_some_and(|s|path.source_fingerprint!=s.fingerprint) {
        return Err("Joint geometry changed. Reset the run selection and review the new order.".into());
    }
    Ok(review)
}

fn ordering(path: &WeldPath) -> Result<Ordering,String> {
    Ok(Ordering { strategy:path.strategy.unwrap_or_default(),
        manual:indices(&path.run_order)?, locked:indices(&path.locked)? })
}

pub(super) fn review_tack_in_frame(
    state:&EngineState, setup:&str, path:&WeldPath, frame:&RigidTransform,
) -> Result<WeldReview,String> {
    if path.technique.unwrap_or_default()!=Technique::default() {
        return Err("Use a single stringer pass for modeled tacks".into());
    }
    let sources = state.fitted_tack_runs().iter().filter(|run|run.joint.id==path.weld)
        .map(|run| Source::fitted(run,frame).map(|mut source| { source.tack=true; source }))
        .collect::<Result<Vec<_>,_>>()?;
    let angles = Angles { work_deg:path.work_deg,travel_deg:path.travel_deg,reverse:path.reverse,ctwd:path.ctwd };
    Ok(WeldReview::Multiple(plan_sequence(
        setup,&sources,&ordering(path)?,&path.procedure,angles,path.speed,path.clearance,
    )?))
}

fn overlay(events:&[&Event], to_model:&RigidTransform, station:usize, material_tick: Option<[Point3; 2]>) -> Value {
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
    if let Some([root, tip]) = material_tick {
        line(root, tip, [1., 0.5, 0.1]);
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
        let is_circumferential = state.circumferential_groove(&path.weld).is_some();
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
        let mut fields = vec![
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
        if is_circumferential {
            fields.retain_mut(|field| match field.path[0].as_str() {
                "strategy" | "runOrder" | "locked" => false,
                "technique" => {
                    field.group = "Circumferential layers".into();
                    match field.path[1].as_str() {
                        "layers" => true,
                        "height" => path.technique.unwrap_or_default().layers > 1,
                        "lateral" => {
                            field.label = "Axial offset (mm)".into();
                            path.technique.unwrap_or_default().layers > 1
                        }
                        _ => false,
                    }
                }
                _ => true,
            });
            params["pipeMotion"] = json!(path.pipe_motion.unwrap_or_default());
            fields.insert(1, field("pipeMotion", "Pipe motion", FieldKind::Enum {
                variants: ["fixedPipe", "rotatedPipe"].map(String::from).to_vec(),
                labels: ["Fixed pipe", "Rotated pipe"].map(String::from).to_vec(),
            }));
        } else if path.groove_opening.is_some() || state.double_groove_fill(&path.weld).is_some() {
            if path.groove_opening.is_none() { params["grooveOpening"] = json!("choose"); }
            fields.insert(1, field("grooveOpening", "Groove opening", FieldKind::Enum {
                variants: ["choose", "openingFace", "oppositeFace"].map(String::from).to_vec(),
                labels: ["Select an opening", "Opening face", "Opposite face"].map(String::from).to_vec(),
            }));
        }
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
                    pipe_layer_picker(ui, &review, &mut self.weld_station, "cam:weld", &mut self.hits);
                }
                if let Some(s) = review.sequence() {
                    let (root,air) = s.distances();
                    fingerprint = Some(s.fingerprint.clone());
                    let runs = s.segments.len();
                    let unit = if runs == 1 { "run" } else { "runs" };
                    ui.label(format!("{runs} {unit} · {root:.2} mm deposited · {air:.2} mm air"));
                    workpiece_station_picker(ui, s, &mut self.weld_station, "cam:weld", &mut self.hits);
                    let mut index = self.weld_station;
                    for run in &s.segments {
                        if index < run.review.events.len() {
                            ui.label(format!("{} · {} · {}",run.key,run.bead,if run.reverse {"Reverse"} else {"Forward"}));
                            break;
                        }
                        index -= run.review.events.len();
                    }
                }
                match review.overlay(&transform, self.weld_station) {
                    Ok(group) => self.weld_overlay = Some(group),
                    Err(error) => { ui.label(error); }
                }
                if ui.button("Copy review text").clicked() {
                    match review.text() {
                        Ok(text) => ui.ctx().copy_text(text),
                        Err(e) => self.refuse(state,e),
                    }
                }
            }
            Err(why) => { ui.label(why); }
        }
        if (!path.source_fingerprint.is_empty() || (is_circumferential
            && (has_circumferential_order(&path) || incompatible_pipe_technique(&path))))
            && ui.button("Reset run selection").clicked()
        {
            let mut edited = doc.clone();
            let mut reset = WeldPath {source_fingerprint:String::new(),
                run_order:String::new(),locked:String::new(),strategy:None,..path.clone()};
            if is_circumferential {
                if incompatible_pipe_technique(&path) { reset.technique = None; }
                reset.groove_opening = None;
            }
            edited.weld_paths.insert(id.into(),reset);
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
            if params["grooveOpening"] == "choose" {
                params["grooveOpening"] = Value::Null;
            }
            if let Some(n) = params["technique"]["layers"].as_f64() {
                if n.fract()==0. && (0.0..=128.0).contains(&n) { params["technique"]["layers"]=json!(n as u32); }
                else { self.refuse(state,"Choose a whole layer count up to 128".into()); return; }
            }
            match serde_json::from_value::<WeldPath>(params) {
                Ok(mut next) => {
                    if next.technique.unwrap_or_default()==Technique::default() {next.technique=None;}
                    if next.weld != path.weld || next.pipe_motion == Some(WorkpieceMotion::FixedPipe) {
                        next.pipe_motion = None;
                    }
                    let pairing_changed = next.weld != path.weld || next.groove_opening != path.groove_opening
                        || next.pipe_motion != path.pipe_motion;
                    if pairing_changed || next.technique != path.technique {
                        self.weld_station = 0;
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
                "Weld bead".into(),vec!["SOLID".into()],false,vec![]);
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

