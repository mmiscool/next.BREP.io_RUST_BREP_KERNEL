//! Issued stock and finished-piece numbers. The ledger keeps retired keys
//! so that a reverted edit can reclaim its original number.
use super::{EngineState, cut_list::csv_text};
use crate::sheets::{SheetState,Sheet,PlacedView,ORTHOGRAPHIC,DEFAULT_BORDER_INSET_MM};
use brep_kernel::{PmiCamera,PmiDisplay,PmiProjection,PmiState,PmiView};
use serde_json::{Value,json};
use std::collections::{BTreeMap,BTreeSet};
use super::stock_plan::{IssuedStock, StockDemand, StockGroup};

#[derive(Clone,Default,Debug,PartialEq,serde::Serialize,serde::Deserialize)]
pub struct Ledger {
    blanks:BTreeMap<String,u64>,
    pieces:BTreeMap<String,u64>,
    separate:BTreeSet<String>,
    pages:BTreeMap<String,String>,
    issued:Vec<Value>,
    // Track the generated placement independently of manual placements.
    views:BTreeMap<String,(String,[f64;3])>,
    pub(super) model:String,
    needs_refresh:bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub(super) stock: Option<IssuedStock>,
}

fn assign(keys:&mut BTreeMap<String,u64>,key:String,prefix:char) -> Result<String,String> {
    let index=match keys.get(&key) {
        Some(&index)=>index,
        None=>{
            let index=keys.values().max().copied().unwrap_or(0).checked_add(1).ok_or("No shop numbers left")?;
            keys.insert(key,index);
            index
        }
    };
    Ok(format!("{prefix}{index:04}"))
}

impl EngineState {
    // A quick stale check for already-open drawing pages. Only a reissue
    // can change a mark. Save paths, sheet notes and PMI are immaterial.
    pub(super) fn shop_revision(&self) -> String {
        let mut digest=0xcbf29ce484222325u64;
        let mut hash=|text:String| {
            for b in text.bytes() { digest=(digest^u64::from(b)).wrapping_mul(0x100000001b3); }
        };
        hash(self.cut_list().to_string());
        for f in self.history.features() {
            hash(f["type"].to_string());
            hash(f["inputParams"].to_string());
            if f["type"]=="ACOMP" {
                if let Some(name)=f["inputParams"]["partName"].as_str() {
                    hash(self.history.parts_library()[name]["document"]["features"].to_string());
                }
            }
        }
        format!("{digest:016x}")
    }

    /// Report the last issue, never presented as live dimensions.
    pub fn issued_pieces(&self) -> Vec<Value> {
        self.sheet_state().shop.map(|s|s.issued).unwrap_or_default()
    }

    /// The TWO blocks commit together. All validation and drawing placement
    /// happens on local copies first. No numbers are burned by a failed edit.
    pub fn issue_members(&mut self,draw:bool,separate:&[String],reuse:&[String]) -> Result<Value,String> {
        if let Some(reason)=self.history.locked() { return Err(reason.into()); }
        if self.run_pending() { return Err("Finish rebuilding before issuing marks".into()); }
        let compound_layouts:BTreeSet<_> = self.history.features().iter().filter(|feature|feature["type"]=="FRAME_LAYOUT"
            && feature["inputParams"]["corners"].as_array().into_iter().flatten().any(|rule|rule["corner"]=="COMPOUND COPE"))
            .filter_map(|feature|feature["inputParams"]["id"].as_str()).collect();
        if self.member_cuts.is_empty() && compound_layouts.is_empty() { return Err("Build a structural member first".into()); }
        let mut sheets=self.sheet_state();
        let mut ledger=sheets.shop.take().unwrap_or_default();
        let mut seen=BTreeSet::new();
        for id in separate.iter().chain(reuse) {
            if !seen.insert(id) || !self.member_cuts.iter().any(|c|&c.id==id) {
                return Err(format!("Expected a unique member id, got {id}"));
            }
        }
        ledger.separate.extend(separate.iter().cloned());
        for id in reuse { ledger.separate.remove(id); }
        let request:brep_kernel::HistoryRequest=serde_json::from_value(self.run_request_value()).map_err(|e|e.to_string())?;
        let result=self.execute_plugin_history(&request);
        let mut bodies=BTreeMap::new();
        for feature in &result.results {
            if let Some(error)=&feature.error { return Err(format!("Resolve {} before issuing marks. {error}",feature.id)); }
            for name in &feature.removed { bodies.remove(name); }
            for body in &feature.added { bodies.insert(body.name.clone(),(body.handle,&feature.id)); }
        }
        if self.member_cuts.is_empty() { return Err("Build a structural member first".into()); }
        if !compound_layouts.is_empty() {
            let parts:BTreeSet<_> = request.features.iter()
                .filter(|feature|feature.input_params["frameLayout"].as_str().is_some_and(|id|compound_layouts.contains(id)))
                .filter_map(|feature|feature.input_params["partName"].as_str()).collect();
            for row in self.link_rows()? {
                if row["part"].as_str().is_some_and(|part|parts.contains(part)) && row["status"]!="UP TO DATE" {
                    return Err(format!("Update compound cope links before issuing marks. {} / {} is {}",
                        row["part"].as_str().unwrap_or_default(),row["id"].as_str().unwrap_or_default(),
                        row["status"].as_str().unwrap_or_default()));
                }
            }
        }
        let list=self.cut_list();
        let mut pieces=BTreeMap::<String,Value>::new();
        let mut demand = Vec::new();
        let mut groups = BTreeMap::new();
        let mut excluded: BTreeSet<_> = self.member_bends().iter().map(|bend| bend.id.clone()).collect();
        for row in list["cuts"].as_array().into_iter().flatten() {
            for member in row["members"].as_array().into_iter().flatten() {
                let id=member.as_str().ok_or("Missing cut identity")?;
                let cut=self.member_cuts.iter().find(|c|c.id==id).ok_or("Missing cut record")?;
                let shape=cut.company.as_ref().map(|s|json!([s.units,s.shape]));
                let density=self.solid_density(id).map(|(d,_)|d.to_bits());
                let key=json!([cut.section,shape,row["material"],density,cut.length.to_bits(),
                    cut.slopes.map(|pair|pair.map(f64::to_bits))]).to_string();
                let blank=assign(&mut ledger.blanks,key,'B')?;
                let &(handle,owner)=bodies.get(id).ok_or_else(||format!("Missing finished solid {id}"))?;
                let (origin,frame,extra)=if let Some((component,local))=id.split_once(':') {
                    let placement=self.history.features().iter().find(|f|f["inputParams"]["id"]==component).ok_or("Missing placement")?;
                    let name=placement["inputParams"]["partName"].as_str().ok_or("Missing member part")?;
                    let history=self.history.parts_library()[name]["document"]["features"].as_array().ok_or("Missing member history")?;
                    let frame=history.iter().find(|f|f["inputParams"]["id"]==local).ok_or("Missing linked member")?;
                    (component,frame,history.len()!=4 || !history[..3].iter().all(|f|f["type"]=="LINK"))
                } else {
                    let frame=self.history.features().iter().find(|f|f["inputParams"]["id"]==id).ok_or("Missing member")?;
                    (id,frame,false)
                };
                let cope=frame["inputParams"]["cope"].as_str().unwrap_or("NONE");
                let cope_label=if frame["inputParams"]["compoundSources"].is_array() {
                    format!("{cope} · COMPOUND")
                } else { cope.to_owned() };
                // Only unchanged FRAME prisms are equivalent by construction.
                // A changed body needs its own exact shape and producer. Use
                // full geometry in the identity, never rounded mass or bounds.
                let detail=if extra || owner!=origin || cope!="NONE" {
                    Some((id,owner,brep_kernel::snapshot_resident_solids(&[(id.to_owned(),handle)])?))
                } else { None };
                let split=ledger.separate.contains(id).then_some(id);
                let piece=assign(&mut ledger.pieces,json!([blank,detail,split]).to_string(),'P')?;
                if frame["type"] == "FRAME" {
                    let material = row["material"].as_str().unwrap_or_default();
                    let identity = json!([cut.section, shape, material, density]);
                    let key = format!("{:016x}", brep_kernel::feature_pipeline::stable_json_hash(&identity));
                    if let Some(previous) = groups.insert(key.clone(), identity.clone()) {
                        if previous != identity {
                            return Err("Stock group identity collision".into());
                        }
                    }
                    demand.push(StockDemand {
                        group: StockGroup { key, profile: cut.section.clone(), material: material.into() },
                        blank: blank.clone(), piece: piece.clone(), member: id.into(),
                        long_point_mm: cut.length, slopes: cut.slopes,
                    });
                } else {
                    excluded.insert(id.into());
                }
                let entry=pieces.entry(piece.clone()).or_insert_with(||{
                    let mut data=row.clone();
                    let fields=data.as_object_mut().unwrap();
                    for key in ["item","massKg"] { fields.remove(key); }
                    data["blank"]=json!(blank);
                    data["piece"]=json!(piece);
                    data["members"]=json!([]);
                    data["cope"]=json!(cope_label);
                    data["separate"]=json!(split.is_some());
                    data
                });
                let ids=entry["members"].as_array_mut().unwrap();
                ids.push(member.clone());
                let quantity=ids.len();
                entry["quantity"]=json!(quantity);
            }
        }
        let mut pmi=self.pmi_state();
        let mut ids=Vec::new();
        let issued:Vec<_>=pieces.into_values().collect();
        if draw {
            ids=self.shop_sheets(&mut ledger,&mut sheets,&mut pmi,&issued)?;
        }
        let mut csv=String::from("Piece,Blank,Profile,Material,Length mm,End 1 deg,End 2 deg,Clock 1 deg,Clock 2 deg,Cope,Quantity,Members\r\n");
        for row in &issued {
            let cells=["piece","blank","profile","material","lengthMm","angle1","angle2","clock1","clock2","cope","quantity","members"]
                .map(|field|match &row[field] {
                    Value::String(s)=>csv_text(s),
                    Value::Array(_)=>csv_text(&row[field].to_string()),
                    value=>value.to_string()
                });
            csv.push_str(&cells.join(","));
            csv.push_str("\r\n");
        }
        let model=self.shop_revision();
        let mut stock = IssuedStock {
            revision: ledger.stock.as_ref().map_or(0, |old| old.revision),
            demand,
            excluded: excluded.into_iter().collect(),
        };
        stock.demand.sort_by(|a, b| a.member.cmp(&b.member));
        if model != ledger.model || issued != ledger.issued || ledger.stock.as_ref() != Some(&stock) {
            stock.revision = stock.revision.checked_add(1).ok_or("No stock issue numbers left")?;
        }
        ledger.stock = Some(stock);
        ledger.needs_refresh=!draw && (ledger.needs_refresh || model!=ledger.model || issued!=ledger.issued);
        ledger.model=model;
        ledger.issued=issued.clone();
        sheets.shop=Some(ledger);
        let block=serde_json::to_value(sheets).map_err(|e|e.to_string())?;
        let views=serde_json::to_value(pmi).map_err(|e|e.to_string())?;
        if self.history.sheets_block()!=Some(&block) || (draw && self.history.pmi_block()!=Some(&views)) {
            self.history.set_sheets_block(Some(block),None);
            if draw {
                self.history.set_pmi_block_no_undo(Some(views));
                self.rerun_history();
            }
            self.dirty=true;
        }
        Ok(json!({"pieces":issued,"csv":csv,"sheets":ids}))
    }
}

impl EngineState {
    fn shop_sheets(&self,ledger:&mut Ledger,sheets:&mut SheetState,pmi:&mut PmiState,rows:&[Value]) -> Result<Vec<String>,String> {
        let mut out=Vec::new();
        for row in std::iter::once(None).chain(rows.iter().map(Some)) {
            let key=row.map_or("overview",|r|r["piece"].as_str().unwrap());
            let name=row.map_or_else(||"Frame overview".to_string(),|r|format!("{}  /  {}",key,r["blank"].as_str().unwrap()));
            let names:Vec<_>=row.into_iter().chain(rows.iter().filter(|_|row.is_none())).flat_map(|r|r["members"].as_array().unwrap().iter())
                .filter_map(Value::as_str).take(if row.is_some(){1}else{usize::MAX}).collect();
            let mut bounds=crate::camera::Aabb::empty();
            for id in &names {
                let solid=self.scene.solid(id).ok_or_else(||format!("No drawing body for {id}"))?;
                bounds.union(&solid.bbox);
            }
            let extent=bounds.size().into_iter().map(|d|d*d).sum::<f64>().sqrt();
            if !extent.is_finite() || extent<=0. { return Err(format!("Cannot frame {key}")); }
            let hidden:Vec<_>=self.scene.solids().iter().filter(|s|!names.contains(&s.name.as_str())).map(|s|s.name.clone()).collect();
            if let Some(existing)=ledger.pages.get(key).and_then(|id|sheets.find_sheet(id)) {
                // Never rewrite manually placed views, dimensions, notes or revisions.
                let (id,centre)=ledger.views.get_mut(key).ok_or("Missing saved shop view")?;
                if !existing.views.iter().any(|v|&v.view==id) {
                    return Err(format!("Restore the main placement on {}",existing.name));
                }
                let camera=pmi.find_view_mut(id).and_then(|v|v.camera.as_mut()).ok_or("Restore the shop camera")?;
                let target=bounds.center();
                for i in 0..3 {
                    let shift=target[i]-centre[i];
                    camera.target[i]+=shift;
                    camera.eye[i]+=shift;
                }
                *centre=target;
                pmi.set_view_baseline(id,&hidden);
                out.push(existing.id.clone());
                continue;
            }
            let target=bounds.center();
            let eye=std::array::from_fn(|i|target[i]+extent*[2.,-3.,2.][i]);
            let view=pmi.next_id("VIEW");
            ledger.views.insert(key.into(),(view.clone(),target));
            pmi.views.push(PmiView {
                id:view.clone(),name:name.clone(),
                camera:Some(PmiCamera {target,eye,up:[0.,0.,1.],viewport:[1280.,800.],
                    projection:PmiProjection::Orthographic { half_height:extent*0.65 }}),
                display:PmiDisplay::new(10.,false,None),annotations:Vec::new(),
            });
            pmi.set_view_baseline(&view,&hidden);
            let id=sheets.next_id("SHEET");
            let position=if row.is_some(){[210.,111.]}else{[135.,121.]};
            let placement=PlacedView {id:sheets.next_id("SV"),view,position,scale:155./extent,
                projection:ORTHOGRAPHIC.into(),flatten_text:true,stage:None,stage_table:false,bend_labels:false,three_d:false,section:None,detail:None};
            sheets.sheets.push(Sheet {
                id:id.clone(),name,size:"A3".into(),width_mm:420.,height_mm:297.,
                border:true,border_inset_mm:DEFAULT_BORDER_INSET_MM,title_block:true,notes:String::new(),
                views:vec![placement],dimensions:vec![],ordinates:vec![],revisions:vec![],bom_table:None,
            });
            ledger.pages.insert(key.into(),id.clone());
            out.push(id);
        }
        Ok(out)
    }

    pub(super) fn draw_shop_marks(&self,sheet:&Sheet,drawing:&mut crate::sheets::project::SheetDrawing) {
        use crate::sheets::{project::SheetText,dimension::SheetAnchor,frame::FrameDrawing};
        let Some(ledger)=self.sheet_state().shop else { return };
        let Some((key,_))=ledger.pages.iter().find(|(_,id)|**id==sheet.id) else { return };
        let frame=drawing.frame.get_or_insert_with(||FrameDrawing {lines:vec![],texts:vec![],revision_table:None});
        let mut label=|s:String,x,y,h|frame.texts.push(SheetText::flat(s,[x,y],h));
        if ledger.needs_refresh || self.shop_revision()!=ledger.model {
            label("STALE   /   REISSUE MARKS AND SHEETS".into(),210.,25.,5.);
            return;
        }
        if key=="overview" {
            label("ISSUED PIECES    /    SAW BLANKS    /    QTY".into(),331.,24.,3.);
            let Some(view)=drawing.views.first() else { return };
            let anchors:Vec<_>=view.anchors.iter().filter_map(|p|Some((SheetAnchor::parse(&p.anchor).ok()?.solid,p.at))).collect();
            for (i,row) in ledger.issued.iter().enumerate() {
                let y=36.+i as f64*10.;
                if y>241. { label("Additional pieces in issue CSV".into(),330.,244.,3.); break; }
                let piece=row["piece"].as_str().unwrap_or("?");
                let blank=row["blank"].as_str().unwrap_or("?");
                label(format!("{piece}     /     {blank}     /     {}",row["quantity"]),331.,y,3.);
                if let Some((_,at))=anchors.iter().filter(|(id,_)|row["members"][0]==id.as_str())
                    .max_by(|a,b|a.1[0].total_cmp(&b.1[0])) {
                    frame.lines.push(vec![*at,[241.,y],[250.,y]]);
                    frame.lines.push((0..=32).map(|j|{
                        let t=j as f64*std::f64::consts::TAU/32.;
                        [261.+11.*t.cos(),y+4.5*t.sin()]
                    }).collect());
                    label(piece.to_owned(),261.,y,2.5);
                }
            }
        } else if let Some(row)=ledger.issued.iter().find(|r|r["piece"]==key.as_str()) {
            let s=|k:&str|row[k].as_str().unwrap_or("");
            let mm=|k:&str|crate::formatting::compact_decimal(row[k].as_f64().unwrap_or_default(),4);
            label(format!("{}    /    {}    /    {}    /    {}    /    Qty {}",key,s("blank"),s("profile"),s("material"),row["quantity"]),210.,25.,4.);
            label(format!("Long point    {} mm     ·     blank before machining",mm("lengthMm")),210.,206.,3.5);
            frame.lines.push(vec![[50.,214.],[370.,214.]]);
            for (x,sign) in [(50.,1.),(370.,-1.)] {
                frame.lines.push(vec![[x,210.],[x,218.]]);
                frame.lines.push(vec![[x+sign*5.,213.],[x,214.],[x+sign*5.,215.]]);
            }
            label(format!("Start   {}°   clock {}°       End   {}°   clock {}°       Cope   {}",mm("angle1"),mm("clock1"),mm("angle2"),mm("clock2"),s("cope")),210.,225.,3.);
            label("Clock from local width toward height. Blank diagram is schematic.".into(),210.,235.,2.5);
        } else {
            label("RETIRED PIECE   /   DO NOT FABRICATE".into(),210.,25.,5.);
        }
    }
}

