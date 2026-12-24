//! The layout owns the end planes. Each member depends only on the original
//! sketch line and two planes, so no cut can create a neighbouring part cycle.
use super::*;
use super::super::{Frame, frame_corner::{self, CornerKind, MemberEnd}};

mod nodes;
mod compound;
pub use compound::CompoundReview;

fn parameters(p:&Value,line:&str) -> Result<Value,String> {
    let mut section = p.get("sections").and_then(|m|m.get(line)).unwrap_or(&p["section"]).clone();
    let fields=section.as_object_mut().ok_or("Choose a section")?;
    for key in fields.keys() {
        if !matches!(key.as_str(),"profile"|"sectionData"|"insertion"|"width"|"height"|"wall"|"roll"|"offsetX"|"offsetY") {
            return Err(format!("Unexpected section field {key}"));
        }
    }
    section["id"]=json!("FRAME4");
    section["path"]=json!(["LINK1:Curve","LINK2:Datum","LINK3:Datum"]);
    Ok(section)
}

struct Member {
    section:Value,
    ends: [MemberEnd;2],
    limits: [Frame;2],
    compound: Option<compound::Cope>,
}

fn plane(layout: &str, index: usize, end: usize) -> String {
    format!("{layout}:M{}:{}",index+1,["Start","End"][end])
}

fn solve(scene: &SceneMap, p: &Value) -> Result<Vec<Member>,String> {
    let lines = p["lines"].as_array().filter(|v| !v.is_empty()).ok_or("Select sketch lines")?;
    let gap = p["gap"].as_f64().filter(|g| g.is_finite() && *g>=0.).ok_or("Enter a nonnegative gap")?;
    let kind = match text(p,"corner") {
        "PRIORITY" => None,
        "MITER" => Some(CornerKind::Miter),
        "BUTT FIRST" => Some(CornerKind::ButtFirst),
        "BUTT SECOND" => Some(CornerKind::ButtSecond),
        "SQUARE" if gap==0. => None,
        "SQUARE" => return Err("Square ends do not take a corner gap".into()),
        _ => return Err("Choose a corner type".into()),
    };
    if let Some(input)=p.get("sections") {
        let overrides=input.as_object().ok_or("Expected section overrides keyed by line")?;
        for name in overrides.keys() {
            if !lines.iter().any(|l|l==name.as_str()) { return Err(format!("Section override on absent line {name}")); }
        }
    }
    let mut seen = BTreeSet::new();
    let mut members = Vec::new();
    for key in lines {
        let name = key.as_str().ok_or("Select a line")?;
        if !seen.insert(name) { return Err(format!("Repeated line {name}")); }
        let Some([curve]) = scene.paths.get(name).map(Vec::as_slice) else {
            return Err(format!("Missing or ambiguous sketch line {name}"));
        };
        if curve.degree != 1 || curve.control_points.len()!=2 { return Err(format!("{name} must be straight")); }
        let [a,b] = curve.domain()?;
        let section=parameters(p,name)?;
        let ends = frame_corner::member_ends([curve.evaluate(a)?,curve.evaluate(b)?],&section)?;
        let [start,end] = ends.each_ref().map(|e| Frame::from_origin_normal(e.node,e.inward));
        members.push(Member { section, ends, limits:[start?,end?], compound:None });
    }
    if p["corner"]=="PRIORITY" || p.get("corners").is_some() {
        nodes::apply(&mut members,lines,p,gap)?;
    } else if let Some(kind) = kind {
        let mut paired = BTreeSet::new();
        for i in 0..members.len() {
            for j in i+1..members.len() {
                for a in 0..2 {
                    for b in 0..2 {
                        let ends = [members[i].ends[a].clone(),members[j].ends[b].clone()];
                        if ends[0].node.sub(ends[1].node).length()>1e-7 { continue; }
                        if !paired.insert((i,a)) || !paired.insert((j,b)) {
                            return Err("More than two ends meet here. Select a pair or use square ends".into());
                        }
                        let [first,second] = frame_corner::solve_corner(ends,kind,gap)?;
                        members[i].limits[a] = first;
                        members[j].limits[b] = second;
                    }
                }
            }
        }
    }
    Ok(members)
}

pub(in crate::feature_pipeline) fn execute(ctx: &FeatureContext) -> FeatureResult {
    let members = match solve(ctx.scene,ctx.params) {
        Ok(m) => m, Err(e) => return ctx.fail(format!("Frame layout: {e}")),
    };
    let mut result = FeatureResult::empty(ctx.id.clone(),ctx.feature_type.clone());
    for (i,m) in members.iter().enumerate() {
        for end in 0..2 { result.frames.push((plane(&ctx.id,i,end),m.limits[end])); }
    }
    result
}

/// Solved, straight segments only. The same list supplies the form and the
/// creation guard, including when an assembly also contains placed components.
pub fn lines(doc: &Value) -> Result<Vec<String>,String> {
    let req:HistoryRequest = serde_json::from_value(doc.clone()).map_err(|e|e.to_string())?;
    let layout = layout::document(&req);
    library::inspect_part(&layout,|scene| {
        let mut names = Vec::new();
        for f in features(&layout) {
            if !matches!(text(f,"type"),"S"|"SKETCH"|"S3D"|"SKETCH3D"|"3D SKETCH") { continue; }
            let prefix = format!("{}:G",extract_id(&f["inputParams"]));
            names.extend(scene.paths.iter().filter(|(key,path)| key.starts_with(&prefix)
                && path.len()==1 && path[0].degree==1 && path[0].control_points.len()==2).map(|(key,_)|key.clone()));
        }
        names.sort();
        Ok(names)
    })
}

/// `ids[0]` is the layout feature. Each subsequent id is an occurrence.
pub fn create(doc:&mut Value,context:&str,prefix:&str,ids:&[String],params:&Value) -> Result<Option<CompoundReview>,String> {
    let paths = params["lines"].as_array().filter(|a|!a.is_empty()).ok_or("Select sketch lines")?;
    if ids.len()!=paths.len()+1 || ids.iter().collect::<BTreeSet<_>>().len()!=ids.len()
        || ids.iter().any(|id|id.is_empty() || id.contains(':') || features(doc).iter().any(|f|extract_id(&f["inputParams"])==*id)) {
        return Err("Provide unique layout and component ids".into());
    }
    if prefix.trim().is_empty() { return Err("Enter a member name".into()); }
    let available = lines(doc)?;
    let mut staged = doc.clone();
    let id = &ids[0];
    let section=parameters(params,"")?;
    let mut layout = params.clone();
    layout["memberParams"] = section.clone();
    layout["prefix"] = json!(prefix);
    layout["id"] = json!(id);
    staged["features"].as_array_mut().ok_or("Missing feature history")?.push(json!({
        "type":"FRAME_LAYOUT","inputParams":layout,"persistentData":{}
    }));
    let req:HistoryRequest = serde_json::from_value(doc.clone()).map_err(|e|e.to_string())?;
    let solved = library::inspect_part(&layout::document(&req),|scene|solve(scene,params))?;
    let mut leaders:Vec<(Blank,String)> = Vec::new();
    for (i,path) in paths.iter().enumerate() {
        let line = path.as_str().filter(|s| available.iter().any(|name|name==s)).ok_or("Choose an assembly sketch line")?;
        let name = format!("{prefix}-{}",i+1);
        let blank = solved[i].blank()?;
        if let Some((leader,part)) = leaders.iter().find(|(other,_)| solved[i].compound.is_none() && equal(other,&blank)) {
            let pose = blank.pose.compose(&leader.pose.rigid_inverse()?)?;
            staged["features"].as_array_mut().unwrap().push(json!({"type":"ACOMP",
                "inputParams":{"id":ids[i+1],"partName":part,"isFixed":true,"frameLayout":id,"frameIndex":i,
                    "transform":crate::transform_to_pose_params(&pose)},
                "persistentData":{"linkContext":context}}));
            continue;
        }
        if solved[i].compound.is_none() { leaders.push((blank,name.clone())); }
        let keys = [line.to_owned(),plane(id,i,0),plane(id,i,1)].map(|key|format!("@assembly:{key}"));
        let inputs:Vec<_> = keys.iter().enumerate().map(|(k,key)|Input {
            source:key,selection:Selection {kind:if k==0 {"CURVE"} else {"DATUM"},..Default::default()}
        }).collect();
        create_part(&mut staged,context,&name,&ids[i+1],&inputs)?;
        let p = &mut staged["features"].as_array_mut().unwrap().last_mut().unwrap()["inputParams"];
        p["isFixed"] = json!(true);
        p["frameLayout"] = json!(id);
        p["frameIndex"] = json!(i);
        let mut entry:PartsLibraryEntry = serde_json::from_value(staged["partsLibrary"][&name].take()).map_err(|e|e.to_string())?;
        entry.document["features"].as_array_mut().unwrap().push(json!({"type":"FRAME","inputParams":solved[i].section}));
        entry.document["featureCounter"] = json!(4);
        rebuild(&mut entry)?;
        staged["partsLibrary"][&name] = serde_json::to_value(entry).map_err(|e|e.to_string())?;
    }
    let review = if let Some((i,cope)) = solved.iter().enumerate().find_map(|(i,m)| m.compound.as_ref().map(|cope|(i,cope))) {
        let blanks = solved.iter().map(|member| {
            let blank = member.blank()?;
            Ok(json!([blank.section,blank.pose.elements,blank.shape]))
        }).collect::<Result<Vec<_>,String>>()?;
        let layout_key = library::stable_json_hash(&json!([params,blanks]));
        Some(compound::attach(&mut staged, context, ids, paths, i, cope, layout_key)?)
    } else { None };
    *doc = staged;
    Ok(review)
}

/// Coordinates in the directed stock frame remove the world pose. Two
/// different layout lengths may yield the same blank after trimming.
struct Blank {
    section:Value,
    pose: Pose,
    shape: [f64;5],
}

impl Member {
    fn blank(&self) -> Result<Blank,String> {
        let e = &self.ends[0];
        let (x,y,z) = (e.width_axis,e.height_axis,e.inward);
        let mut shape = [0.;5];
        let mut origin = e.centre;
        for (i,f) in self.limits.iter().enumerate() {
            let n = f.z_axis;
            let d = n.dot(z);
            if d.abs()<1e-8 { return Err("End plane parallel to member".into()); }
            let station = f.origin.sub(origin).dot(n)/d;
            if i==0 { origin = origin.add(z.scale(station)); } else { shape[0] = station; }
            shape[1+i*2] = n.dot(x)/d;
            shape[2+i*2] = n.dot(y)/d;
        }
        let pose = Pose { elements:[x.x,y.x,z.x,origin.x,x.y,y.y,z.y,origin.y,x.z,y.z,z.z,origin.z,0.,0.,0.,1.] };
        Ok(Blank {pose,shape,section:self.section.clone()})
    }
}

fn equal(a:&Blank,b:&Blank) -> bool {
    a.section==b.section && a.shape.iter().zip(b.shape).all(|(x,y)|(x-y).abs()<1e-10)
}

fn split_part(template:&PartsLibraryEntry,layout:&str,index:usize,line:&str,target:&str) -> PartsLibraryEntry {
    let mut entry = PartsLibraryEntry::default();
    entry.document = template.document.clone();
    let names = [line.to_owned(),plane(layout,index,0),plane(layout,index,1)];
    for (link,name) in entry.document["features"].as_array_mut().unwrap().iter_mut().zip(names) {
        link["inputParams"]["context"]["occurrence"] = json!(target);
        link["inputParams"]["source"]["entity"] = json!(name);
        link["persistentData"] = json!({});
    }
    entry.doc_hash = library::stable_json_hash(&entry.document);
    entry
}

/// Regroup before the link graph runs. A divergent repetition gets its own
/// embedded definition, promoted by normal Save. Never erase a user's edits
/// by combining separately machined or independently edited parts.
pub(in crate::feature_pipeline) fn prepare(req:&HistoryRequest) -> Result<Option<HistoryRequest>,String> {
    if req.delay_link_update || !req.features.iter().any(|f|f.feature_type=="FRAME_LAYOUT") { return Ok(None); }
    let Some(map) = library::linked_library() else { return Ok(None) };
    let mut out = req.clone();
    let mut changed = false;
    library::inspect_part(&layout::document(req),|scene| {
        for layout in req.features.iter().filter(|f|f.feature_type=="FRAME_LAYOUT") {
            let id = extract_id(&layout.input_params);
            let members = solve(scene,&layout.input_params)?;
            let mut leaders:Vec<(Blank,String)> = Vec::new();
            for f in out.features.iter_mut().filter(|f| library::is_acomp_type(&f.feature_type)
                && f.input_params["frameLayout"]==id && f.input_params["suppress"]!=true) {
                let p = &mut f.input_params;
                let Some(index) = p["frameIndex"].as_u64().map(|v|v as usize) else { continue };
                let blank = members.get(index).ok_or("Missing layout line")?.blank()?;
                let part = text(p,"partName").to_owned();
                let Some(entry) = map.get(&part) else { continue };
                let history = features(&entry.document);
                if history.len()<4 || history[3]["type"]!="FRAME" ||
                    history[..3].iter().any(|link|link["type"]!="LINK" || fixed_status(&link["inputParams"]).is_some()) { continue; }
                let target = extract_id(p);
                let owner = history[0]["inputParams"]["context"]["occurrence"]==target;
                let plain = history.len()==4 && entry.document["metadata"].is_null()
                    && history[3]["inputParams"]==blank.section;
                let same = leaders.iter().find(|(other,name)|equal(other,&blank) &&
                    (*name==part || (plain && map.get(name).is_some_and(|e|features(&e.document).len()==4
                        && e.document["metadata"].is_null() && features(&e.document)[3]["inputParams"]==history[3]["inputParams"]))));
                let (name,pose) = if let Some((leader,name)) = same {
                    (name.clone(),blank.pose.compose(&leader.pose.rigid_inverse()?)?)
                } else {
                    let mut name = part.clone();
                    if !owner {
                        let base = format!("{}-{}",text(&layout.input_params,"prefix"),index+1);
                        name = base.clone();
                        let mut n = 1;
                        while map.contains_key(&name) || out.parts_library.contains_key(&name) {
                            n+=1;
                            name = format!("{base}-{n}");
                        }
                        let line = layout.input_params["lines"][index].as_str().ok_or("Missing sketch line")?;
                        out.parts_library.insert(name.clone(),split_part(entry,&id,index,line,&target));
                        changed = true;
                    }
                    leaders.push((blank,name.clone()));
                    (name,crate::pose_params_to_transform(&Value::Null)?)
                };
                let transform = crate::transform_to_pose_params(&pose);
                if p["partName"]!=name || p["transform"]!=transform {
                    p["partName"] = json!(name);
                    p["transform"] = transform;
                    changed = true;
                }
            }
        }
        Ok(())
    })?;
    Ok(changed.then_some(out))
}
