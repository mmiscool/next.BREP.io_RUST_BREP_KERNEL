//! One independent, stock member between two layout planes along a directed line.
use super::common;
use super::frame_sides::{self,Sides};
use crate::feature_pipeline::frame_corner::{evaluated_ends,solve_corner,CornerKind};
use crate::feature_pipeline::{FeatureContext, FeatureResult, Frame};
use crate::{make_circle, make_line, NurbsCurve, Vec3};
use serde_json::{json, Value};

#[path = "member_cope.rs"]
mod cope_profile;

/// As-cut blank, before downstream machining. All lengths are in mm.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct MemberCut {
    pub id: String,
    pub section: String,
    #[serde(default,skip_serializing_if="Option::is_none")]
    pub company: Option<super::super::frame_section::Section>,
    pub length: f64,
    pub volume: f64,
    /// Axial change per unit width and height at the two ends.
    pub slopes: [[f64;2];2],
}

pub fn schema() -> Value {
    json!({
        "type":"FRAME", "shortName":"FRAME", "longName":"Structural member",
        "ribbonPath":"Welding/Frames/Structural member", "commandSize":"Compact", "displayBuilder":true,
        "inputParamsSchema":{
            "id":{"type":"string","default_value":null},
            "path":{"type":"reference_selection","label":"Axis, limits and cope tools","selectionFilter":["EDGE","SKETCH","PLANE","FACE","SOLID"],"multiple":true,"default_value":null,
                "hint":"Pick the axis, then active start and end limits. Pick cope solids or profile faces last, start before end. AUTO accepts a pair of linked planes."},
            "profile":{"type":"options","label":"Profile","options":["TUBE","PIPE","ANGLE","CHANNEL","I_BEAM","FLAT","COMPANY"],"default_value":"TUBE"},
            "sectionData":{"type":"string","label":"Section JSON","default_value":"","hint":"Paste a version 1 company section. The definition stays with this member."},
            "insertion":{"type":"string","label":"Insertion datum","default_value":"Center"},
            "width":{"type":"number","label":"Width or diameter","default_value":40},
            "height":{"type":"number","label":"Height","default_value":20},
            "wall":{"type":"number","label":"Wall thickness","default_value":2,"hint":"Uniform thickness including web and flanges."},
            "roll":{"type":"number","label":"Rotation (degrees)","default_value":0},
            "offsetX":{"type":"number","label":"Width offset","default_value":0},
            "offsetY":{"type":"number","label":"Height offset","default_value":0},
            "startCut":{"type":"options","label":"Start cut","options":["AUTO","LIMIT","MITER","THROUGH","BUTT"],"default_value":"AUTO","hint":"LIMIT uses a plane, face or polygonal member. Corner choices use an adjoining line of the same stock."},
            "endCut":{"type":"options","label":"End cut","options":["AUTO","LIMIT","MITER","THROUGH","BUTT"],"default_value":"AUTO","hint":"THROUGH runs this member through. BUTT stops it at the other member."},
            "startGap":{"type":"number","label":"Start gap","default_value":0},
            "endGap":{"type":"number","label":"End gap","default_value":0},
            "cope":{"type":"options","label":"Cope","options":["NONE","START","END","BOTH"],"default_value":"NONE","hint":"Select the cutter references last. The cut list reports the blank before coping."},
            "copeSource":{"type":"options","label":"Cope source","options":["SOLID","PROFILE"],"default_value":"SOLID","hint":"PROFILE uses one rectangular or circular planar face per active end."},
            "copeDepth":{"type":"number","label":"Profile cutter depth","default_value":0,"hint":"Signed distance in mm. Positive sweeps outward along the selected face normal."},
            "copeClearance":{"type":"number","label":"Profile clearance","default_value":0,"hint":"Distance in mm added around the selected profile. Cutter depth stays as entered."},
            "start":{"type":"number","label":"Start extension","default_value":0,"hint":"Negative shortens the stock."},
            "end":{"type":"number","label":"End extension","default_value":0,"hint":"Negative shortens the stock."}
        }
    })
}

pub fn hidden_params(values: &Value) -> Vec<&'static str> {
    let mut hidden = match values["profile"].as_str() {
        Some("COMPANY") => vec!["height","wall","width"],
        Some("PIPE") => vec!["height","sectionData","insertion"],
        Some("FLAT") => vec!["wall","sectionData","insertion"],
        _ => vec!["sectionData","insertion"],
    };
    let coping = matches!(values["cope"].as_str(), Some("START" | "END" | "BOTH"));
    if !coping {
        hidden.push("copeSource");
    }
    if !coping || values["copeSource"] != "PROFILE" {
        hidden.extend(["copeDepth", "copeClearance"]);
    }
    hidden
}

pub fn execute(ctx: &FeatureContext) -> FeatureResult {
    build(ctx).unwrap_or_else(|e| ctx.fail(format!("structural member: {e}")))
}

fn axis_line(ctx:&FeatureContext,name:&str) -> Result<[Vec3;2],String> {
    let curves = common::resolve_path(ctx,name)?;
    let [line] = curves.as_slice() else { return Err("select one sketch segment".into()) };
    if line.degree!=1 || line.control_points.len()!=2 {
        return Err("the member axis must be a straight line".into());
    }
    let [a,b] = line.domain()?;
    Ok([line.evaluate(a)?,line.evaluate(b)?])
}

/// A solid selection stops a square cut at the extreme supporting plane.
/// For polygonal stock a linear projection takes its maximum at a vertex.
/// For an inclined flush cut select the actual face instead.
fn limit(ctx:&FeatureContext,name:&str,inward:Vec3) -> Result<Frame,String> {
    if let Some(frame) = ctx.scene.resolve_frame(name) { return Ok(frame); }
    if let Some(face) = ctx.scene.resolve_face(name) {
        crate::with_registered_solid_str(face.handle,|body| {
            let record = body.shells.iter().flat_map(|s| &s.faces).find(|f| f.id==face.face_id).ok_or("missing trim face")?;
            if !record.surface.is_affine()? { return Err("select a planar trim face".into()); }
            Ok(())
        })?;
        return common::face_frame(face);
    }
    let handle = ctx.scene.resolve_solid(name).ok_or_else(|| format!("missing plane, face or member {name}"))?;
    crate::with_registered_solid_str(handle,|body| {
        let mut high = f64::NEG_INFINITY;
        for f in body.shells.iter().flat_map(|s| &s.faces) {
            if !f.surface.is_affine()? { return Err("select a planar face or a polygonal member".into()); }
        }
        for e in body.edges.iter().filter(|e| !e.degenerate) {
            if e.curve.degree!=1 || e.curve.control_points.len()!=2 { return Err("trim member has a curved edge".into()); }
            for t in [e.t0,e.t1] { high = high.max(e.curve.evaluate(t)?.dot(inward)); }
        }
        if !high.is_finite() { return Err("no trim support found".into()); }
        Frame::from_origin_normal(inward.scale(high),inward)
    })
}

fn build(ctx: &FeatureContext) -> Result<FeatureResult, String> {
    let paths = common::reference_names(ctx.param("path"));
    let (path,refs) = paths.split_first().ok_or("pick a member axis")?;
    let line = axis_line(ctx,path)?;
    let p = line[0];
    let delta = line[1].sub(p);
    let number = |key: &str, default: f64| -> Result<f64,String> {
        let v = common::optional_number(ctx, key)?.unwrap_or(default);
        if v.is_finite() { Ok(v) } else { Err(format!("{key} must be finite")) }
    };
    let choice = |key:&str,default:&'static str| ctx.param(key).map_or(Ok(default),|v|v.as_str().ok_or_else(||format!("invalid {key}")));
    let profile = choice("profile","TUBE")?;
    let ends = evaluated_ends(line,profile,ctx.params,&number)?;
    let first = &ends[0];
    let (axis,x,y,origin) = (first.inward,first.width_axis,first.height_axis,first.centre);
    let (w,h,t) = (first.width,first.height,first.wall);
    let mut modes = [choice("startCut","AUTO")?,choice("endCut","AUTO")?];
    let cope = choice("cope","NONE")?;
    let compound: Option<[String;2]> = ctx.param("compoundSources").filter(|value| !value.is_null())
        .map(|value| serde_json::from_value(value.clone()).map_err(|_| "Choose two compound cope neighbours"))
        .transpose()?;
    let tools = match (cope, compound.is_some()) {
        ("START"|"END", true) | ("BOTH", false) => 2,
        ("START"|"END", false) => 1,
        ("NONE", false) => 0,
        _ => return Err("invalid cope end".into()),
    };
    let source = if tools == 0 { "SOLID" } else { choice("copeSource", "SOLID")? };
    let profile_cope = match source {
        "SOLID" => None,
        "PROFILE" => {
            let depth = number("copeDepth", 0.)?;
            let clearance = number("copeClearance", 0.)?;
            if depth == 0. || clearance < 0. {
                return Err("use a nonzero signed profile depth and nonnegative clearance".into());
            }
            Some((depth, clearance))
        }
        _ => return Err("invalid cope source".into()),
    };
    let (limits,cutters) = refs.split_at(refs.len().checked_sub(tools).ok_or("select the cope tool last")?);
    // Original FRAME records with two linked end datums have no explicit modes.
    if modes==["AUTO","AUTO"] && limits.len()==2 { modes = ["LIMIT","LIMIT"]; }
    let mut extra = limits.iter();
    let mut stations = [0.,delta.length()];
    let mut slopes = [[0.;2];2];
    for i in 0..2 {
        let gap = number(["startGap","endGap"][i],0.)?;
        if gap<0. { return Err("gap must be nonnegative".into()); }
        let extension = number(["start","end"][i],0.)?;
        let dir = ends[i].inward;
        let mode = modes[i];
        if mode=="AUTO" {
            stations[i] += if i==0 { gap-extension } else { extension-gap };
            continue;
        }
        let frame = {
            let name = extra.next().ok_or_else(||format!("pick the {} limit or adjoining axis",["start","end"][i]))?;
            if mode=="LIMIT" {
                let mut frame = limit(ctx,name,dir)?;
                let n = frame.z_axis.normalized()?;
                frame.origin = frame.origin.add(n.scale(gap*n.dot(dir).signum()));
                frame
            } else {
                let kind = match mode {
                    "MITER"=>CornerKind::Miter,"THROUGH"=>CornerKind::ButtFirst,"BUTT"=>CornerKind::ButtSecond,
                    _=>return Err("unknown corner choice".into()),
                };
                // Through and butt use the same section on both layout lines.
                // A different section can instead supply its actual trim face.
                let adjacent = evaluated_ends(axis_line(ctx,name)?,profile,ctx.params,&number)?;
                let other = adjacent.into_iter().find(|e|e.node.sub(line[i]).length()<=1e-7)
                    .ok_or("corner lines must share the selected endpoint")?;
                solve_corner([ends[i].clone(),other],kind,gap)?[0]
            }
        };
        let n = frame.z_axis.normalized()?;
        let along = n.dot(axis);
        if along.abs()<1e-8 { return Err("end plane is parallel to the axis".into()); }
        stations[i] = n.dot(frame.origin.sub(origin))/along + if i==0 { -extension } else { extension };
        slopes[i] = [-n.dot(x)/along,-n.dot(y)/along];
        for v in &mut slopes[i] { if v.abs()<1e-12 { *v=0.; } }
    }
    if extra.next().is_some() { return Err("select axis, then start and end references in cut order, then cope tools".into()); }
    let centre_length = stations[1]-stations[0];
    let support = |v| first.support(v);
    if centre_length <= support([slopes[0][0]-slopes[1][0],slopes[0][1]-slopes[1][1]]) {
        return Err("end cuts intersect or reverse inside the section".into());
    }
    let low = stations[0]-support(slopes[0].map(|v| -v));
    let high = stations[1]+support(slopes[1]);
    let length = high-low;
    let allowance = |i:usize| if slopes[i]==[0.,0.] { 0. } else { w.max(h)*0.1 };
    let centre = origin.add(axis.scale(low-allowance(0)));
    let point = |(i,j): (f64,f64)| centre.add(x.scale(i-w/2.)).add(y.scale(j-h/2.));
    let polygon = |v: &[(f64,f64)]| -> Result<Vec<NurbsCurve>,String> {
        (0..v.len()).map(|i| make_line(point(v[i]), point(v[(i+1)%v.len()]))).collect()
    };
    let rect = |d| polygon(&[(d,d),(w-d,d),(w-d,h-d),(d,h-d)]);
    let mut holes = Vec::new();
    let (outer,area) = match profile {
        "COMPANY" => {
            let stock=&first.stock.as_ref().ok_or("Missing section")?.resolved;
            let (outer,voids)=stock.contours(centre,x,y)?;
            holes=voids;
            (outer,stock.area)
        }
        "FLAT" => (rect(0.)?, w*h),
        "TUBE" => {
            holes.push(rect(t)?);
            (rect(0.)?, 2.*t*(w+h-2.*t))
        }
        "PIPE" => {
            holes.push(vec![make_circle(centre,axis,w/2.-t)?]);
            (vec![make_circle(centre,axis,w/2.)?], std::f64::consts::PI*t*(w-t))
        }
        "ANGLE" => (polygon(&[(0.,0.),(w,0.),(w,t),(t,t),(t,h),(0.,h)])?, t*(w+h-t)),
        "CHANNEL" => (polygon(&[(0.,0.),(w,0.),(w,t),(t,t),(t,h-t),(w,h-t),(w,h),(0.,h)])?, t*(2.*w+h-2.*t)),
        "I_BEAM" => {
            let l = (w-t)/2.;
            let r = l+t;
            (polygon(&[(0.,0.),(w,0.),(w,t),(r,t),(r,h-t),(w,h-t),(w,h),(0.,h),(0.,h-t),(l,h-t),(l,t),(0.,t)])?, t*(2.*w+h-2.*t))
        }
        _ => return Err("unknown profile".into()),
    };
    let mut body = crate::extrude_profile_with_holes(&outer,&holes,axis,length+allowance(0)+allowance(1))
        .map_err(|e| e.to_string())?;
    let sides = match &first.stock {
        Some(stock) if profile=="COMPANY" => Sides::of_section(&stock.resolved.shape,false),
        _ => Sides::of_profile(profile),
    };
    sides.name(&mut body,&ctx.id,None,&ctx.id);
    for i in 0..2 {
        if slopes[i]==[0.,0.] { continue; }
        let normal = axis.sub(x.scale(slopes[i][0])).sub(y.scale(slopes[i][1])).normalized()?;
        let (behind,ahead) = crate::split_solid_by_plane(&body,origin.add(axis.scale(stations[i])),normal)
            .map_err(|e| format!("end cut {} failed: {e}",i+1))?;
        body = if i==0 { ahead } else { behind };
        // The cut takes the square end's place; it is the only unnamed face.
        for face in body.shells.iter_mut().flat_map(|s|&mut s.faces).filter(|f|f.name.is_none()) {
            face.name = Some(format!("{}_{}",ctx.id,["START","END"][i]));
        }
    }
    if body.shells.len() != 1 || !body.validate().is_empty() {
        return Err("invalid member topology".into());
    }
    // Integrate the affine cut separation exactly at the area centroid.
    let (cx,cy) = match profile {
        "COMPANY" => {
            let [cx,cy]=first.stock.as_ref().ok_or("Missing section")?.resolved.centroid;
            (cx,cy)
        }
        "ANGLE" => (-(w-t)*t*(h-t)/(2.*area),-(h-t)*t*(w-t)/(2.*area)),
        "CHANNEL" => (-(w-t)*t*(h-2.*t)/(2.*area),0.),
        _ => (0.,0.),
    };
    let expected = area*(centre_length+cx*(slopes[1][0]-slopes[0][0])+cy*(slopes[1][1]-slopes[0][1]));
    let volume = brep_topology::solid_mass_properties(&body)?.volume.abs();
    if !expected.is_finite() || !volume.is_finite() || (volume-expected).abs() > expected*1e-7 {
        return Err("member volume disagrees with the profile and length".into());
    }
    let end_hits = |removed:&crate::BrepSolid| -> Result<[bool;2],String> {
        let mut hits = [false;2];
        for face in removed.shells.iter().flat_map(|s|&s.faces) {
            let surface = &face.surface;
            if !surface.is_affine()? { continue; }
            let [u,_] = surface.domain_u()?;
            let [v,_] = surface.domain_v()?;
            let point = surface.evaluate(u,v)?.sub(origin);
            let n = surface.normal(u,v)?.normalized()?;
            for i in 0..2 {
                let normal = axis.sub(x.scale(slopes[i][0])).sub(y.scale(slopes[i][1])).normalized()?;
                if normal.cross(n).length()<1e-8 && point.sub(axis.scale(stations[i])).dot(normal).abs()<1e-7 {
                    hits[i] = true;
                }
            }
        }
        Ok(hits)
    };
    // Cope the physical body after measuring the saw blank. A tool must
    // remove positive volume at the requested end, never the opposite one.
    if let Some(names) = compound {
        if profile_cope.is_some() { return Err("A compound cope needs two linked bodies".into()); }
        body = cope_profile::compound(ctx,body,cutters,&names,usize::from(cope=="END"),end_hits)?;
    } else {
        for (j,name) in cutters.iter().enumerate() {
            let end = if cope=="END" { 1 } else { j };
            let tool = if let Some((depth, clearance)) = profile_cope {
                cope_profile::from_face(ctx, name, depth, clearance)?
            } else {
                let handle = ctx.scene.resolve_solid(name).ok_or_else(|| format!("missing cope tool {name}"))?;
                let mut tool = crate::registered_solid_clone(handle)?;
                frame_sides::name_cope(&mut tool,&ctx.id);
                tool
            };
            let before = brep_topology::solid_mass_properties(&body)?.volume.abs();
            let removed = common::intersect_solid(body.clone(),tool.clone())
                .map_err(|e|format!("could not establish the cope at {name}: {e}"))?;
            let volume = brep_topology::solid_mass_properties(&removed)?.volume.abs();
            if !volume.is_finite() || !(volume>1e-9 && volume<before) {
                return Err("cope must remove only part of the blank".into());
            }
            let hits = end_hits(&removed)?;
            if !hits[end] || hits[1-end] { return Err("cope tool must reach only the selected end".into()); }
            body = common::subtract_solid(body,tool).map_err(|e|format!("cope to {name} failed: {e}"))?;
            let after = brep_topology::solid_mass_properties(&body)?.volume.abs();
            if body.shells.len()!=1 || !body.validate().is_empty() || !after.is_finite() || after<=0.
                || (before-after-volume).abs()>before*1e-7 {
                return Err("cope did not leave one sound member of the expected volume".into());
            }
        }
    }
    super::weld::member_clear(ctx.scene, &body, &ctx.id)?;
    let mut result = FeatureResult::empty(&ctx.id,&ctx.feature_type);
    let company=first.stock.as_ref().map(|s|s.section.clone());
    let section = match profile {
        "COMPANY" => {
            let s=company.as_ref().ok_or("Missing section")?;
            format!("{} [{}]",s.code,s.revision)
        }
        "PIPE" => format!("PIPE {w} x {t}"),
        "FLAT" => format!("FLAT {w} x {h}"),
        _ => format!("{profile} {w} x {h} x {t}"),
    };
    result.member_cut = Some(MemberCut { id: ctx.id.clone(), section, company, length, slopes, volume: expected });
    result.added.push(common::register_added(body,&ctx.id));
    Ok(result)
}


