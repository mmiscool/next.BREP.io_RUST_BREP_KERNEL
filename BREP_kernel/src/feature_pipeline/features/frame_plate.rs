//! Separate end caps and triangular gussets with exact planar seats.
use super::{common,face_profile,member::MemberCut,weld};
use crate::feature_pipeline::{FeatureContext,FeatureResult,SketchProfile};
use crate::{make_line,NurbsCurve,Vec3};
use serde_json::{json,Value};

pub fn schema() -> Value {
    json!({
        "type":"FRAME.PLATE","shortName":"FPL","longName":"Frame plate",
        "ribbonPath":"Welding/Frames/Frame plate","commandSize":"Compact","displayBuilder":true,
        "inputParamsSchema":{
            "id":{"type":"string","default_value":null},
            "kind":{"type":"options","label":"Plate","options":["CAP","GUSSET"],"default_value":"CAP"},
            "faces":{"type":"reference_selection","label":"Seat faces","selectionFilter":["FACE"],"multiple":true,"default_value":null,
                "hint":"Cap a planar end or pick two meeting planar faces for a gusset, first leg first."},
            "thickness":{"type":"number","label":"Plate thickness","default_value":3},
            "leg1":{"type":"number","label":"First leg","default_value":20},
            "leg2":{"type":"number","label":"Second leg","default_value":20},
            "offset":{"type":"number","label":"Offset along joint","default_value":0}
        }
    })
}

pub fn hidden_params(p:&Value) -> Vec<&'static str> {
    if p["kind"]=="GUSSET" { vec![] } else { vec!["leg1","leg2","offset"] }
}

fn seat(ctx:&FeatureContext,name:&str) -> Result<SketchProfile,String> {
    let face = ctx.scene.resolve_face(name).ok_or_else(||format!("missing seat {name}"))?;
    crate::with_registered_solid_str(face.handle,|solid| {
        let record = solid.shells.iter().flat_map(|s| &s.faces).find(|f|f.id==face.face_id).ok_or("missing seat face")?;
        if !record.surface.is_affine()? { return Err("choose a planar seat".into()); }
        Ok(())
    })?;
    face_profile::face_profile(face)
}

fn polygon(curves:&[NurbsCurve]) -> Result<Vec<Vec3>,String> {
    curves.iter().map(|c| {
        if c.degree!=1 || c.control_points.len()!=2 { return Err("expected straight seat edges".to_owned()); }
        c.evaluate(c.domain()?[0])
    }).collect()
}

fn pairs(points:&[Vec3]) -> impl Iterator<Item=(Vec3,Vec3)> + '_ {
    points.iter().copied().zip(points.iter().copied().cycle().skip(1))
}

fn cap(face:SketchProfile,name:&str) -> Result<(Vec<NurbsCurve>,Vec3,f64,String),String> {
    // Only the outside loop is swept. The plate spans the tube's opening.
    let outer = face.regions[0][0].curves.clone();
    let n = face.z_axis;
    let (area,label) = if let Ok(p) = polygon(&outer) {
        let area = pairs(&p).map(|(a,b)|a.sub(p[0]).cross(b.sub(p[0])).dot(n)).sum::<f64>().abs()*0.5;
        let label = if p.len()==4 && pairs(&p).enumerate().all(|(i,(a,b))| {
            let u = b.sub(a);
            let v = p[(i+2)%4].sub(b);
            u.dot(v).abs()<=1e-10*u.length()*v.length()
        }) {
            let (x,y) = (p[1].sub(p[0]).length(),p[2].sub(p[1]).length());
            format!("{} x {}",x.max(y),x.min(y))
        } else { format!("outline {name}") };
        (area,label)
    } else {
        let mut rim = None::<(Vec3,f64)>;
        for c in &outer {
            let [a,b] = c.domain()?;
            let circle = crate::recognize_circle(c,a,b,1e-8).ok_or("choose a circular or polygonal cap")?;
            if let Some((centre,r)) = rim {
                if centre.sub(circle.centre).length()>1e-7 || (r-circle.radius).abs()>1e-7 {
                    return Err("the cap rim is not one circle".into());
                }
            }
            rim = Some((circle.centre,circle.radius));
        }
        let (_,r) = rim.ok_or("empty cap outline")?;
        (std::f64::consts::PI*r*r,format!("D{}",2.*r))
    };
    Ok((outer,n,area,format!("CAP {label}")))
}

fn gusset(faces:[SketchProfile;2],legs:[f64;2],t:f64,offset:f64) -> Result<(Vec<NurbsCurve>,Vec3,f64,String),String> {
    let [a,b] = &faces;
    let (n,m) = (a.z_axis,b.z_axis);
    let axis = n.cross(m);
    if axis.length()<1e-7 { return Err("the seat planes must meet".into()); }
    let z = axis.normalized()?;
    let c = n.dot(m);
    let u = m.sub(n.scale(c)).normalized()?;
    let v = n.sub(m.scale(c)).normalized()?;
    let origin = a.origin.add(u.scale(m.dot(b.origin.sub(a.origin))/m.dot(u)));
    let mut seats = Vec::new();
    let (mut lo,mut hi) = (f64::NEG_INFINITY,f64::INFINITY);
    for f in &faces {
        if f.regions[0].len()!=1 { return Err("gusset seats must have no holes".into()); }
        let p = polygon(&f.regions[0][0].curves)?;
        let along = || p.iter().map(|q|q.sub(origin).dot(z));
        lo = lo.max(along().fold(f64::INFINITY,f64::min));
        hi = hi.min(along().fold(f64::NEG_INFINITY,f64::max));
        seats.push(p);
    }
    let root = origin.add(z.scale((lo+hi-t)*0.5+offset));
    let tips = [root.add(u.scale(legs[0])),root.add(v.scale(legs[1]))];
    // For convex seats the four corners certify the full rectangular footprint.
    for (i,p) in seats.iter().enumerate() {
        let footprint = [root,tips[i],root.add(z.scale(t)),tips[i].add(z.scale(t))];
        for (a,b) in pairs(p) {
            let inside = faces[i].z_axis.cross(b.sub(a)).normalized()?;
            if p.iter().any(|q| q.sub(a).dot(inside)< -1e-7) { return Err("use convex gusset seats".into()); }
            if footprint.iter().any(|q|q.sub(a).dot(inside)< -1e-7) { return Err("gusset extends off its seat".into()); }
        }
    }
    let curves = pairs(&[root,tips[1],tips[0]]).map(|(a,b)|make_line(a,b)).collect::<Result<Vec<_>,_>>()?;
    let area = legs[0]*legs[1]*u.cross(v).length()*0.5;
    Ok((curves,z,area,format!("GUSSET {} x {} @ {} deg",legs[0],legs[1],u.dot(v).clamp(-1.,1.).acos().to_degrees())))
}

pub fn execute(ctx:&FeatureContext) -> FeatureResult {
    build(ctx).unwrap_or_else(|e|ctx.fail(format!("frame plate: {e}")))
}

fn build(ctx:&FeatureContext) -> Result<FeatureResult,String> {
    let number = |key:&str,default:f64| -> Result<f64,String> {
        let v = common::optional_number(ctx,key)?.unwrap_or(default);
        if !v.is_finite() || (key!="offset" && v<=0.) { return Err(format!("invalid {key}")); }
        Ok(v)
    };
    let t = number("thickness",3.)?;
    let names = common::reference_names(ctx.param("faces"));
    let kind = ctx.param("kind").map_or(Some("CAP"),Value::as_str).ok_or("invalid plate type")?;
    let (curves,axis,area,section) = match (kind,names.as_slice()) {
        ("CAP",[a]) => cap(seat(ctx,a)?,a)?,
        ("GUSSET",[a,b]) => gusset([seat(ctx,a)?,seat(ctx,b)?],[number("leg1",20.)?,number("leg2",20.)?],t,number("offset",0.)?)?,
        _=>return Err("choose one end face for a cap or two seat faces for a gusset".into()),
    };
    let mut body = crate::extrude_profile_with_holes(&curves,&[],axis,t).map_err(|e|e.to_string())?;
    let expected = area*t;
    let volume = crate::solid_mass_properties(&body)?.volume.abs();
    if !(expected>0. && expected.is_finite() && volume.is_finite()) || (volume-expected).abs()>1e-7*expected
        || body.shells.len()!=1 || !body.validate().is_empty() { return Err("invalid plate solid or volume".into()); }
    weld::member_clear(ctx.scene,&body,&ctx.id)?;
    for (i,f) in body.shells[0].faces.iter_mut().enumerate() { f.name = Some(format!("{}:Face{}",ctx.id,i+1)); }
    let mut result = FeatureResult::empty(&ctx.id,&ctx.feature_type);
    result.member_cut = Some(MemberCut { id:ctx.id.clone(),section,length:t,slopes:[[0.;2];2],volume:expected });
    result.added.push(common::register_added(body,&ctx.id));
    Ok(result)
}

