//! Separate end caps, drilled foot blanks and triangular gussets with exact planar seats.
use super::{common,face_profile,frame_sides::Sides,member::MemberCut,weld};
use crate::feature_pipeline::{FeatureContext,FeatureResult,SketchProfile};
use crate::{make_line,NurbsCurve,Vec3};
use serde_json::{json,Value};

pub fn schema() -> Value {
    json!({
        "type":"FRAME.PLATE","shortName":"FPL","longName":"Frame plate",
        "ribbonPath":"Welding/Frames/Frame plate","commandSize":"Compact","displayBuilder":true,
        "inputParamsSchema":{
            "id":{"type":"string","default_value":null},
            "kind":{"type":"options","label":"Plate","options":["CAP","GUSSET","FOOT"],"default_value":"CAP"},
            "faces":{"type":"reference_selection","label":"Seat faces","selectionFilter":["FACE"],"multiple":true,"default_value":null,
                "hint":"Cap a planar end or pick two meeting planar faces for a gusset, first leg first."},
            "thickness":{"type":"number","label":"Plate thickness","default_value":3},
            "direction":{"type":"reference_selection","selectionFilter":["EDGE"],"multiple":false,"label":"Foot width edge","default_value":null,
                "hint":"Select a straight outer edge of the rectangular seat. Use Mounting feet in the BOM to add the blank and a through Hole together."},
            "width":{"type":"number","label":"Foot width","default_value":80},
            "height":{"type":"number","label":"Foot height","default_value":60},
            "pitchX":{"type":"number","label":"Hole pitch X","default_value":60},
            "pitchY":{"type":"number","label":"Hole pitch Y","default_value":40},
            "clearance":{"type":"number","label":"Minimum clearance","default_value":1},
            "template":{"type":"string","label":"Source template","default_value":""},
            "leg1":{"type":"number","label":"First leg","default_value":20},
            "leg2":{"type":"number","label":"Second leg","default_value":20},
            "offset":{"type":"number","label":"Offset along joint","default_value":0}
        }
    })
}

pub fn hidden_params(p:&Value) -> Vec<&'static str> {
    let mut keys=vec![];
    if p["kind"]!="GUSSET" { keys.extend(["leg1","leg2","offset"]); }
    if p["kind"]!="FOOT" { keys.extend(["direction","width","height","pitchX","pitchY","clearance","template"]); }
    keys
}

fn seat(ctx:&FeatureContext,name:&str) -> Result<SketchProfile,String> {
    let face = ctx.scene.resolve_face(name).ok_or_else(||format!("missing seat {name}"))?;
    crate::with_registered_solid_str(face.handle,|solid| {
        let record = solid.shells.iter().flat_map(|s| &s.faces).find(|f|f.id==face.face_id).ok_or("missing seat face")?;
        if !record.surface.is_affine()? { return Err("choose a planar seat".into()); }
        Ok(())
    })?;
    face_profile::whole_face_profile(face)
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
    let mut result = FeatureResult::empty(&ctx.id,&ctx.feature_type);
    let named = |sides:&[&str]| sides.iter().map(|s|s.to_string()).collect::<Vec<_>>();
    let ((curves,axis,area,section),sides) = match (kind,names.as_slice()) {
        ("FOOT",[a]) => (foot(ctx,&mut result,a,t,[number("width",80.)?,number("height",60.)?],
            [number("pitchX",60.)?,number("pitchY",40.)?],number("clearance",1.)?)?,named(&["Bottom","Right","Top","Left"])),
        ("FOOT",_) => return Err("select one rectangular seat for the foot".into()),
        ("CAP",[a]) => {
            let face = seat(ctx,a)?;
            let sides = face.regions[0][0].edge_names.iter().enumerate()
                .map(|(i,name)| name.clone().unwrap_or_else(||common::WallNames::unnamed_edge(i))).collect();
            (cap(face,a)?,sides)
        }
        // The outline runs up the second leg, across the open side and back down the first.
        ("GUSSET",[a,b]) => (gusset([seat(ctx,a)?,seat(ctx,b)?],[number("leg1",20.)?,number("leg2",20.)?],t,number("offset",0.)?)?,named(&["Leg2","Open","Leg1"])),
        _=>return Err("choose one end face for a cap or two seat faces for a gusset".into()),
    };
    let mut body = crate::extrude_profile_with_holes(&curves,&[],axis,t).map_err(|e|e.to_string())?;
    let expected = area*t;
    let volume = brep_topology::solid_mass_properties(&body)?.volume.abs();
    if !(expected>0. && expected.is_finite() && volume.is_finite()) || (volume-expected).abs()>1e-7*expected
        || body.shells.len()!=1 || !body.validate().is_empty() { return Err("invalid plate solid or volume".into()); }
    weld::member_clear(ctx.scene,&body,&ctx.id)?;
    Sides::plain(sides).name(&mut body,&ctx.id,None,&ctx.id);
    result.member_cut = Some(MemberCut { id:ctx.id.clone(),section,company:None,length:t,slopes:[[0.;2];2],volume:expected });
    result.added.push(common::register_added(body,&ctx.id));
    Ok(result)
}

// The foot supplies a local placement plane and four real model points.
// The standard Hole feature consumes them just as it consumes a point sketch.
fn foot(ctx:&FeatureContext,result:&mut FeatureResult,name:&str,t:f64,[w,h]:[f64;2],
    [px,py]:[f64;2],clearance:f64) -> Result<(Vec<NurbsCurve>,Vec3,f64,String),String> {
    use crate::feature_pipeline::{Frame,ScenePoint};
    let face=seat(ctx,name)?;
    let [region]=face.regions.as_slice() else { return Err("expected a single rectangular seat".into()) };
    let rim=region.first().ok_or("missing outer loop")?;
    let corners=polygon(&rim.curves)?;
    if corners.len()!=4 || !(0..4).all(|i| {
        let a=corners[(i+1)%4].sub(corners[i]);
        let b=corners[(i+2)%4].sub(corners[(i+1)%4]);
        a.length()>1e-7 && a.dot(b).abs()<=1e-9*a.length()*b.length()
    }) { return Err("expected a rectangular outer seat".into()); }
    let pick=common::first_reference_name(ctx.param("direction")).ok_or("pick a width edge")?;
    let edge=ctx.scene.resolve_edge(&pick).ok_or_else(||format!("missing direction edge {pick}"))?;
    let seat_ref=ctx.scene.resolve_face(name).ok_or("missing seat")?;
    let on_rim=crate::with_registered_solid_str(edge.handle,|body| {
        Ok(body.edges.iter().find(|e|e.id==edge.edge_id).is_some_and(|e|
            e.name.is_some() && rim.edge_names.contains(&e.name)))
    })?;
    if seat_ref.handle!=edge.handle || !on_rim { return Err("choose an outer edge of this seat".into()); }
    let x=common::edge_axis(edge)?.direction;
    let n=face.z_axis;
    let y=n.cross(x).normalized()?;
    let centre=corners[0].add(corners[2]).scale(0.5);
    let half=|u:Vec3|corners.iter().map(|p|p.sub(centre).dot(u).abs()).fold(0.,f64::max);
    let (sx,sy)=(half(x),half(y));
    if sx>w*0.5+1e-8 || sy>h*0.5+1e-8 { return Err("foot does not cover the entire seat".into()); }
    // Shortest distance from any pattern centre to the rectangular member
    // envelope, a plate edge or the bisector between adjacent holes.
    let support=(px*0.5-sx).max(0.).hypot((py*0.5-sy).max(0.));
    let limit=((w-px)*0.5-clearance).min((h-py)*0.5-clearance)
        .min(support-clearance).min((px.min(py)-clearance)*0.5);
    if limit<=1e-7 { return Err("no room for four holes clear of the seat and edges".into()); }
    let rectangle=|origin:Vec3,a:f64,b:f64|[(-1.,-1.),(1.,-1.),(1.,1.),(-1.,1.)]
        .map(|(i,j)|origin.add(x.scale(i*a*0.5)).add(y.scale(j*b*0.5)));
    let curves=pairs(&rectangle(centre,w,h)).map(|(a,b)|make_line(a,b)).collect::<Result<Vec<_>,_>>()?;
    let origin=centre.add(n.scale(t));
    let mount=format!("{}:Mount",ctx.id);
    result.frames.push((mount.clone(),Frame{origin,x_axis:x,y_axis:y,z_axis:n}));
    let points=rectangle(origin,px,py);
    for (i,p) in points.iter().enumerate() {
        result.points.push((format!("{mount}:P{}",i+1),ScenePoint::model(*p)));
    }
    // Two construction references, never included in the drilling centres.
    result.points.push((format!("{mount}:Seat"),ScenePoint{position:centre,construction:true}));
    result.points.push((format!("{mount}:Limit"),ScenePoint{position:points[0].add(x.scale(limit)),construction:true}));
    Ok((curves,n,w*h,format!("FOOT {w} x {h} pitch {px} x {py}")))
}

pub(super) fn check_drill(ctx:&FeatureContext,mount:&str,target:&str,diameter:Result<f64,String>,solid:&crate::BrepSolid)->Result<(),String> {
    let foot=mount.strip_suffix(":Mount").ok_or("missing foot")?;
    let check=||->Result<(),String>{
        let point=|key:&str|ctx.scene.resolve_point(&format!("{mount}:{key}")).ok_or("missing placement reference");
        if target!=foot || ctx.param("throughAll").and_then(Value::as_bool)!=Some(true)
            || ctx.param("holeType").and_then(Value::as_str).unwrap_or("SIMPLE")!="SIMPLE" {
            return Err("use a simple through hole on the source foot".into());
        }
        let d=diameter?;
        if !d.is_finite() || d<2e-4 || d*0.5>point("Limit")?.sub(point("P1")?).length()+1e-8 {
            return Err("diameter violates seat, spacing or edge clearance".into());
        }
        let thickness=ctx.scene.resolve_frame(mount).ok_or("missing mounting plane")?.origin.sub(point("Seat")?).length();
        let before=crate::registered_solid_clone(*ctx.scene.solids.get(target).ok_or("missing foot blank")?)?;
        let removal=brep_topology::solid_mass_properties(&before)?.volume.abs()-brep_topology::solid_mass_properties(solid)?.volume.abs();
        let expected=std::f64::consts::PI*d*d*thickness;
        if solid.shells.len()!=1 || !solid.validate().is_empty() || !removal.is_finite() || (removal-expected).abs()>1e-7*expected {
            return Err("four through holes must leave one valid foot with the expected net volume".into());
        }
        Ok(())
    };
    check().map_err(|reason|format!("mounting foot {foot}: {reason}"))
}

