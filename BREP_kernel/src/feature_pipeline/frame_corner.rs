//! Independent layout solve. No scene handles, occurrences or neighbour lookups.
//! Supply directed lines in one coordinate system and evaluated FRAME parameters.
use super::Frame;
use crate::Vec3;
use serde_json::Value;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CornerKind {
    Miter,
    /// First member runs through. The second stops at its supporting plane.
    ButtFirst,
    /// Second member runs through.
    ButtSecond,
}

/// A node is on the original line, before offsets or end extensions.
/// Both ends retain the directed line's section axes. Only inward reverses.
#[derive(Clone, Debug)]
pub struct MemberEnd {
    pub node: Vec3,
    pub inward: Vec3,
    pub width_axis: Vec3,
    pub height_axis: Vec3,
    pub centre: Vec3,
    pub(crate) width: f64,
    pub(crate) height: f64,
    pub(crate) wall: f64,
    pub(crate) stock: Option<std::sync::Arc<super::frame_section::Stock>>,
    pipe: bool,
    angle: bool,
}

impl MemberEnd {
    /// Maximum of u*x+v*y relative to the section bounding box centre.
    pub(crate) fn support(&self,[u,v]:[f64;2]) -> f64 {
        if let Some(stock)=&self.stock { return stock.resolved.support([u,v]); }
        if self.pipe { return self.width*0.5*u.hypot(v); }
        let full = 0.5*(self.width*u.abs()+self.height*v.abs());
        // The angle lacks its positive width, positive height corner.
        if self.angle && u>0. && v>0. {
            full-((self.width-self.wall)*u).min((self.height-self.wall)*v)
        } else { full }
    }

    fn extent(&self,n:Vec3) -> f64 {
        self.centre.sub(self.node).dot(n)+self.support([n.dot(self.width_axis),n.dot(self.height_axis)])
    }
}

/// Produce start and end, in order. Numeric expressions must already be evaluated.
/// Pass inputParams directly. Absent keys use the same defaults as FRAME.
pub fn member_ends(line:[Vec3;2],params:&Value) -> Result<[MemberEnd;2],String> {
    if !params.is_object() { return Err("expected FRAME inputParams".into()); }
    let profile = params.get("profile").map_or(Some("TUBE"),Value::as_str).ok_or("invalid profile")?;
    evaluated_ends(line,profile,params,&|key,default| {
        params.get(key).map_or(Some(default),Value::as_f64).ok_or_else(||format!("evaluate {key} before solving a corner"))
    })
}

pub(crate) fn evaluated_ends([a,b]:[Vec3;2],profile:&str,params:&Value,number:&dyn Fn(&str,f64)->Result<f64,String>) -> Result<[MemberEnd;2],String> {
    if profile=="COMPANY" {
        let stock=std::sync::Arc::new(super::frame_section::Stock::from_params(params)?);
        let datum=stock.resolved.datum(params.get("insertion").map_or(Ok("Center"),|v|v.as_str().ok_or("Choose an insertion datum"))?)?;
        let mut ends=evaluated_ends([a,b],"FLAT",params,&|key,default|match key {
            "width"=>Ok(stock.resolved.size[0]),
            "height"=>Ok(stock.resolved.size[1]),
            "offsetX"=>Ok(number(key,default)?-datum[0]),
            "offsetY"=>Ok(number(key,default)?-datum[1]),
            _=>number(key,default),
        })?;
        for end in &mut ends { end.stock=Some(stock.clone()); }
        return Ok(ends);
    }
    if !matches!(profile,"TUBE"|"PIPE"|"ANGLE"|"CHANNEL"|"I_BEAM"|"FLAT") { return Err("unknown profile".into()); }
    let w = number("width",40.)?;
    let h = if profile=="PIPE" { w } else { number("height",20.)? };
    let t = if profile=="FLAT" { 0. } else { number("wall",2.)? };
    if !(w>0. && h>0. && w.is_finite() && h.is_finite()) { return Err("section dimensions must be positive".into()); }
    if profile!="FLAT" && (!t.is_finite() || t<=0. || t*if matches!(profile,"PIPE"|"TUBE"){2.}else{1.}>=w
        || t*if profile=="ANGLE"{1.}else{2.}>=h) {
        return Err("wall thickness collapses the section".into());
    }
    let axis = b.sub(a).normalized()?;
    let up = if axis.z.abs()>1.-1e-10 { Vec3::new(0.,1.,0.) } else { Vec3::new(0.,0.,1.) };
    let u = up.cross(axis).normalized()?;
    let (sin,cos) = number("roll",0.)?.to_radians().sin_cos();
    let x = u.scale(cos).add(axis.cross(u).scale(sin));
    let y = axis.cross(x);
    let dx = x.scale(number("offsetX",0.)?);
    let dy = y.scale(number("offsetY",0.)?);
    let end = |node:Vec3,inward| MemberEnd {
        node, inward, width_axis:x, height_axis:y, centre:node.add(dx).add(dy),
        width:w, height:h, wall:t, stock:None, pipe:profile=="PIPE", angle:profile=="ANGLE",
    };
    let ends = [end(a,axis),end(b,axis.scale(-1.))];
    if ends.iter().any(|e| !e.centre.length().is_finite()) { return Err("invalid member placement".into()); }
    Ok(ends)
}

/// Input order is preserved. Each plane normal points into retained stock.
/// A miter shares the normal gap equally. A butt joint puts all gap on the
/// terminating member and holds the through length fixed as the gap changes.
pub fn solve_corner([a,b]:[MemberEnd;2],kind:CornerKind,gap_mm:f64) -> Result<[Frame;2],String> {
    if !gap_mm.is_finite() || gap_mm<0. { return Err("corner gap must be finite and nonnegative".into()); }
    if !(a.node.sub(b.node).length()<=1e-7) { return Err("corner lines must share an endpoint".into()); }
    let sine = a.inward.cross(b.inward).length();
    if !sine.is_finite() || sine<1e-7 { return Err("corner directions must not be parallel".into()); }
    let node = a.node.add(b.node.sub(a.node).scale(0.5));
    let plane = |n:Vec3,s:f64| {
        let origin = node.add(n.scale(s));
        if !origin.length().is_finite() { return Err("invalid corner plane".to_owned()); }
        Frame::from_origin_normal(origin,n)
    };
    if kind==CornerKind::Miter {
        let n = a.inward.sub(b.inward).normalized()?;
        return Ok([plane(n,gap_mm*0.5)?,plane(n.scale(-1.),gap_mm*0.5)?]);
    }
    let (through,stop) = if kind==CornerKind::ButtFirst { (a,b) } else { (b,a) };
    let (u,v) = (through.inward,stop.inward);
    let cos = u.dot(v);
    let n = v.sub(u.scale(cos)).normalized()?;
    let far = v.scale(cos).sub(u).normalized()?;
    let seat = through.extent(n);
    // On the seat n.p=seat, far.p=cos*seat-sin*(u.p).
    // Flush the square end to the outside generator of the terminating stock.
    let station = (cos*seat-stop.extent(far))/sine;
    let mut planes = [plane(u,station)?,plane(n,seat+gap_mm)?];
    if kind==CornerKind::ButtSecond { planes.swap(0,1); }
    Ok(planes)
}

