//! Portable, revision-pinned company sections. Resolution is pure: no paths,
//! network, global registry, layer visibility or document edits.
use serde::{Deserialize,Serialize};
use std::collections::BTreeMap;
use std::f64::consts::PI;

type Point = [f64;2];

#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Section {
    pub version: u32,
    pub code: String,
    pub revision: String,
    pub units: Units,
    #[serde(default)]
    pub material: String,
    #[serde(default)]
    pub source: String,
    pub shape: Shape,
    #[serde(default)]
    pub datums: Vec<Datum>,
}

#[derive(Clone,Copy,Debug,Serialize,Deserialize)]
pub enum Units {
    #[serde(rename="mm")]
    Millimetres,
    #[serde(rename="in")]
    Inches,
}

#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Datum {
    pub name: String,
    pub point: Point,
}

#[derive(Clone,Debug,Serialize,Deserialize)]
#[serde(tag="kind",rename_all="camelCase",deny_unknown_fields)]
pub enum Shape {
    /// Rings close implicitly. Either winding is accepted.
    Polygon { outer:Vec<Point>, #[serde(default)] holes:Vec<Vec<Point>> },
    /// Round stock and boxes are centred at the section origin.
    Round { diameter:f64, #[serde(default)] bore:f64 },
    /// Optional uniform wall creates a concentric void.
    Box { width:f64, height:f64, #[serde(default)] radius:f64, #[serde(default)] wall:Option<f64> },
}

/// Normalized around the bounding box centre, in millimetres.
#[derive(Clone,Debug)]
pub struct Resolved {
    pub shape: Shape,
    pub size: Point,
    pub centroid: Point,
    pub area: f64,
    pub datums: BTreeMap<String,Point>,
}

impl Resolved {
    /// Extreme projection relative to the box centre. The selected datum
    /// changes the placement of the centre, never the physical stock.
    pub fn support(&self,[u,v]:Point) -> f64 {
        match &self.shape {
            Shape::Polygon{outer,..} => outer.iter().map(|p|u*p[0]+v*p[1]).fold(f64::NEG_INFINITY,f64::max),
            Shape::Round{diameter,..} => diameter*0.5*u.hypot(v),
            Shape::Box{width,height,radius,..} =>
                (width*0.5-radius)*u.abs()+(height*0.5-radius)*v.abs()+radius*u.hypot(v),
        }
    }

    pub fn datum(&self,name:&str) -> Result<Point,String> {
        self.datums.get(name).copied().ok_or_else(||format!("Unknown section datum {name}"))
    }
}

fn label(value:&str,field:&str) -> Result<(),String> {
    if value.trim().is_empty() || value.trim()!=value || value.len()>128 || value.chars().any(char::is_control) {
        return Err(format!("Invalid section {field}"));
    }
    Ok(())
}

fn sub(a:Point,b:Point) -> Point { [a[0]-b[0],a[1]-b[1]] }
fn cross(a:Point,b:Point) -> f64 { a[0]*b[1]-a[1]*b[0] }
fn sides(r:&[Point]) -> impl Iterator<Item=(Point,Point)> + '_ {
    r.iter().copied().zip(r.iter().copied().cycle().skip(1))
}

fn intersects(a:Point,b:Point,c:Point,d:Point) -> bool {
    for i in 0..2 {
        if a[i].max(b[i])<c[i].min(d[i]) || c[i].max(d[i])<a[i].min(b[i]) { return false; }
    }
    let crosses=|p,q,s,t| {
        let v=sub(q,p);
        cross(v,sub(s,p))*cross(v,sub(t,p))<=0.
    };
    crosses(a,b,c,d) && crosses(c,d,a,b)
}

fn inside(point:Point,ring:&[Point]) -> bool {
    sides(ring).filter(|&(a,b)| {
        (a[1]>point[1])!=(b[1]>point[1]) &&
            point[0]<a[0]+(point[1]-a[1])*(b[0]-a[0])/(b[1]-a[1])
    }).count()%2==1
}

// CCW for the profile extruder, including voids. First moments carry
// the same sign as signed area until orientation normalization.
fn moments(r:&mut [Point]) -> Result<[f64;3],String> {
    if r.len()<3 { return Err("At least three points required".into()); }
    let mut sum=[0.;3];
    for (i,(a,b)) in sides(r).enumerate() {
        let v=sub(b,a);
        let next=sub(r[(i+2)%r.len()],b);
        if v[0].hypot(v[1])<=1e-8 || cross(v,next)==0. {
            return Err(format!("Degenerate or collinear edge at vertex {}",i+1));
        }
        for (j,(c,d)) in sides(r).enumerate().skip(i+2) {
            if i==0 && j==r.len()-1 { continue; }
            if intersects(a,b,c,d) { return Err(format!("Edges {} and {} intersect",i+1,j+1)); }
        }
        let z=cross(a,b);
        sum[0]+=z*0.5;
        for k in 0..2 { sum[k+1]+=(a[k]+b[k])*z/6.; }
    }
    if sum[0]<0. { r.reverse(); sum=sum.map(|v|-v); }
    if sum[0]<=0. { return Err("Empty ring".into()); }
    Ok(sum)
}

fn point(p:Point,scale:f64) -> Result<Point,String> {
    let mm=p.map(|x|x*scale);
    if mm.iter().any(|x| !x.is_finite() || x.abs()>1e9) { return Err("Invalid section coordinate".into()); }
    Ok(mm)
}

impl Section {
    pub fn parse(text:&str) -> Result<Self,String> {
        if text.len()>1024*1024 { return Err("Section exceeds 1 MiB".into()); }
        let section:Self=serde_json::from_str(text).map_err(|e|format!("Section JSON: {e}"))?;
        section.resolve()?;
        Ok(section)
    }

    pub fn resolve(&self) -> Result<Resolved,String> {
        if self.version!=1 { return Err("Expected section version 1".into()); }
        label(&self.code,"code")?;
        label(&self.revision,"revision")?;
        if !self.material.is_empty() { label(&self.material,"material")?; }
        if self.datums.len()>256 { return Err("Too many section datums".into()); }
        let scale=match self.units { Units::Millimetres=>1.,Units::Inches=>25.4 };
        let mut origin=[0.;2];
        let mut centroid=[0.;2];
        let (shape,size,area)=match &self.shape {
            Shape::Round{diameter,bore} => {
                let [diameter,bore]=point([*diameter,*bore],scale)?;
                if !(diameter>bore && bore>=0.) { return Err("Bore must be smaller than diameter".into()); }
                (Shape::Round{diameter,bore},[diameter;2],PI*0.25*(diameter-bore)*(diameter+bore))
            }
            Shape::Box{width,height,radius,wall} => {
                let [width,height]=point([*width,*height],scale)?;
                let radius=radius*scale;
                let wall=wall.map(|w|w*scale);
                let half=width.min(height)*0.5;
                if !(half>0. && radius>=0. && radius<half) { return Err("Invalid box dimensions or radius".into()); }
                let section=|w:f64,h:f64,r:f64| w*h-(4.-PI)*r*r;
                let mut area=section(width,height,radius);
                if let Some(t)=wall {
                    if !(t>0. && t<half) { return Err("Wall collapses the box".into()); }
                    area-=section(width-2.*t,height-2.*t,(radius-t).max(0.));
                }
                (Shape::Box{width,height,radius,wall},[width,height],area)
            }
            Shape::Polygon{outer,holes} => {
                if outer.len()<3 || holes.len()>64 || outer.len()+holes.iter().map(Vec::len).sum::<usize>()>2048 {
                    return Err("Expected a closed section with at most 2048 vertices and 64 holes".into());
                }
                let mut lo=[f64::INFINITY;2];
                let mut hi=[f64::NEG_INFINITY;2];
                for &p in outer {
                    let p=point(p,scale)?;
                    for k in 0..2 { lo[k]=lo[k].min(p[k]); hi[k]=hi[k].max(p[k]); }
                }
                origin=[(lo[0]+hi[0])*0.5,(lo[1]+hi[1])*0.5];
                let ring=|r:&[Point]| r.iter().map(|&p|Ok(sub(point(p,scale)?,origin))).collect::<Result<Vec<_>,String>>();
                let mut outer=ring(outer)?;
                let mut sum=moments(&mut outer).map_err(|e|format!("Outer ring: {e}"))?;
                let mut voids:Vec<Vec<Point>>=Vec::new();
                for (i,input) in holes.iter().enumerate() {
                    let mut hole=ring(input)?;
                    let removed=moments(&mut hole).map_err(|e|format!("Hole {}: {e}",i+1))?;
                    let hits=|other:&[Point]|sides(other).any(|(a,b)|sides(&hole).any(|(c,d)|intersects(a,b,c,d)));
                    if !inside(hole[0],&outer) || hits(&outer) ||
                        voids.iter().any(|h|hits(h)||inside(h[0],&hole)||inside(hole[0],h)) {
                        return Err(format!("Hole {} must be strictly inside and separate from other holes",i+1));
                    }
                    for k in 0..3 { sum[k]-=removed[k]; }
                    voids.push(hole);
                }
                centroid=[sum[1]/sum[0],sum[2]/sum[0]];
                (Shape::Polygon{outer,holes:voids},sub(hi,lo),sum[0])
            }
        };
        if !(area>0. && area.is_finite() && centroid.iter().all(|x|x.is_finite())) {
            return Err("Invalid material area or centroid".into());
        }
        let mut datums=BTreeMap::from([("Center".to_string(),[0.;2]),("Centroid".to_string(),centroid)]);
        for datum in &self.datums {
            label(&datum.name,"datum name")?;
            if datums.insert(datum.name.clone(),sub(point(datum.point,scale)?,origin)).is_some() {
                return Err(format!("Duplicate section datum {}",datum.name));
            }
        }
        Ok(Resolved{shape,size,area,centroid,datums})
    }
}


#[derive(Clone,Debug)]
pub(crate) struct Stock {
    pub section:Section,
    pub resolved:Resolved,
}

impl Stock {
    pub fn from_params(params:&serde_json::Value) -> Result<Self,String> {
        let section=Self::section_from_params(params)?;
        let resolved=section.resolve()?;
        Ok(Self {section,resolved})
    }

    pub(crate) fn section_from_params(params:&serde_json::Value) -> Result<Section,String> {
        let data=params["sectionData"].as_str().filter(|s|!s.trim().is_empty())
            .ok_or("Paste a company section definition")?;
        if data.len()>1024*1024 { return Err("Section exceeds 1 MiB".into()); }
        serde_json::from_str(data).map_err(|e|format!("Section JSON: {e}"))
    }
}

type Curves=Vec<crate::NurbsCurve>;

impl Resolved {
    pub(crate) fn contours(&self,centre:crate::Vec3,x:crate::Vec3,y:crate::Vec3) -> Result<(Curves,Vec<Curves>),String> {
        let at=|[u,v]:Point| centre.add(x.scale(u)).add(y.scale(v));
        let poly=|r:&[Point]| sides(r).map(|(a,b)|crate::make_line(at(a),at(b))).collect::<Result<Curves,String>>();
        let rect=|width:f64,height:f64,r:f64| -> Result<Curves,String> {
            let (w,h)=(0.5*width,0.5*height);
            if r==0. { return poly(&[[-w,-h],[w,-h],[w,h],[-w,h]]); }
            let mut curves=Vec::with_capacity(8);
            for (i,(a,b,c)) in [
                ([-w+r,-h],[w-r,-h],[w-r,-h+r]),
                ([w,-h+r],[w,h-r],[w-r,h-r]),
                ([w-r,h],[-w+r,h],[-w+r,h-r]),
                ([-w,h-r],[-w,-h+r],[-w+r,-h+r]),
            ].into_iter().enumerate() {
                curves.push(crate::make_line(at(a),at(b))?);
                let start=(i as f64-1.)*PI*0.5;
                curves.push(crate::make_arc(at(c),x,y,r,start,start+PI*0.5)?);
            }
            Ok(curves)
        };
        let circle=|d:f64| crate::make_circle(centre,x.cross(y),0.5*d).map(|c|vec![c]);
        match &self.shape {
            Shape::Round{diameter,bore} =>
                Ok((circle(*diameter)?,if *bore>0. {vec![circle(*bore)?]} else {vec![]})),
            Shape::Box{width,height,radius,wall} => {
                let holes=match wall {
                    Some(t)=>vec![rect(width-2.*t,height-2.*t,(radius-t).max(0.))?],
                    None=>vec![],
                };
                Ok((rect(*width,*height,*radius)?,holes))
            }
            Shape::Polygon{outer,holes} =>
                Ok((poly(outer)?,holes.iter().map(|h|poly(h)).collect::<Result<_,_>>()?))
        }
    }
}
