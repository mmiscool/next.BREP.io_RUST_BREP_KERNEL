//! Analytic capsule/triangle distances: no point-only clearance sampling.
use crate::*;
use crate::geom::{segment_triangle_distance as segment_triangle, triangle_distance_to_point as point_triangle};
fn triangles(a:[Point3;3],b:[Point3;3])->f64 {let mut best=f64::INFINITY;for i in 0..3 {best=best.min(segment_triangle(a[i],a[(i+1)%3],b)).min(segment_triangle(b[i],b[(i+1)%3],a));}best}
pub(crate) fn sweep(a:Point3,b:Point3,s:&ProbeSettings,mesh:&MeshSnapshot,tol:Tolerance,strict:bool,r:&mut Runner<'_>)->Result<(),CamError> {check(a,b,s,mesh,tol,strict,None,r)}
pub(crate) fn overtravel(a:Point3,b:Point3,s:&ProbeSettings,mesh:&MeshSnapshot,tol:Tolerance,nominal:&ProbePoint,r:&mut Runner<'_>)->Result<(),CamError> {check(a,b,s,mesh,tol,false,Some(&nominal.face),r)}
fn check(a:Point3,b:Point3,s:&ProbeSettings,mesh:&MeshSnapshot,tol:Tolerance,strict:bool,ignore:Option<&TargetRef>,r:&mut Runner<'_>)->Result<(),CamError> {
    let ca=a.add(Point3::Z.scale(s.stylus_radius));let cb=b.add(Point3::Z.scale(s.stylus_radius));
    let z0=(s.stylus_radius*s.stylus_radius-s.shank_radius*s.shank_radius).sqrt();
    let q=[ca.add(Point3::Z.scale(z0)),ca.add(Point3::Z.scale(s.shank_length)),cb.add(Point3::Z.scale(s.shank_length)),cb.add(Point3::Z.scale(z0))];
    let margin=if strict {tol.distance_eps}else{-tol.distance_eps};
    for t in &mesh.triangles {
        r.work(1,"probe-sweep",t.id as u64,mesh.triangle_count() as u64)?;let f=&mesh.faces[t.face as usize];let skip=ignore.is_some_and(|p|!f.protected_only&&p.solid==f.solid&&p.face.as_ref()==Some(&f.face));
        if !skip && segment_triangle(ca,cb,t.vertices())<s.stylus_radius+margin {return Err(CamError::InvalidInput(format!("probe stylus sweep touches protected mesh triangle {}",t.id)));}
        let d=triangles([q[0],q[1],q[2]],t.vertices()).min(triangles([q[0],q[2],q[3]],t.vertices()));
        if d<s.shank_radius+tol.distance_eps {return Err(CamError::InvalidInput(format!("probe shank sweep touches protected mesh triangle {}",t.id)));}
    }Ok(())
}
pub(crate) fn validate_pick(p:&ProbePoint,op:&Operation,mesh:&MeshSnapshot,tol:Tolerance)->Result<(),CamError> {
    if p.face.face.is_none() || !op.targets.target_solids.contains(&p.face.solid) {return Err(CamError::InvalidInput("probe pick must name a selected target face".into()));}
    let mut found=false;
    for t in &mesh.triangles {let f=&mesh.faces[t.face as usize];if f.protected_only||f.solid!=p.face.solid||p.face.face.as_ref()!=Some(&f.face) {continue;}if point_triangle(p.position,t.vertices())<=tol.point_eps {found=true;}}
    if !found {return Err(CamError::InvalidInput(format!("probe nominal {} is not on its selected face",p.id)));}Ok(())
}
