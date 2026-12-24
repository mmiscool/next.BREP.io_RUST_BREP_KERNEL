//! Per-node layout decisions anchored to segment names and directed ends.
//! The solver returns only planes. No member ever reads a neighbouring body.
use super::{Member,Frame,MemberEnd,frame_corner,CornerKind,Value,BTreeSet,text,compound};
use crate::Vec3;

const JOIN:f64=1e-7;
type End=(usize,usize);

fn interior(m:&Member,p:Vec3) -> bool {
    let a=&m.ends[0];
    let to=p.sub(a.node);
    let station=to.dot(a.inward);
    station>JOIN && station<m.ends[1].node.sub(a.node).length()-JOIN && to.cross(a.inward).length()<=JOIN
}

fn seat(rail:&MemberEnd,branch:&MemberEnd,gap:f64) -> Result<Frame,String> {
    let side=branch.inward.sub(rail.inward.scale(rail.inward.dot(branch.inward)));
    if side.length()<1e-7 { return Err("A branch must cross its through rail".into()); }
    let n=side.normalized()?;
    let radius=rail.support([n.dot(rail.width_axis),n.dot(rail.height_axis)]);
    Frame::from_origin_normal(rail.centre.add(n.scale(radius+gap)),n)
}

// Test a separating plane for the entire retained half-prism. Its nearest
// projection on n is on the cut face if n points along the retained stock.
fn lower(e:&MemberEnd,f:Frame,n:Vec3) -> Option<f64> {
    let d=n.dot(e.inward);
    let along=f.z_axis.dot(e.inward);
    if d<0. || along.abs()<1e-8 { return None; }
    let k=d/along;
    let q=f.z_axis.scale(k).sub(n);
    Some(e.centre.dot(n)+k*f.z_axis.dot(f.origin.sub(e.centre))
        -e.support([q.dot(e.width_axis),q.dot(e.height_axis)]))
}

fn separate(a:&MemberEnd,fa:Frame,b:&MemberEnd,fb:Frame) -> bool {
    let delta=a.inward.sub(b.inward);
    for n in [fa.z_axis,fb.z_axis.scale(-1.),delta,a.inward,b.inward.scale(-1.),
        a.width_axis,a.height_axis,b.width_axis,b.height_axis,a.inward.cross(b.inward)] {
        let Ok(unit)=n.normalized() else { continue };
        for axis in [unit,unit.scale(-1.)] {
            if let (Some(lo),Some(hi))=(lower(a,fa,axis),lower(b,fb,axis.scale(-1.))) {
                if lo+hi>=-1e-9 { return true; }
            }
        }
    }
    false
}

pub(super) fn apply(members:&mut [Member],lines:&[Value],p:&Value,gap:f64) -> Result<(),String> {
    let mut nodes:Vec<(Vec3,Vec<End>)>=vec![];
    for (i,m) in members.iter().enumerate() {
        for (end,e) in m.ends.iter().enumerate() {
            if let Some((_,group))=nodes.iter_mut().find(|(v,_)|v.sub(e.node).length()<=JOIN) {
                group.push((i,end));
            } else { nodes.push((e.node,vec![(i,end)])); }
        }
    }
    let overrides=match p.get("corners") {
        Some(v)=>v.as_array().ok_or("Expected a list of corner overrides")?.as_slice(),
        None=>&[],
    };
    if overrides.iter().filter(|rule| rule["corner"]=="COMPOUND COPE").count() > 1 {
        return Err("Choose one compound cope per frame layout".into());
    }
    let mut used=BTreeSet::new();
    for (point,group) in nodes {
        let through:Vec<_>=members.iter().enumerate().filter(|(_,m)|interior(m,point)).map(|(i,_)|i).collect();
        if group.len()==1 && through.is_empty() { continue; }
        let mut local=None;
        for (index,rule) in overrides.iter().enumerate() {
            if group.iter().any(|&(i,end)|lines[i]==rule["line"] && rule["end"]==["START","END"][end]) {
                if local.is_some() { return Err("Only one override may control a node".into()); }
                used.insert(index);
                local=Some(rule);
            }
        }
        let rule=local.unwrap_or(p);
        let mode=text(rule,"corner");
        let gap=rule.get("gap").map_or(Some(gap),Value::as_f64)
            .filter(|v| v.is_finite() && *v>=0.).ok_or("Invalid corner gap")?;
        if mode=="SQUARE" {
            if gap!=0. { return Err("Square ends do not take a gap".into()); }
            continue;
        }
        if through.len()>1 { return Err("More than one rail crosses this node. Split the layout or use square ends".into()); }
        if mode=="MITER" {
            if group.len()!=2 || !through.is_empty() { return Err("Miter needs two ends. Choose a through rail for this node".into()); }
            let [(a,i),(b,j)]=[group[0],group[1]];
            let [left,right]=frame_corner::solve_corner([members[a].ends[i].clone(),members[b].ends[j].clone()],CornerKind::Miter,gap)?;
            members[a].limits[i]=left;
            members[b].limits[j]=right;
            continue;
        }
        let cope = if mode=="COMPOUND COPE" {
            if gap!=0. { return Err(format!("{} {}: a compound cope uses zero gap",text(rule,"line"),text(rule,"end"))); }
            Some(compound::at_node(lines, rule, &group, &through)?)
        } else { None };
        if !matches!(mode,"PRIORITY"|"BUTT FIRST"|"BUTT SECOND"|"COMPOUND COPE") { return Err("Choose a corner rule".into()); }
        let target = cope.as_ref().map(|(index,_)| *index);
        let first=through.first().copied().unwrap_or_else(|| {
            if let Some(target)=target {
                group.iter().find(|&&(i,_)|i!=target).unwrap().0
            } else {
                group[if mode=="BUTT SECOND" {1} else {0}].0
            }
        });
        let lead=match rule.get("through") {
            Some(v) if !v.is_null()=>lines.iter().position(|line|line==v).ok_or("Through rail is missing")?,
            _=>first,
        };
        if Some(lead)==target { return Err(format!("{}: the coped branch cannot run through the node",lines[lead])); }
        if !through.is_empty() && first!=lead { return Err("The continuous rail must run through the T".into()); }
        let index=if through.is_empty() {
            group.iter().find(|&&(i,_)|i==lead).ok_or("Choose a through member at this node")?.1
        } else { 0 };
        let rail=members[lead].ends[index].clone();
        let mut extension:f64=f64::INFINITY;
        let mut branches:Vec<End>=vec![];
        for &(i,end) in &group {
            if i==lead || Some(i)==target { continue; }
            let e=&members[i].ends[end];
            let cut=if through.is_empty() {
                let [far,cut]=frame_corner::solve_corner([rail.clone(),e.clone()],CornerKind::ButtFirst,gap)?;
                extension=extension.min(far.origin.sub(rail.node).dot(rail.inward));
                cut
            } else { seat(&rail,e,gap)? };
            for &(j,k) in &branches {
                if !separate(e,cut,&members[j].ends[k],members[j].limits[k]) {
                    return Err(format!("Branches {} and {} may overlap. Change priority or add a separate cope",lines[i],lines[j]));
                }
            }
            members[i].limits[end]=cut;
            branches.push((i,end));
        }
        if through.is_empty() {
            members[lead].limits[index]=Frame::from_origin_normal(rail.node.add(rail.inward.scale(extension)),rail.inward)?;
        }
        if let Some((index,cope))=cope { members[index].compound=Some(cope); }
    }
    if let Some((_,rule))=overrides.iter().enumerate().find(|(index,_)|!used.contains(index)) {
        if rule["corner"]=="COMPOUND COPE" {
            let names=rule["tools"].as_array().into_iter().flatten().filter_map(Value::as_str).collect::<Vec<_>>().join(", ");
            return Err(format!("{} {} does not meet the selected cope neighbours {names}",text(rule,"line"),text(rule,"end")));
        }
        return Err("A corner override has no matching meeting end".into());
    }
    Ok(())
}

