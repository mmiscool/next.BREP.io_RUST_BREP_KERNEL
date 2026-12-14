//! Version two wraps a complete version-one program per stretch. A transfer
//! can only occur between OFF/retract and the next approach.
use super::{parse,valid_id,xyz,Event,P};
use crate::weld::sequence::{fingerprint,Segment,Sequence};
use std::collections::BTreeMap;

const HEADER:&str = "WELD-REVIEW/2 OFFLINE UNVERIFIED MM MM/S";

impl Sequence {
    pub fn text(&self) -> String {
        let mut out = format!("{HEADER}\nSOURCE {} PROCEDURE {} RUNS {}\n",self.fingerprint,self.procedure,self.segments.len());
        for s in &self.segments {
            if let Some([a,b]) = s.transfer {
                out.push_str(&format!("TRANSFER OFF {} {}\n",xyz(a),xyz(b)));
            }
            out.push_str(&format!("RUN {} BEAD {} REVERSE {}\n",s.key,s.bead,u8::from(s.reverse)));
            out.push_str(&s.review.text());
            out.push_str("ENDRUN\n");
        }
        // Detect truncated or accidentally edited offline copies.
        let digest = fingerprint(out.as_bytes());
        out.push_str(&format!("END {digest}\n"));
        out
    }
}

/// Independent grammar and state checks, including identifiers, pass order
/// and exact continuity of the air moves. No controller output.
pub fn parse_sequence(text:&str) -> Result<Sequence,String> {
    let bad = "malformed or incomplete weld sequence";
    let (body,digest) = text.rsplit_once("END ").ok_or(bad)?;
    if digest.strip_suffix('\n')!=Some(fingerprint(body.as_bytes()).as_str()) { return Err(bad.into()); }
    let mut lines = body.lines();
    if lines.next()!=Some(HEADER) { return Err(bad.into()); }
    let header:Vec<_> = lines.next().ok_or(bad)?.split_whitespace().collect();
    let ["SOURCE",fp,"PROCEDURE",procedure,"RUNS",number] = header.as_slice() else { return Err(bad.into()) };
    let n = number.parse::<usize>().map_err(|_|bad)?;
    if n==0 || !valid_id(procedure) || fp.len()!=16 || !fp.bytes().all(|b|b.is_ascii_hexdigit()) {
        return Err(bad.into());
    }
    let mut segments = Vec::<Segment>::new();
    let mut passes = BTreeMap::new();
    for i in 0..n {
        let transfer = if i==0 { None } else {
            let coords = lines.next().and_then(|l|l.strip_prefix("TRANSFER OFF ")).ok_or(bad)?;
            let v:Vec<f64> = coords.split_whitespace().map(str::parse).collect::<Result<_,_>>().map_err(|_|bad)?;
            if v.len()!=6 || !v.iter().all(|x|x.is_finite()) { return Err(bad.into()); }
            Some([P::new(v[0],v[1],v[2]),P::new(v[3],v[4],v[5])])
        };
        let row:Vec<_> = lines.next().ok_or(bad)?.split_whitespace().collect();
        let ["RUN",key,"BEAD",bead,"REVERSE",rev] = row.as_slice() else { return Err(bad.into()) };
        let reverse = match *rev { "0"=>false,"1"=>true,_=>return Err(bad.into()) };
        if !valid_id(bead) { return Err(bad.into()); }
        let mut block = String::new();
        loop {
            let line = lines.next().ok_or(bad)?;
            if line=="ENDRUN" { break; }
            block.push_str(line);
            block.push('\n');
        }
        let review = parse(&block)?;
        let fields:Vec<_> = key.rsplitn(4,':').collect();
        let [interval,pass,side,id] = fields.as_slice() else { return Err(bad.into()) };
        let interval = interval.parse::<u32>().map_err(|_|bad)?;
        let pass = pass.parse::<u32>().map_err(|_|bad)?;
        if *id!=review.source || interval==0 || !matches!(*side,"N"|"F") { return Err(bad.into()); }
        let previous = passes.entry((*id,*side,interval)).or_insert(0u32);
        if previous.checked_add(1)!=Some(pass) { return Err(bad.into()); }
        *previous = pass;
        if let Some(last) = segments.last() {
            let (Some(Event::Retract(a)),Some(Event::Approach(b))) = (last.review.events.last(),review.events.first())
                else { return Err(bad.into()) };
            if last.review.setup!=review.setup || transfer!=Some([a.tip,b.tip]) { return Err("discontinuous transfer".into()); }
        }
        segments.push(Segment {key:key.to_string(),bead:bead.to_string(),reverse,review,transfer});
    }
    if lines.next().is_some() { return Err(bad.into()); }
    Ok(Sequence {procedure:procedure.to_string(),fingerprint:fp.to_string(),segments})
}

