//! Version two wraps a complete version-one program per stretch. A transfer
//! can only occur between OFF/retract and the next approach.
use super::{parse,valid_id,xyz,Event,P};
use crate::weld::sequence::{fingerprint, GravityStation, PipeRotation, Segment, Sequence, WorkpieceMotion, WorkpieceReview};
use std::collections::BTreeMap;

const HEADER:&str = "WELD-REVIEW/2 OFFLINE UNVERIFIED MM MM/S";

impl Sequence {
    pub fn text(&self) -> String {
        let mut out = format!("{HEADER}\nSOURCE {} PROCEDURE {} RUNS {}\n",self.fingerprint,self.procedure,self.segments.len());
        if let Some(workpiece) = self.workpiece {
            let motion = match workpiece.motion {
                WorkpieceMotion::FixedPipe => "FIXED_PIPE_TORCH_TRAVELS",
                WorkpieceMotion::RotatedPipe => "ROTATED_PIPE_TORCH_STATIONARY",
            };
            out.push_str(&format!("WORKPIECE {motion} GRAVITY {}\n", xyz(workpiece.gravity_direction)));
            if let Some(rotation) = workpiece.rotation {
                out.push_str(&format!("ROTATION CENTRE {} AXIS {} INDEX_DEG {} SWEEP_DEG {} RATE_DEG_SEC {}\n",
                    xyz(rotation.centre), xyz(rotation.axis), rotation.index_deg, rotation.sweep_deg, rotation.rate_deg_sec));
            }
            for station in workpiece.stations {
                out.push_str(&format!("STATION {} TORCH_TO_GRAVITY_DEG {}", station.travel_deg, station.torch_to_gravity_deg));
                if let Some(angle) = station.workpiece_deg {
                    out.push_str(&format!(" WORKPIECE_DEG {angle}"));
                }
                out.push('\n');
            }
        }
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

fn read_workpiece<'a>(lines: &mut impl Iterator<Item = &'a str>) -> Result<WorkpieceReview, String> {
    let bad = "malformed workpiece review";
    let row: Vec<_> = lines.next().ok_or(bad)?.split_whitespace().collect();
    let ["WORKPIECE", mode, "GRAVITY", x, y, z] = row.as_slice() else { return Err(bad.into()); };
    let number = |text: &str| text.parse::<f64>().ok().filter(|value| value.is_finite()).ok_or(bad);
    let point = |x, y, z| Ok::<_, &str>(P::new(number(x)?, number(y)?, number(z)?));
    let gravity_direction = point(x, y, z)?;
    let (motion, rotation) = match *mode {
        "FIXED_PIPE_TORCH_TRAVELS" => (WorkpieceMotion::FixedPipe, None),
        "ROTATED_PIPE_TORCH_STATIONARY" => {
            let row: Vec<_> = lines.next().ok_or(bad)?.split_whitespace().collect();
            let ["ROTATION", "CENTRE", cx, cy, cz, "AXIS", ax, ay, az, "INDEX_DEG", index,
                "SWEEP_DEG", sweep, "RATE_DEG_SEC", rate] = row.as_slice() else { return Err(bad.into()); };
            (WorkpieceMotion::RotatedPipe, Some(PipeRotation {
                centre: point(cx, cy, cz)?, axis: point(ax, ay, az)?, index_deg: number(index)?,
                sweep_deg: number(sweep)?, rate_deg_sec: number(rate)?,
            }))
        }
        _ => return Err(bad.into()),
    };
    let mut stations = WorkpieceReview::QUARTER_TURNS.map(|travel_deg| GravityStation {
        travel_deg, torch_to_gravity_deg: 0.0, workpiece_deg: None,
    });
    for station in &mut stations {
        let row: Vec<_> = lines.next().ok_or(bad)?.split_whitespace().collect();
        let (travel, gravity, angle) = match (motion, row.as_slice()) {
            (WorkpieceMotion::FixedPipe, ["STATION", travel, "TORCH_TO_GRAVITY_DEG", gravity]) => (*travel, *gravity, None),
            (WorkpieceMotion::RotatedPipe, ["STATION", travel, "TORCH_TO_GRAVITY_DEG", gravity, "WORKPIECE_DEG", angle]) =>
                (*travel, *gravity, Some(number(angle)?)),
            _ => return Err(bad.into()),
        };
        if travel.parse::<u16>() != Ok(station.travel_deg) { return Err(bad.into()); }
        station.torch_to_gravity_deg = number(gravity)?;
        station.workpiece_deg = angle;
    }
    Ok(WorkpieceReview { motion, gravity_direction, rotation, stations })
}

/// Independent grammar and state checks, including identifiers, pass order
/// and exact continuity of the air moves. No controller output.
pub fn parse_sequence(text:&str) -> Result<Sequence,String> {
    let bad = "malformed or incomplete weld sequence";
    let (body,digest) = text.rsplit_once("END ").ok_or(bad)?;
    if digest.strip_suffix('\n')!=Some(fingerprint(body.as_bytes()).as_str()) { return Err(bad.into()); }
    let mut lines = body.lines().peekable();
    if lines.next()!=Some(HEADER) { return Err(bad.into()); }
    let header:Vec<_> = lines.next().ok_or(bad)?.split_whitespace().collect();
    let ["SOURCE",fp,"PROCEDURE",procedure,"RUNS",number] = header.as_slice() else { return Err(bad.into()) };
    let n = number.parse::<usize>().map_err(|_|bad)?;
    if n==0 || !valid_id(procedure) || fp.len()!=16 || !fp.bytes().all(|b|b.is_ascii_hexdigit()) {
        return Err(bad.into());
    }
    let workpiece = if lines.peek().is_some_and(|line| line.starts_with("WORKPIECE ")) {
        Some(read_workpiece(&mut lines)?)
    } else {
        None
    };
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
    let mut sequence = Sequence {procedure:procedure.to_string(),fingerprint:fp.to_string(),segments,workpiece:None};
    if let Some(workpiece) = workpiece {
        sequence.describe_pipe(workpiece.motion, workpiece.gravity_direction)?;
        if sequence.workpiece != Some(workpiece) {
            return Err("workpiece rotation or gravity stations disagree with reviewed torch poses".into());
        }
    }
    Ok(sequence)
}

