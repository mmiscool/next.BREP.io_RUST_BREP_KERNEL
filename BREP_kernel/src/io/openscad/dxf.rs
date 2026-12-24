//! A DXF drawing read for `import()`: the outlines of its flat entities,
//! exactly (lines, circular and elliptical arcs, circles, ellipses and light
//! polylines), joined end to end into closed loops, read as OpenSCAD reads
//! them: a polyline's bulges are drawn straight, and one outline left open
//! is closed by a straight line, each with a warning.
//!
//! Written from the public description of the DXF format: a file is a list of
//! pairs, a group code line then a value line; entities stand in the
//! `ENTITIES` section, each opened by group code 0 with its type. Only the
//! group codes an outline needs are read: 8 (layer), 10/20 (first point or
//! centre), 11/21 (second point, or an ellipse's major axis), 40 (radius, or
//! an ellipse's axis ratio), 41/42 (an ellipse's parameters), 42 (a polyline
//! vertex's bulge), 43 (a polyline's width), 50/51 (an arc's angles in
//! degrees, counter-clockwise), 70 (polyline flags; 1 closed),
//! 210/220/230 (the extrusion direction).
//!
//! Entities with no outline (text, dimensions, points) are passed over by
//! name; ones this reader does not draw (block inserts, splines, 3D faces,
//! and the older POLYLINE, from which OpenSCAD reads no outline) refuse the
//! file by name rather than lose part of it.

use std::f64::consts::PI;

use super::drawing::{ellipse_point, DrawingLoop, DrawingSegment};

/// How `import()` placed the drawing: only entities on `layer` (all when
/// none), each point moved by `-origin` and then scaled by `scale`.
#[derive(Clone, Debug)]
pub struct DrawingPlacement {
    pub layer: Option<String>,
    pub origin: [f64; 2],
    pub scale: f64,
}

/// The pieces read, before they are joined.
enum Piece {
    Open(DrawingSegment),
    Closed(DrawingLoop),
}

/// The closed outlines of a DXF drawing, and warnings: entity types passed
/// over (they draw no outline), bulges drawn straight, an outline closed.
/// Refuses, with the reason, a file that is not a DXF drawing, an entity
/// this reader does not draw, and outlines that cannot be closed.
pub fn read_dxf(text: &str, placement: &DrawingPlacement) -> Result<(Vec<DrawingLoop>, Vec<String>), String> {
    let pairs = pairs(text)?;
    let mut pieces = Vec::new();
    let mut warnings = Vec::new();
    let mut passed: Vec<&str> = Vec::new();
    let mut in_entities = false;
    let mut k = 0;
    while k < pairs.len() {
        let (code, value) = (pairs[k].0, pairs[k].1);
        k += 1;
        if code != 0 {
            continue;
        }
        if value == "SECTION" {
            in_entities = pairs.get(k).is_some_and(|&(c, v)| c == 2 && v == "ENTITIES");
            continue;
        }
        if value == "ENDSEC" {
            in_entities = false;
            continue;
        }
        if !in_entities || value == "EOF" {
            continue;
        }
        // The entity's own pairs, up to the next group code 0.
        let start = k;
        while k < pairs.len() && pairs[k].0 != 0 {
            k += 1;
        }
        let fields = &pairs[start..k];
        let on_layer = |fields: &[(i32, &str)]| match &placement.layer {
            None => true,
            Some(layer) => fields.iter().any(|&(c, v)| c == 8 && v == layer),
        };
        match value {
            "LINE" | "ARC" | "CIRCLE" | "ELLIPSE" | "LWPOLYLINE" => {
                if on_layer(fields) {
                    flat(fields, value)?;
                    pieces.extend(entity(value, fields, &mut warnings)?);
                }
            }
            "POLYLINE" => return Err("the drawing holds a POLYLINE, from which OpenSCAD reads no outline".into()),
            "TEXT" | "MTEXT" | "DIMENSION" | "POINT" | "VIEWPORT" | "ATTDEF" | "ATTRIB" | "LEADER" | "HATCH" | "SOLID" => {
                if !passed.contains(&value) {
                    passed.push(value);
                    warnings.push(format!("{value} entities draw no outline and are left out"));
                }
            }
            other => return Err(format!("the drawing holds a {other} entity, which is not read yet")),
        }
    }
    let place = |p: [f64; 2]| [(p[0] - placement.origin[0]) * placement.scale, (p[1] - placement.origin[1]) * placement.scale];
    let s = placement.scale;
    if !(s.is_finite() && s > 0.0) {
        return Err("the scale is not a positive number".into());
    }
    let placed: Vec<Piece> = pieces
        .into_iter()
        .map(|piece| match piece {
            Piece::Open(g) => Piece::Open(g.moved(place, |v| [v[0] * s, v[1] * s], Some(s))),
            Piece::Closed(DrawingLoop::Circle { center, radius }) => Piece::Closed(DrawingLoop::Circle { center: place(center), radius: radius * s }),
            Piece::Closed(DrawingLoop::Ellipse { center, u, v }) => {
                Piece::Closed(DrawingLoop::Ellipse { center: place(center), u: [u[0] * s, u[1] * s], v: [v[0] * s, v[1] * s] })
            }
            Piece::Closed(DrawingLoop::Path(segments)) => Piece::Closed(DrawingLoop::Path(segments.into_iter().map(|g| g.moved(place, |v| [v[0] * s, v[1] * s], Some(s))).collect())),
        })
        .collect();
    Ok((join(placed, &mut warnings)?, warnings))
}

/// The pairs of the file: a group code line, then its value line.
fn pairs(text: &str) -> Result<Vec<(i32, &str)>, String> {
    let lines: Vec<&str> = text.lines().map(str::trim).collect();
    let mut out = Vec::with_capacity(lines.len() / 2);
    for chunk in lines.chunks(2) {
        let [code, value] = chunk else { break };
        let code: i32 = code.parse().map_err(|_| format!("'{code}' is not a DXF group code"))?;
        out.push((code, *value));
    }
    if !out.iter().any(|&(c, v)| c == 0 && v == "EOF") && !out.iter().any(|&(c, v)| c == 0 && v == "SECTION") {
        return Err("the file is not a DXF drawing".into());
    }
    Ok(out)
}

fn number(fields: &[(i32, &str)], code: i32) -> Result<f64, String> {
    let (_, v) = fields.iter().find(|&&(c, _)| c == code).ok_or_else(|| format!("group code {code} is missing"))?;
    let x: f64 = v.parse().map_err(|_| format!("'{v}' (group code {code}) is not a number"))?;
    if x.is_finite() { Ok(x) } else { Err(format!("group code {code} is not a finite number")) }
}

fn int(fields: &[(i32, &str)], code: i32) -> Option<i64> {
    fields.iter().find(|&&(c, _)| c == code).and_then(|(_, v)| v.parse().ok())
}

/// The entity lies in the drawing's plane: its extrusion direction (210,
/// 220, 230) is +Z, as written by default. Any other direction places the
/// outline in a plane of its own, which is refused.
fn flat(fields: &[(i32, &str)], kind: &str) -> Result<(), String> {
    let n = [number(fields, 210).unwrap_or(0.0), number(fields, 220).unwrap_or(0.0), number(fields, 230).unwrap_or(1.0)];
    if n[0] == 0.0 && n[1] == 0.0 && n[2] > 0.0 {
        Ok(())
    } else {
        Err(format!("a {kind} is drawn in a plane other than the drawing's (extrusion direction {n:?})"))
    }
}

fn polar(center: [f64; 2], radius: f64, degrees: f64) -> [f64; 2] {
    let t = degrees.to_radians();
    [center[0] + radius * t.cos(), center[1] + radius * t.sin()]
}

fn entity(kind: &str, fields: &[(i32, &str)], warnings: &mut Vec<String>) -> Result<Vec<Piece>, String> {
    let point = |x: i32, y: i32| -> Result<[f64; 2], String> { Ok([number(fields, x)?, number(fields, y)?]) };
    Ok(match kind {
        "LINE" => {
            let (a, b) = (point(10, 20)?, point(11, 21)?);
            if a == b { vec![] } else { vec![Piece::Open(DrawingSegment::Line { a, b })] }
        }
        "CIRCLE" => {
            let radius = number(fields, 40)?;
            if !(radius > 0.0) {
                return Err("a CIRCLE has no radius".into());
            }
            vec![Piece::Closed(DrawingLoop::Circle { center: point(10, 20)?, radius })]
        }
        "ARC" => {
            let (center, radius) = (point(10, 20)?, number(fields, 40)?);
            if !(radius > 0.0) {
                return Err("an ARC has no radius".into());
            }
            let (from, to) = (number(fields, 50)?, number(fields, 51)?);
            let sweep = (to - from).rem_euclid(360.0);
            if sweep == 0.0 {
                vec![Piece::Closed(DrawingLoop::Circle { center, radius })]
            } else {
                vec![Piece::Open(DrawingSegment::Arc { center, radius, a: polar(center, radius, from), b: polar(center, radius, from + sweep) })]
            }
        }
        "ELLIPSE" => {
            let (center, major, ratio) = (point(10, 20)?, point(11, 21)?, number(fields, 40)?);
            let (t0, t1) = (number(fields, 41).unwrap_or(0.0), number(fields, 42).unwrap_or(2.0 * PI));
            if !(ratio > 0.0) || major == [0.0, 0.0] {
                return Err("an ELLIPSE has no extent".into());
            }
            let (u, v) = (major, [-major[1] * ratio, major[0] * ratio]);
            if ((t1 - t0).rem_euclid(2.0 * PI)).min(2.0 * PI - (t1 - t0).rem_euclid(2.0 * PI)) <= 1e-12 {
                vec![Piece::Closed(DrawingLoop::Ellipse { center, u, v })]
            } else {
                // From parameter 41 to 42, counter-clockwise.
                let sweep = (t1 - t0).rem_euclid(2.0 * PI);
                let (a, b) = (ellipse_point(center, u, v, t0), ellipse_point(center, u, v, t0 + sweep));
                vec![Piece::Open(DrawingSegment::EllipseArc { center, u, v, a, b })]
            }
        }
        "LWPOLYLINE" => {
            // Its vertices in order: each 10 opens one, and its 20 follows.
            let mut points: Vec<[f64; 2]> = Vec::new();
            let mut x: Option<f64> = None;
            for &(c, v) in fields {
                let parse = || v.parse::<f64>().map_err(|_| format!("'{v}' (group code {c}) is not a number"));
                match c {
                    10 => x = Some(parse()?),
                    20 => points.push([x.take().ok_or("an LWPOLYLINE vertex has no x")?, parse()?]),
                    42 if parse()? != 0.0 => {
                        let p = points.last().ok_or("an LWPOLYLINE bulge comes before its vertex")?;
                        warnings.push(format!("the LWPOLYLINE bulge at ({}, {}) is drawn straight, as OpenSCAD draws it (the file's bulge arc is not kept)", p[0], p[1]));
                    }
                    43 if parse()? != 0.0 => return Err("an LWPOLYLINE with a width is not a single outline".into()),
                    _ => {}
                }
            }
            polyline(&points, int(fields, 70).unwrap_or(0) & 1 == 1)
        }
        _ => unreachable!("entity() is called for the entities it reads"),
    })
}

/// A polyline's segments: a line from each vertex to the next; closed, also
/// from the last back to the first, and then it is one loop.
fn polyline(points: &[[f64; 2]], closed: bool) -> Vec<Piece> {
    let n = points.len();
    let spans = if closed { n } else { n.saturating_sub(1) };
    let segments: Vec<DrawingSegment> =
        (0..spans).map(|k| (points[k], points[(k + 1) % n])).filter(|(p, q)| p != q).map(|(a, b)| DrawingSegment::Line { a, b }).collect();
    if closed && !segments.is_empty() { vec![Piece::Closed(DrawingLoop::Path(segments))] } else { segments.into_iter().map(Piece::Open).collect() }
}

/// The distance along each axis within which a sketch joins two ends
/// (the sketch feature's own join tolerance): a closing line shorter than
/// that would vanish, so such ends are joined instead.
const SKETCH_JOIN: f64 = 1e-5;

/// Joins open segments end to end into closed loops. Ends within the
/// kernel's tolerance (1e-7 of the drawing's diagonal) are one joint, and
/// every end there takes the joint's first point, so joined segments share
/// it exactly. Each joint must join exactly two ends. One outline left open
/// (two ends alone) is closed by a straight line, as OpenSCAD closes it,
/// with a warning; more ends alone, or three or more at a joint (a branch,
/// or a segment drawn twice), leave the outline ambiguous and are refused.
fn join(pieces: Vec<Piece>, warnings: &mut Vec<String>) -> Result<Vec<DrawingLoop>, String> {
    let mut loops = Vec::new();
    let mut open = Vec::new();
    for piece in pieces {
        match piece {
            Piece::Closed(l) => loops.push(l),
            Piece::Open(s) => open.push(s),
        }
    }
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in open.iter().flat_map(|s| [s.start(), s.end()]) {
        for k in 0..2 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let eps = 1e-7 * (hi[0] - lo[0]).hypot(hi[1] - lo[1]);
    let near = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]) <= eps;
    // Joints: (point, ends there).
    let mut joints: Vec<([f64; 2], usize)> = Vec::new();
    let mut joint_of = |p: [f64; 2]| -> usize {
        match joints.iter().position(|&(q, _)| near(p, q)) {
            Some(k) => {
                joints[k].1 += 1;
                k
            }
            None => {
                joints.push((p, 1));
                joints.len() - 1
            }
        }
    };
    let mut ends: Vec<[usize; 2]> = open.iter().map(|s| [joint_of(s.start()), joint_of(s.end())]).collect();
    let alone: Vec<usize> = (0..joints.len()).filter(|&k| joints[k].1 == 1).collect();
    if let [a, b] = alone[..] {
        let (p, q) = (joints[a].0, joints[b].0);
        if (p[0] - q[0]).abs() <= SKETCH_JOIN && (p[1] - q[1]).abs() <= SKETCH_JOIN {
            // Too close for a line of their own: the ends become one joint.
            warnings.push(format!("an outline open from ({}, {}) to ({}, {}) is closed by joining its ends", p[0], p[1], q[0], q[1]));
            for e in ends.iter_mut().flatten() {
                if *e == b {
                    *e = a;
                }
            }
            joints[a].1 = 2;
            joints[b].1 = 2;
        } else {
            warnings.push(format!("an outline open from ({}, {}) to ({}, {}) is closed by a straight line, as OpenSCAD closes it", p[0], p[1], q[0], q[1]));
            open.push(DrawingSegment::Line { a: p, b: q });
            ends.push([a, b]);
            joints[a].1 += 1;
            joints[b].1 += 1;
        }
    }
    if let Some(&(p, n)) = joints.iter().find(|&&(_, n)| n != 2) {
        return Err(if n == 1 {
            format!("{} outline ends are left open, one at ({}, {})", alone.len(), p[0], p[1])
        } else {
            format!("{n} outline ends meet at ({}, {}); an outline there branches or is drawn twice", p[0], p[1])
        });
    }
    for (s, [a, b]) in open.iter_mut().zip(&ends) {
        let (pa, pb) = (joints[*a].0, joints[*b].0);
        *s = s.with_ends(pa, pb);
    }
    // Two segments between the same two joints that are the same line or arc.
    for i in 0..open.len() {
        for j in i + 1..open.len() {
            let same_ends = ends[i] == ends[j] || ends[i] == [ends[j][1], ends[j][0]];
            let same_curve = match (&open[i], &open[j]) {
                (DrawingSegment::Line { .. }, DrawingSegment::Line { .. }) => true,
                (DrawingSegment::Arc { center: c, radius: r, .. }, DrawingSegment::Arc { center: d, radius: q, .. }) => {
                    near(*c, *d) && (r - q).abs() <= eps && ends[i] == ends[j]
                }
                (DrawingSegment::EllipseArc { center: c, u, v, .. }, DrawingSegment::EllipseArc { center: d, u: w, v: x, .. }) => {
                    near(*c, *d) && near(*u, *w) && near(*v, *x) && ends[i] == ends[j]
                }
                _ => false,
            };
            if same_ends && same_curve {
                let p = open[i].start();
                return Err(format!("a segment from ({}, {}) is drawn twice", p[0], p[1]));
            }
        }
    }
    let mut used = vec![false; open.len()];
    for first in 0..open.len() {
        if used[first] {
            continue;
        }
        used[first] = true;
        let begin = ends[first][0];
        let mut at = ends[first][1];
        let mut chain = vec![open[first].clone()];
        while at != begin {
            let k = (0..open.len()).find(|&k| !used[k] && ends[k].contains(&at)).expect("every joint joins two ends");
            used[k] = true;
            at = if ends[k][0] == at { ends[k][1] } else { ends[k][0] };
            chain.push(open[k].clone());
        }
        loops.push(DrawingLoop::Path(chain));
    }
    Ok(loops)
}

