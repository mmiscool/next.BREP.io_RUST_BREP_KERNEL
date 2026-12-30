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
//! 210/220/230 (the extrusion direction). `dxf_dim()` and `dxf_cross()` read
//! a dimension's measure and the crossing of two lines from the same pairs.
//!
//! An `INSERT` draws a block of the `BLOCKS` section (2 its name): the
//! block's base point (its 10/20) goes to the insert's 10/20, scaled by 41/42
//! and turned by 50 about it. Blocks may hold inserts. As OpenSCAD does: a
//! block is what the file has defined of it before the insert (two of one
//! name add up, the last one's base point holding), an insert's columns and
//! rows (70/71) are one copy, and an entity's own plane (210/220/230) is the
//! drawing's; each with a warning that says what the file holds beyond it.
//!
//! Entities with no outline (text, dimensions, points) are passed over by
//! name; ones this reader does not draw (splines, 3D faces, and the older
//! POLYLINE, from which OpenSCAD reads no outline) refuse the file by name
//! rather than lose part of it.

use std::f64::consts::PI;

use super::drawing::{ellipse_point, DrawingLoop, DrawingSegment};
use super::functions::{cos_deg, sin_deg};
use super::offset_curve::uncrossed;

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

/// The pieces the drawing's entities on `layer` (all when none) draw, as the
/// file has them, and the warnings of reading them.
fn drawn(text: &str, layer: Option<&str>) -> Result<(Vec<Piece>, Vec<String>), String> {
    let pairs = pairs(text)?;
    let (entities, blocks) = contents(&pairs);
    let mut reader = Reader { blocks: &blocks, pieces: Vec::new(), warnings: Vec::new(), depth: 0, drawn: 0 };
    for (k, entity) in entities.iter().enumerate() {
        // The layer counts in the drawing itself: what a block holds is drawn
        // with its insert, whatever its own layers, as OpenSCAD draws it.
        let on_layer = layer.is_none_or(|layer| entity.fields.iter().any(|&(c, v)| c == 8 && v == layer));
        reader.entity(&entities, k, &Placed::AS_DRAWN, on_layer)?;
    }
    Ok((reader.pieces, reader.warnings))
}

/// The closed outlines of a DXF drawing, and warnings: entity types passed
/// over (they draw no outline), bulges drawn straight, an outline closed.
/// Refuses, with the reason, a file that is not a DXF drawing, an entity
/// this reader does not draw, and outlines that cannot be closed.
pub fn read_dxf(text: &str, placement: &DrawingPlacement) -> Result<(Vec<DrawingLoop>, Vec<String>), String> {
    let (pieces, mut warnings) = drawn(text, placement.layer.as_deref())?;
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
    let mut loops = Vec::new();
    for l in join(placed, &mut warnings)? {
        // An outline that crosses itself fills even-odd, as the drawing's
        // outlines do among each other: its parts that do not, in its place.
        let parts = match &l {
            DrawingLoop::Path(outline) => uncrossed(outline, 1e-7 * diagonal(outline), 1.0 / GRID),
            _ => None,
        };
        match parts {
            Some(parts) => loops.extend(parts.into_iter().map(DrawingLoop::Path)),
            None => loops.push(l),
        }
    }
    Ok((loops, warnings))
}

/// `dxf_dim()`: the measure of the first dimension of the file (of a block
/// too, where the block stands) that has `name` as its text (1) and lies on
/// `placement`'s layer; an empty name is any. The type (70, its low three
/// bits) says what is measured between the definition points 13, 14, 15 and
/// 10: a length along the angle 50, a length, an angle in degrees, a radius
/// or diameter, or the ordinate of one point. As OpenSCAD reads them: a code
/// that is missing is 0, only an ordinate counts from the origin, and an angle
/// is that between the scaled directions, not folded under 180. `Err` says
/// why there is no such value; a file that cannot be read is `None`.
pub fn dxf_dimension(text_of_file: &str, name: &str, placement: &DrawingPlacement) -> Option<Result<f64, &'static str>> {
    let pairs = pairs(text_of_file).ok()?;
    let (entities, blocks) = contents(&pairs);
    let fields = entities
        .iter()
        .chain(blocks.iter().flat_map(|b| &b.entities))
        .filter(|e| e.kind == "DIMENSION")
        .filter(|e| name.is_empty() || text(e.fields, 1) == Some(name))
        .filter(|e| placement.layer.as_deref().is_none_or(|layer| text(e.fields, 8) == Some(layer)))
        .min_by_key(|e| e.at)
        .map(|e| e.fields);
    let Some(fields) = fields else { return Some(Err("is not in the drawing")) };
    let point = |k: i32| Some([optional(fields, 10 + k, 0.0).ok()?, optional(fields, 20 + k, 0.0).ok()?]);
    let (end, from, to, corner) = (point(0)?, point(3)?, point(4)?, point(5)?);
    let s = placement.scale;
    // Scaled first, then subtracted, as OpenSCAD does: a leg straight up or across
    // has a zero whose sign turns the angle by half a turn.
    let less = |a: [f64; 2], b: [f64; 2]| [a[0] * s - b[0] * s, a[1] * s - b[1] * s];
    let along = less(to, from);
    let kind = if fields.iter().any(|f| f.0 == 70) { int(fields, 70)? } else { 0 };
    Some(Ok(match kind & 7 {
        0 => {
            let angle = optional(fields, 50, 0.0).ok()?;
            (along[0] * cos_deg(angle) + along[1] * sin_deg(angle)).abs()
        }
        1 => along[0].hypot(along[1]),
        2 => {
            let other = less(end, corner);
            (along[0].atan2(along[1]) - other[0].atan2(other[1])).to_degrees().abs()
        }
        3 | 4 => {
            let across = less(end, corner);
            across[0].hypot(across[1])
        }
        6 => {
            let axis = if kind & 64 != 0 { 0 } else { 1 };
            (from[axis] - placement.origin[axis]) * s
        }
        _ => return Some(Err("is of a type OpenSCAD does not measure")),
    }))
}

/// OpenSCAD's grid, on which it puts the ends of a drawing's outlines (moved
/// and scaled) before it joins them.
const GRID: f64 = 1024.0;

fn cell(p: [f64; 2]) -> [f64; 2] {
    p.map(|x| (x * GRID).round())
}

/// Whether two ends are one to OpenSCAD: in one cell, or in cells side by side.
fn one(p: [f64; 2], q: [f64; 2]) -> bool {
    let (p, q) = (cell(p), cell(q));
    (p[0] - q[0]).abs() <= 1.0 && (p[1] - q[1]).abs() <= 1.0
}

/// `dxf_cross()`: where the first two straight lines that stand alone in the
/// drawing (no other outline goes on from their ends) meet, extended if need
/// be. Which lines those are, and whether they are parallel, is told as
/// OpenSCAD tells it, by the ends' places on its grid; the point is the
/// lines' own, not the grid's. A line without length is passed over (OpenSCAD
/// counts it and finds no crossing). `Ok(None)` where there is none.
pub fn dxf_cross(text: &str, placement: &DrawingPlacement) -> Result<Option<[f64; 2]>, String> {
    let pieces = drawn(text, placement.layer.as_deref())?.0;
    let place = |p: [f64; 2]| [(p[0] - placement.origin[0]) * placement.scale, (p[1] - placement.origin[1]) * placement.scale];
    let ends: Vec<[[f64; 2]; 2]> =
        pieces.iter().filter_map(|piece| if let Piece::Open(g) = piece { Some([place(g.start()), place(g.end())]) } else { None }).collect();
    if ends.iter().flatten().flatten().any(|x| !x.is_finite()) {
        return Ok(None);
    }
    let straight = pieces.iter().filter(|p| matches!(p, Piece::Open(_))).map(|p| matches!(p, Piece::Open(DrawingSegment::Line { .. })));
    let mut alone = straight.enumerate().filter(|&(k, line)| {
        line && !ends.iter().enumerate().any(|(j, other)| j != k && other.iter().any(|&q| ends[k].iter().any(|&p| one(p, q))))
    });
    let (Some((first, _)), Some((second, _))) = (alone.next(), alone.next()) else { return Ok(None) };
    let ([a, b], [c, d]) = (ends[first], ends[second]);
    let less = |p: [f64; 2], q: [f64; 2]| [p[0] - q[0], p[1] - q[1]];
    let cross = |u: [f64; 2], v: [f64; 2]| u[0] * v[1] - u[1] * v[0];
    let (u, v) = (less(b, a), less(d, c));
    let turn = cross(u, v);
    if turn == 0.0 || cross(less(cell(b), cell(a)), less(cell(d), cell(c))) == 0.0 {
        return Ok(None);
    }
    let t = cross(less(c, a), v) / turn;
    Ok(Some([a[0] + t * u[0], a[1] + t * u[1]]))
}

/// An entity: its type, its pairs up to the next group code 0, and where
/// among the file's pairs it stands.
struct Entity<'p, 't> {
    kind: &'t str,
    fields: &'p [(i32, &'t str)],
    at: usize,
}

/// A block: its name, its own pairs, what it draws, and the pairs of the file
/// it takes up.
struct Block<'p, 't> {
    name: &'t str,
    fields: &'p [(i32, &'t str)],
    entities: Vec<Entity<'p, 't>>,
    span: std::ops::Range<usize>,
}

/// The entities of the drawing, and the blocks the file defines.
fn contents<'p, 't>(pairs: &'p [(i32, &'t str)]) -> (Vec<Entity<'p, 't>>, Vec<Block<'p, 't>>) {
    let (mut entities, mut blocks) = (Vec::new(), Vec::new());
    let mut section = "";
    let mut block: Option<Block> = None;
    let mut k = 0;
    while k < pairs.len() {
        let (code, kind) = pairs[k];
        k += 1;
        if code != 0 {
            continue;
        }
        let at = k;
        while k < pairs.len() && pairs[k].0 != 0 {
            k += 1;
        }
        let fields = &pairs[at..k];
        match kind {
            "SECTION" => section = fields.first().filter(|f| f.0 == 2).map_or("", |f| f.1),
            "ENDSEC" | "EOF" => section = "",
            _ if section == "ENTITIES" => entities.push(Entity { kind, fields, at }),
            "BLOCK" if section == "BLOCKS" => block = Some(Block { name: text(fields, 2).unwrap_or(""), fields, entities: Vec::new(), span: at..at }),
            "ENDBLK" => {
                if let Some(mut done) = block.take() {
                    done.span.end = at;
                    blocks.push(done);
                }
            }
            _ => {
                if let Some(block) = &mut block {
                    block.entities.push(Entity { kind, fields, at });
                }
            }
        }
    }
    (entities, blocks)
}

/// Where a block's insert puts what the block holds.
struct Placed {
    map: [[f64; 3]; 2],
    /// The scale, when it is the same along every direction: arcs stay arcs.
    even: Option<f64>,
    /// Whether it turns a counter-clockwise curve clockwise.
    mirrored: bool,
}

impl Placed {
    const AS_DRAWN: Placed = Placed { map: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], even: Some(1.0), mirrored: false };

    fn linear(&self, v: [f64; 2]) -> [f64; 2] {
        self.map.map(|r| r[0] * v[0] + r[1] * v[1])
    }

    fn at(&self, p: [f64; 2]) -> [f64; 2] {
        self.map.map(|r| r[0] * p[0] + r[1] * p[1] + r[2])
    }

    fn segment(&self, g: DrawingSegment) -> DrawingSegment {
        match g {
            // A mirrored arc runs clockwise, so counter-clockwise from its other end.
            DrawingSegment::Arc { center, radius, a, b } if self.mirrored && self.even.is_some() => {
                DrawingSegment::Arc { center: self.at(center), radius: radius * self.even.unwrap_or(1.0), a: self.at(b), b: self.at(a) }
            }
            g => g.moved(|p| self.at(p), |v| self.linear(v), self.even),
        }
    }

    fn piece(&self, piece: Piece) -> Piece {
        match piece {
            Piece::Open(g) => Piece::Open(self.segment(g)),
            Piece::Closed(DrawingLoop::Circle { center, radius }) => Piece::Closed(match self.even {
                Some(s) => DrawingLoop::Circle { center: self.at(center), radius: radius * s },
                None => DrawingLoop::Ellipse { center: self.at(center), u: self.linear([radius, 0.0]), v: self.linear([0.0, radius]) },
            }),
            Piece::Closed(DrawingLoop::Ellipse { center, u, v }) => {
                Piece::Closed(DrawingLoop::Ellipse { center: self.at(center), u: self.linear(u), v: self.linear(v) })
            }
            Piece::Closed(DrawingLoop::Path(segments)) => Piece::Closed(DrawingLoop::Path(segments.into_iter().map(|g| self.segment(g)).collect())),
        }
    }
}

/// How many entities inserts may draw, and how deep blocks may hold one
/// another: a few lines can ask for more than any drawing has.
const DRAWN_LIMIT: usize = 50_000;
const DEPTH_LIMIT: usize = 64;

struct Reader<'b, 'p, 't> {
    blocks: &'b [Block<'p, 't>],
    pieces: Vec<Piece>,
    warnings: Vec<String>,
    /// How many blocks hold what is being drawn.
    depth: usize,
    drawn: usize,
}

impl<'p, 't> Reader<'_, 'p, 't> {
    /// Told once, however many copies of a block it holds for.
    fn warn(&mut self, warning: String) {
        if !self.warnings.contains(&warning) {
            self.warnings.push(warning);
        }
    }

    /// Draws `list[k]`; one that is not `shown` is only looked at for what
    /// this reader cannot read.
    fn entity(&mut self, list: &[Entity<'p, 't>], k: usize, placed: &Placed, shown: bool) -> Result<(), String> {
        let Entity { kind, fields, at } = list[k];
        if self.depth > 0 {
            self.drawn += 1;
            if self.drawn > DRAWN_LIMIT {
                return Err(format!("its block inserts draw more than {DRAWN_LIMIT} entities"));
            }
        }
        match kind {
            "LINE" | "ARC" | "CIRCLE" | "ELLIPSE" | "LWPOLYLINE" => {
                if shown {
                    let mut warnings = Vec::from_iter(tilted(fields, kind));
                    for piece in entity(kind, fields, &mut warnings)? {
                        self.pieces.push(if self.depth == 0 { piece } else { placed.piece(piece) });
                    }
                    warnings.into_iter().for_each(|w| self.warn(w));
                }
            }
            "INSERT" => {
                if shown {
                    self.insert(fields, at, placed)?;
                }
            }
            "POLYLINE" => return Err("the drawing holds a POLYLINE, from which OpenSCAD reads no outline".into()),
            "TEXT" | "MTEXT" | "DIMENSION" | "POINT" | "VIEWPORT" | "ATTDEF" | "ATTRIB" | "LEADER" | "HATCH" | "SOLID" => {
                self.warn(format!("{kind} entities draw no outline and are left out"));
            }
            // The end of an insert's attributes.
            "SEQEND" if list[..k].iter().rev().find(|e| e.kind != "ATTRIB").is_some_and(|e| e.kind == "INSERT") => {}
            other => return Err(format!("the drawing holds a {other} entity, which is not read yet")),
        }
        Ok(())
    }

    /// Draws the block an insert at the pair `at` names, as far as the file
    /// has defined it there. So no block is ever drawn inside itself.
    fn insert(&mut self, fields: &[(i32, &str)], at: usize, outer: &Placed) -> Result<(), String> {
        let name = text(fields, 2).ok_or("an INSERT names no block")?;
        let blocks = self.blocks;
        let named = || blocks.iter().filter(|b| b.name == name);
        if named().any(|b| b.span.contains(&at)) {
            return Err(format!("the block '{name}' contains itself"));
        }
        if self.depth == DEPTH_LIMIT {
            return Err(format!("its blocks hold one another more than {DEPTH_LIMIT} deep"));
        }
        if let Some(warning) = tilted(fields, "INSERT") {
            self.warn(warning);
        }
        let defined: Vec<&Block> = named().filter(|b| b.span.end <= at).collect();
        let Some(last) = defined.last() else {
            self.warn(if named().next().is_some() {
                format!("the drawing defines the block '{name}' after an INSERT of it; OpenSCAD draws nothing there, and so does this import")
            } else {
                format!("the block '{name}' is not in the drawing; its INSERT draws nothing")
            });
            return Ok(());
        };
        if defined.len() > 1 {
            self.warn(format!("the drawing defines the block '{name}' {} times; OpenSCAD draws them together, and so does this import", defined.len()));
        }
        let base = [optional(last.fields, 10, 0.0)?, optional(last.fields, 20, 0.0)?];
        let to = [number(fields, 10)?, number(fields, 20)?];
        let scale = [optional(fields, 41, 1.0)?, optional(fields, 42, 1.0)?];
        let angle = optional(fields, 50, 0.0)?;
        if scale[0] == 0.0 || scale[1] == 0.0 {
            self.warn(format!("an INSERT of the block '{name}' has a scale of zero; it draws nothing"));
            return Ok(());
        }
        let count = |code| int(fields, code).unwrap_or(1).max(1);
        let (columns, rows) = (count(70), count(71));
        if columns > 1 || rows > 1 {
            self.warn(format!("the drawing has {columns} x {rows} copies of the block '{name}'; OpenSCAD draws one, and so does this import"));
        }
        let (sin, cos) = (sin_deg(angle), cos_deg(angle));
        // Where the block's x and y directions go, then its origin.
        let (x, y) = ([cos * scale[0], sin * scale[0]], [-sin * scale[1], cos * scale[1]]);
        let origin = outer.at([to[0] - x[0] * base[0] - y[0] * base[1], to[1] - x[1] * base[0] - y[1] * base[1]]);
        let (x, y) = (outer.linear(x), outer.linear(y));
        let placed = Placed {
            map: [[x[0], y[0], origin[0]], [x[1], y[1], origin[1]]],
            even: outer.even.filter(|_| scale[0].abs() == scale[1].abs()).map(|s| s * scale[0].abs()),
            mirrored: outer.mirrored != (scale[0] * scale[1] < 0.0),
        };
        self.depth += 1;
        for block in defined {
            for k in 0..block.entities.len() {
                self.entity(&block.entities, k, &placed, true)?;
            }
        }
        self.depth -= 1;
        Ok(())
    }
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

/// A number the file may leave out.
fn optional(fields: &[(i32, &str)], code: i32, default: f64) -> Result<f64, String> {
    if fields.iter().any(|f| f.0 == code) { number(fields, code) } else { Ok(default) }
}

fn text<'t>(fields: &[(i32, &'t str)], code: i32) -> Option<&'t str> {
    fields.iter().find(|f| f.0 == code).map(|f| f.1)
}

fn int(fields: &[(i32, &str)], code: i32) -> Option<i64> {
    fields.iter().find(|&&(c, _)| c == code).and_then(|(_, v)| v.parse().ok())
}

/// The warning for an entity whose extrusion direction (210, 220, 230) is not
/// +Z, the default: the file places it in a plane of its own, which OpenSCAD
/// does not read.
fn tilted(fields: &[(i32, &str)], kind: &str) -> Option<String> {
    let n = [number(fields, 210).unwrap_or(0.0), number(fields, 220).unwrap_or(0.0), number(fields, 230).unwrap_or(1.0)];
    (!(n[0] == 0.0 && n[1] == 0.0 && n[2] > 0.0)).then(|| {
        format!("the file draws a {kind} in a plane other than the drawing's (extrusion direction {n:?}); OpenSCAD draws it in the drawing's, and so does this import")
    })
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

/// The diagonal of the box round the segments' ends.
fn diagonal(segments: &[DrawingSegment]) -> f64 {
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in segments.iter().flat_map(|s| [s.start(), s.end()]) {
        for k in 0..2 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    (hi[0] - lo[0]).hypot(hi[1] - lo[1])
}

/// Joins open segments end to end into closed loops. Ends within the
/// kernel's tolerance (1e-7 of the drawing's diagonal) are one joint, and
/// every end there takes the joint's first point, so joined segments share
/// it exactly. Each joint must join exactly two ends. Two ends alone that are
/// one to OpenSCAD become one joint, with a warning that counts them and
/// gives the widest gap. One outline left open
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
    let eps = 1e-7 * diagonal(&open);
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
    let alone = |joints: &[([f64; 2], usize)]| -> Vec<usize> { (0..joints.len()).filter(|&k| joints[k].1 == 1).collect() };
    let left = alone(&joints);
    let mut joined: Vec<f64> = Vec::new();
    for &a in &left {
        let twins = |a: usize| -> Vec<usize> { left.iter().copied().filter(|&b| b != a && one(joints[a].0, joints[b].0)).collect() };
        // Only a pair: of three ends that near, which two meet is not known.
        let [b] = twins(a)[..] else { continue };
        if joints[a].1 != 1 || twins(b) != [a] || ends.iter().any(|e| e.contains(&a) && e.contains(&b)) {
            continue;
        }
        let straight = |k: usize| open.iter().zip(&ends).any(|(g, e)| e.contains(&k) && matches!(g, DrawingSegment::Line { .. }));
        let (p, q) = (joints[a].0, joints[b].0);
        // An arc keeps its ends: moved off its circle, it would be no arc.
        let (kept, gone) = if straight(b) || (p[0] - q[0]).abs().max((p[1] - q[1]).abs()) <= SKETCH_JOIN {
            (a, b)
        } else if straight(a) {
            (b, a)
        } else {
            continue;
        };
        joined.push((p[0] - q[0]).hypot(p[1] - q[1]));
        for e in ends.iter_mut().flatten().filter(|e| **e == gone) {
            *e = kept;
        }
        joints[a].1 = 2;
        joints[b].1 = 2;
    }
    if !joined.is_empty() {
        let largest = joined.iter().copied().fold(0.0, f64::max);
        warnings.push(format!("outline ends that miss each other are joined, as OpenSCAD joins them: gaps {}, the largest {largest:.2e}", joined.len()));
    }
    let alone = alone(&joints);
    if let [a, b] = alone[..] {
        let (p, q) = (joints[a].0, joints[b].0);
        warnings.push(format!("an outline open from ({}, {}) to ({}, {}) is closed by a straight line, as OpenSCAD closes it", p[0], p[1], q[0], q[1]));
        open.push(DrawingSegment::Line { a: p, b: q });
        ends.push([a, b]);
        joints[a].1 += 1;
        joints[b].1 += 1;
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

