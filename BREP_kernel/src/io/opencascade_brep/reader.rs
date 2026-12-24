//! The text of the format to its records: locations, curves, surfaces and
//! shapes. Tessellations are checked for shape and skipped: a face without a
//! surface is refused where it is used, not here.

use super::geometry::{Affine, Curve, Frame, Knots, Surface};
use crate::{Vec3, Vec4};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Orientation {
    Forward,
    Reversed,
    Internal,
    External,
}

impl Orientation {
    /// This orientation inside a parent of orientation `outer`.
    pub fn within(self, outer: Self) -> Self {
        match (outer, self) {
            (Self::Forward, own) => own,
            (Self::Reversed, Self::Forward) => Self::Reversed,
            (Self::Reversed, Self::Reversed) => Self::Forward,
            (Self::Reversed, own) => own,
            (outer, _) => outer,
        }
    }
}

/// A use of a shape record: its index, how it is turned, and its location
/// (0 is none).
#[derive(Clone, Copy, Debug)]
pub struct ShapeUse {
    pub shape: usize,
    pub orientation: Orientation,
    pub location: usize,
}

#[derive(Clone, Copy, Debug)]
pub struct Curve3dUse {
    pub curve: usize,
    pub location: usize,
    pub range: [f64; 2],
}

/// An edge's curve in the parameters of a surface; on a seam the first curve
/// is the forward use's and the second the reversed one's.
#[derive(Clone, Copy, Debug)]
pub struct PcurveUse {
    pub curves: [usize; 2],
    pub surface: usize,
    pub location: usize,
    pub range: [f64; 2],
}

#[derive(Clone, Debug)]
pub enum Kind {
    Vertex { tolerance: f64, point: Vec3 },
    Edge { tolerance: f64, degenerate: bool, curve: Option<Curve3dUse>, pcurves: Vec<PcurveUse> },
    Wire,
    /// `surface` 0 is a face that has only a triangulation.
    Face { surface: usize, location: usize },
    Shell,
    Solid,
    CompSolid,
    Compound,
}

impl Kind {
    pub fn name(&self) -> &'static str {
        match self {
            Kind::Vertex { .. } => "vertex",
            Kind::Edge { .. } => "edge",
            Kind::Wire => "wire",
            Kind::Face { .. } => "face",
            Kind::Shell => "shell",
            Kind::Solid => "solid",
            Kind::CompSolid => "compsolid",
            Kind::Compound => "compound",
        }
    }
}

#[derive(Clone, Debug)]
pub struct Shape {
    pub kind: Kind,
    pub children: Vec<ShapeUse>,
}

#[derive(Clone, Debug)]
pub struct Model {
    pub version: u8,
    pub locations: Vec<Affine>,
    pub curves2d: Vec<Curve>,
    pub curves: Vec<Curve>,
    pub surfaces: Vec<Surface>,
    /// In file order: a shape's children come before it.
    pub shapes: Vec<Shape>,
    pub root: ShapeUse,
}

impl Model {
    /// The number the file gives shape `index`.
    pub fn number(&self, index: usize) -> usize {
        self.shapes.len() - index
    }
}

struct Tokens<'t> {
    text: &'t str,
    /// Where the next token starts looking.
    at: usize,
    /// A token pushed back.
    pending: Option<&'t str>,
}

type Read<T> = Result<T, String>;

impl<'t> Tokens<'t> {
    fn next(&mut self) -> Read<&'t str> {
        if let Some(token) = self.pending.take() {
            return Ok(token);
        }
        let rest = &self.text[self.at..];
        let start = rest.len() - rest.trim_start_matches(|c: char| c.is_ascii_whitespace()).len();
        let token = rest[start..].split(|c: char| c.is_ascii_whitespace()).next().unwrap_or("");
        if token.is_empty() {
            return Err("the file ends early".into());
        }
        self.at += start + token.len();
        Ok(token)
    }

    fn line(&self) -> usize {
        self.text[..self.at].bytes().filter(|&b| b == b'\n').count() + 1
    }

    fn real(&mut self) -> Read<f64> {
        let token = self.next()?;
        token.parse::<f64>().ok().filter(|v| v.is_finite()).ok_or_else(|| format!("'{token}' is not a number"))
    }

    fn int(&mut self) -> Read<usize> {
        let token = self.next()?;
        token.parse().map_err(|_| format!("'{token}' is not a count or number"))
    }

    /// A count of records that each take at least one character.
    fn count(&mut self) -> Read<usize> {
        let n = self.int()?;
        if n > self.text.len() - self.at {
            return Err(format!("a count of {n} is more than the file holds"));
        }
        Ok(n)
    }

    fn flag(&mut self) -> Read<bool> {
        match self.next()? {
            "0" => Ok(false),
            "1" => Ok(true),
            token => Err(format!("'{token}' is not a flag")),
        }
    }

    fn range(&mut self) -> Read<[f64; 2]> {
        let range = [self.real()?, self.real()?];
        if range[0] > range[1] {
            return Err(format!("a range runs from {} to {}", range[0], range[1]));
        }
        Ok(range)
    }

    /// A point of `n` coordinates (2 or 3), z = 0 in the plane.
    fn point(&mut self, n: usize) -> Read<Vec3> {
        Ok(Vec3::new(self.real()?, self.real()?, if n == 3 { self.real()? } else { 0.0 }))
    }

    fn direction(&mut self, n: usize) -> Read<Vec3> {
        self.point(n)?.normalized().map_err(|_| "a direction has no length".to_string())
    }

    fn radius(&mut self, what: &str) -> Read<f64> {
        let r = self.real()?;
        if r > 0.0 { Ok(r) } else { Err(format!("{what} is {r}")) }
    }

    fn pole(&mut self, n: usize, rational: bool) -> Read<Vec4> {
        let point = self.point(n)?;
        let weight = if rational { self.radius("a pole's weight")? } else { 1.0 };
        Ok(Vec4::from_point(point, weight))
    }

    fn knot_runs(&mut self, n: usize) -> Read<Vec<(f64, usize)>> {
        (0..n).map(|_| Ok((self.real()?, self.int()?))).collect()
    }

    fn skip_reals(&mut self, n: usize) -> Read<()> {
        (0..n).try_for_each(|_| self.real().map(|_| ()))
    }

    fn continuity(&mut self) -> Read<()> {
        match self.next()? {
            "C0" | "C1" | "C2" | "C3" | "CN" | "G1" | "G2" => Ok(()),
            token => Err(format!("'{token}' is not a continuity order")),
        }
    }

    /// A curve number with the continuity order after it, which writers run
    /// together (`4CN`).
    fn number_and_continuity(&mut self) -> Read<usize> {
        let token = self.next()?;
        let digits = token.bytes().take_while(u8::is_ascii_digit).count();
        if digits < token.len() {
            self.pending = Some(&token[digits..]);
        }
        let number = token[..digits].parse().map_err(|_| format!("'{token}' is not a curve number"))?;
        self.continuity()?;
        Ok(number)
    }

    fn curve(&mut self, n: usize, depth: usize) -> Read<Curve> {
        if depth > 16 {
            return Err("a curve nests more than 16 deep".into());
        }
        // A 3D conic gives its normal before its axes.
        let axes = |t: &mut Self| -> Read<(Vec3, Vec3, Vec3)> {
            let p = t.point(n)?;
            if n == 3 {
                t.direction(3)?;
            }
            let (x, y) = (t.direction(n)?, t.direction(n)?);
            square(x, y)?;
            Ok((p, x, y))
        };
        Ok(match self.int()? {
            1 => Curve::Line { p: self.point(n)?, d: self.direction(n)? },
            2 => {
                let (c, x, y) = axes(self)?;
                let r = self.radius("a circle's radius")?;
                Curve::Ellipse { c, x: x.scale(r), y: y.scale(r) }
            }
            3 => {
                let (c, x, y) = axes(self)?;
                let (major, minor) = (self.radius("an ellipse's radius")?, self.radius("an ellipse's radius")?);
                Curve::Ellipse { c, x: x.scale(major), y: y.scale(minor) }
            }
            4 => {
                let (p, x, y) = axes(self)?;
                match self.real()? {
                    0.0 => Curve::Line { p, d: x },
                    f => Curve::Parabola { p, x: x.scale(0.25 / f), y },
                }
            }
            5 => {
                let (p, x, y) = axes(self)?;
                Curve::Hyperbola { p, x: x.scale(self.real()?), y: y.scale(self.real()?) }
            }
            6 => {
                let rational = self.flag()?;
                let degree = self.int()?;
                let knots = Knots::new(degree, &[(0.0, degree + 1), (1.0, degree + 1)], degree + 1, false)?;
                Curve::Spline { knots, poles: (0..=degree).map(|_| self.pole(n, rational)).collect::<Read<_>>()? }
            }
            7 => {
                let (rational, periodic) = (self.flag()?, self.flag()?);
                let (degree, poles, runs) = (self.int()?, self.count()?, self.count()?);
                let poles = (0..poles).map(|_| self.pole(n, rational)).collect::<Read<Vec<_>>>()?;
                Curve::Spline { knots: Knots::new(degree, &self.knot_runs(runs)?, poles.len(), periodic)?, poles }
            }
            // A trimmed curve keeps its base's parameters, and every use of a
            // curve states its range.
            8 => {
                self.range()?;
                self.curve(n, depth + 1)?
            }
            9 => {
                let distance = self.real()?;
                let direction = if n == 3 { self.direction(3)? } else { Vec3::new(0.0, 0.0, 1.0) };
                Curve::Offset { base: Box::new(self.curve(n, depth + 1)?), distance, direction }
            }
            kind => return Err(format!("curve type {kind} is not one of the format's (1 to 9)")),
        })
    }

    fn surface(&mut self, depth: usize) -> Read<Surface> {
        if depth > 16 {
            return Err("a surface nests more than 16 deep".into());
        }
        // The stored normal (or axis) comes before the x and y axes.
        let frame = |t: &mut Self| -> Read<Frame> {
            let p = t.point(3)?;
            let (z, x, y) = (t.direction(3)?, t.direction(3)?, t.direction(3)?);
            square(x, y)?;
            square(x, z)?;
            square(y, z)?;
            Ok(Frame { p, x, y, z })
        };
        Ok(match self.int()? {
            1 => Surface::Plane(frame(self)?),
            2 => Surface::Cylinder { frame: frame(self)?, radius: self.radius("a cylinder's radius")? },
            3 => {
                let (frame, radius, angle) = (frame(self)?, self.real()?, self.real()?);
                if radius < 0.0 || angle.sin().abs() < 1e-12 || angle.cos() < 1e-12 {
                    return Err(format!("a cone has radius {radius} and half-angle {angle}"));
                }
                Surface::Cone { frame, radius, angle }
            }
            4 => Surface::Sphere { frame: frame(self)?, radius: self.radius("a sphere's radius")? },
            5 => Surface::Torus { frame: frame(self)?, major: self.radius("a torus's radius")?, minor: self.radius("a torus's radius")? },
            6 => {
                let d = self.direction(3)?;
                Surface::Extrusion { curve: self.curve(3, depth + 1)?, d }
            }
            7 => {
                let (p, axis) = (self.point(3)?, self.direction(3)?);
                Surface::Revolution { p, axis, curve: self.curve(3, depth + 1)? }
            }
            8 => {
                let rational = self.flag()? | self.flag()?;
                let (du, dv) = (self.int()?, self.int()?);
                let line = |d: usize| Knots::new(d, &[(0.0, d + 1), (1.0, d + 1)], d + 1, false);
                let (u, v) = (line(du)?, line(dv)?);
                Surface::Spline { u, v, poles: self.net(du + 1, dv + 1, rational)? }
            }
            9 => {
                let rational = self.flag()? | self.flag()?;
                let (periodic_u, periodic_v) = (self.flag()?, self.flag()?);
                let (du, dv, nu, nv) = (self.int()?, self.int()?, self.count()?, self.count()?);
                let (ku, kv) = (self.count()?, self.count()?);
                let poles = self.net(nu, nv, rational)?;
                let u = Knots::new(du, &self.knot_runs(ku)?, nu, periodic_u)?;
                Surface::Spline { u, v: Knots::new(dv, &self.knot_runs(kv)?, nv, periodic_v)?, poles }
            }
            // As a trimmed curve: the parameters are the base's, and a face
            // is bounded by its edges.
            10 => {
                self.range()?;
                self.range()?;
                self.surface(depth + 1)?
            }
            11 => {
                let distance = self.real()?;
                Surface::Offset { base: Box::new(self.surface(depth + 1)?), distance }
            }
            kind => return Err(format!("surface type {kind} is not one of the format's (1 to 11)")),
        })
    }

    fn net(&mut self, nu: usize, nv: usize, rational: bool) -> Read<Vec<Vec<Vec4>>> {
        (0..nu).map(|_| (0..nv).map(|_| self.pole(3, rational)).collect()).collect()
    }

    fn location(&mut self, known: &[Affine]) -> Read<Affine> {
        match self.int()? {
            1 => {
                let mut rows = [[0.0; 4]; 3];
                for value in rows.iter_mut().flatten() {
                    *value = self.real()?;
                }
                let at = Affine(rows);
                if at.scale().is_none() {
                    return Err("a location is not a rotation, mirror or even scaling with a translation, the only kinds read".into());
                }
                Ok(at)
            }
            // Factors apply in the order written, the first to the shape.
            2 => {
                let mut at = Affine::IDENTITY;
                loop {
                    let number = self.int()?;
                    if number == 0 {
                        return Ok(at);
                    }
                    let token = self.next()?;
                    let power: i32 = token.parse().map_err(|_| format!("'{token}' is not a location's power"))?;
                    let factor = *known.get(number - 1).ok_or_else(|| format!("location {number} is used before it is given"))?;
                    let factor = if power < 0 { factor.inverse().ok_or("a location has no inverse")? } else { factor };
                    if power.unsigned_abs() > 100_000 {
                        return Err(format!("a location is raised to the power {power}"));
                    }
                    for _ in 0..power.unsigned_abs() {
                        at = factor.after(&at);
                    }
                }
            }
            kind => Err(format!("location type {kind} is not one of the format's (1 or 2)")),
        }
    }

    fn polygon3d(&mut self) -> Read<()> {
        let (nodes, parameters) = (self.count()?, self.flag()?);
        self.skip_reals(1 + nodes * if parameters { 4 } else { 3 })
    }

    fn polygon_on_triangulation(&mut self) -> Read<()> {
        let nodes = self.count()?;
        self.skip_reals(nodes)?;
        match self.next()? {
            "p" => {}
            token => return Err(format!("'{token}' where a polygon's 'p' should be")),
        }
        self.real()?;
        if self.flag()? {
            self.skip_reals(nodes)?;
        }
        Ok(())
    }

    fn triangulation(&mut self, version: u8) -> Read<()> {
        let (nodes, triangles, parameters) = (self.count()?, self.count()?, self.flag()?);
        let normals = version >= 3 && self.flag()?;
        let per_node = 3 + if parameters { 2 } else { 0 } + if normals { 3 } else { 0 };
        self.skip_reals(1 + nodes * per_node + triangles * 3)
    }

    fn vertex(&mut self) -> Read<Kind> {
        let (tolerance, point) = (self.real()?, self.point(3)?);
        // Where the vertex lies on curves and surfaces: its point says it.
        loop {
            self.real()?;
            match self.int()? {
                0 => return Ok(Kind::Vertex { tolerance, point }),
                1 => self.skip_reals(2)?,
                2 | 3 => self.skip_reals(3)?,
                kind => return Err(format!("vertex representation {kind} is not one of the format's (1 to 3)")),
            }
        }
    }

    fn edge(&mut self, version: u8) -> Read<Kind> {
        let tolerance = self.real()?;
        self.flag()?;
        self.flag()?;
        let degenerate = self.flag()?;
        let (mut curve, mut pcurves) = (None, Vec::new());
        loop {
            match self.int()? {
                0 => return Ok(Kind::Edge { tolerance, degenerate, curve, pcurves }),
                1 => {
                    let read = Curve3dUse { curve: self.int()?, location: self.int()?, range: self.range()? };
                    if read.curve != 0 {
                        curve = Some(read);
                    }
                }
                kind @ (2 | 3) => {
                    let curves = if kind == 2 {
                        [self.int()?; 2]
                    } else {
                        [self.int()?, self.number_and_continuity()?]
                    };
                    pcurves.push(PcurveUse { curves, surface: self.int()?, location: self.int()?, range: self.range()? });
                    // Version 2 alone repeats the curve's end points.
                    if version == 2 {
                        self.skip_reals(4)?;
                    }
                }
                4 => {
                    self.continuity()?;
                    self.skip_reals(4)?;
                }
                5 => self.skip_reals(2)?,
                6 => self.skip_reals(3)?,
                7 => self.skip_reals(4)?,
                kind => return Err(format!("edge representation {kind} is not one of the format's (1 to 7)")),
            }
        }
    }

    fn face(&mut self) -> Read<Kind> {
        self.flag()?;
        self.real()?;
        let (surface, location) = (self.int()?, self.int()?);
        match self.next()? {
            "2" => self.skip_reals(1)?,
            token => self.pending = Some(token),
        }
        Ok(Kind::Face { surface, location })
    }

    fn shape_use(&mut self, token: &str, total: usize, before: usize, locations: usize) -> Read<ShapeUse> {
        let bad = || format!("'{token}' is not a shape's orientation and number");
        let orientation = match token.as_bytes().first() {
            Some(b'+') => Orientation::Forward,
            Some(b'-') => Orientation::Reversed,
            Some(b'i') => Orientation::Internal,
            Some(b'e') => Orientation::External,
            _ => return Err(bad()),
        };
        let number: usize = token[1..].parse().map_err(|_| bad())?;
        // Numbers count back from the last record.
        let shape = total.checked_sub(number).filter(|&s| number > 0 && s < before);
        let shape = shape.ok_or_else(|| format!("shape {number} is not one given before its use"))?;
        let location = self.int()?;
        if location > locations {
            return Err(format!("location {location} is not in the file"));
        }
        Ok(ShapeUse { shape, orientation, location })
    }

    fn shape(&mut self, version: u8, total: usize, index: usize, locations: usize) -> Read<Shape> {
        let kind = match self.next()? {
            "Ve" => self.vertex()?,
            "Ed" => self.edge(version)?,
            "Wi" => Kind::Wire,
            "Fa" => self.face()?,
            "Sh" => Kind::Shell,
            "So" => Kind::Solid,
            "CS" => Kind::CompSolid,
            "Co" => Kind::Compound,
            token => return Err(format!("'{token}' is not a shape type")),
        };
        let flags = self.next()?;
        if flags.len() != 7 || flags.bytes().any(|b| b != b'0' && b != b'1') {
            return Err(format!("'{flags}' is not a shape's seven flags"));
        }
        let mut children = Vec::new();
        loop {
            match self.next()? {
                "*" => return Ok(Shape { kind, children }),
                token => children.push(self.shape_use(token, total, index, locations)?),
            }
        }
    }
}

fn square(a: Vec3, b: Vec3) -> Read<()> {
    if a.dot(b).abs() <= 1e-7 { Ok(()) } else { Err("a frame's axes are not perpendicular".into()) }
}

/// Read a whole file.
pub fn read(text: &str) -> Result<Model, String> {
    let start = text.trim_start_matches(['\u{feff}', ' ', '\t', '\r', '\n']);
    let start = start.strip_prefix("DBRep_DrawableShape").unwrap_or(start).trim_start();
    let (header, _) = start.split_once('\n').ok_or("the file ends in its header")?;
    let version = match header.strip_prefix("CASCADE Topology V").map(|rest| rest.split(',').next().unwrap_or("").trim()) {
        Some("1") => 1,
        Some("2") => 2,
        Some("3") => 3,
        Some(other) => return Err(format!("version {other} of the format is not read (1 to 3 are)")),
        None => return Err("the file does not start as OpenCASCADE BRep text does".into()),
    };
    let mut tokens = Tokens { text, at: text.len() - start.len() + header.len(), pending: None };
    read_sections(&mut tokens, version).map_err(|e| format!("line {}: {e}", tokens.line()))
}

fn read_sections(t: &mut Tokens, version: u8) -> Read<Model> {
    let (mut locations, mut curves2d, mut curves, mut surfaces) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    loop {
        let section = t.next()?;
        let n = t.count()?;
        let named = |k: usize, what: &str, e: String| format!("{what} {}: {e}", k + 1);
        match section {
            "Locations" => {
                for k in 0..n {
                    let at = t.location(&locations).map_err(|e| named(k, "location", e))?;
                    locations.push(at);
                }
            }
            "Curve2ds" => {
                for k in 0..n {
                    curves2d.push(t.curve(2, 0).map_err(|e| named(k, "2D curve", e))?);
                }
            }
            "Curves" => {
                for k in 0..n {
                    curves.push(t.curve(3, 0).map_err(|e| named(k, "curve", e))?);
                }
            }
            "Polygon3D" => (0..n).try_for_each(|_| t.polygon3d())?,
            "PolygonOnTriangulations" => (0..n).try_for_each(|_| t.polygon_on_triangulation())?,
            "Surfaces" => {
                for k in 0..n {
                    surfaces.push(t.surface(0).map_err(|e| named(k, "surface", e))?);
                }
            }
            "Triangulations" => (0..n).try_for_each(|_| t.triangulation(version))?,
            "TShapes" => {
                let mut shapes = Vec::with_capacity(n);
                for k in 0..n {
                    shapes.push(t.shape(version, n, k, locations.len()).map_err(|e| format!("shape {}: {e}", n - k))?);
                }
                let token = t.next()?;
                let root = t.shape_use(token, n, n, locations.len())?;
                return Ok(Model { version, locations, curves2d, curves, surfaces, shapes, root });
            }
            other => return Err(format!("'{other}' is not a section of the format")),
        }
    }
}
