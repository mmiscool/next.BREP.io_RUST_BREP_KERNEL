//! The bodies a file holds, each written as Part 21 for the STEP importer,
//! which builds the kernel solid and holds it to its closure gate.
//!
//! What the format has and Part 21 has not is resolved here: placements are
//! applied, edges are put in loop order, a pole's edge is dropped, an edge
//! given only on a surface gets its 3D curve, a periodic spline is cut where
//! the face starts, and curves with no entity are fitted.

use super::geometry::{fit, is_circle, Affine, Curve, Frame, Knots, Surface};
use super::reader::{Curve3dUse, Kind, Model, Orientation, PcurveUse, ShapeUse};
use crate::{NurbsCurve, NurbsSurface, Vec3, Vec4};
use rustc_hash::FxHashMap as HashMap;
use std::f64::consts::TAU;
use std::fmt::Write as _;

/// Every distinct placement met, so that shapes met twice at the same place
/// by different routes are known as one.
struct Places {
    list: Vec<Affine>,
}

impl Places {
    fn intern(&mut self, at: Affine) -> usize {
        let same = |p: &Affine| {
            let size = at.0.iter().flatten().fold(1.0f64, |m, v| m.max(v.abs()));
            p.0.iter().flatten().zip(at.0.iter().flatten()).all(|(a, b)| (a - b).abs() <= 1e-10 * size)
        };
        self.list.iter().position(same).unwrap_or_else(|| {
            self.list.push(at);
            self.list.len() - 1
        })
    }
}

/// A shape record, where it is, and how it is turned.
#[derive(Clone, Copy, Debug)]
struct Placed {
    shape: usize,
    place: usize,
    orientation: Orientation,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyKind {
    Solid,
    Sheet,
    Wire,
}

/// One body to make: a solid's shells, a sheet's faces, or a wire's edges.
struct Body {
    kind: BodyKind,
    parts: Vec<Vec<Placed>>,
}

pub struct BodyStep {
    pub kind: BodyKind,
    pub step: String,
    pub fitted_curves: usize,
}

/// Bodies read from a file, ready to be written one at a time.
pub struct Bodies<'m> {
    model: &'m Model,
    places: Places,
    bodies: Vec<Body>,
}

/// More bodies or shape uses than this is refused: a small file can name a
/// great many by nesting.
const MOST_USES: usize = 2_000_000;

impl<'m> Bodies<'m> {
    pub fn collect(model: &'m Model) -> Result<Self, String> {
        let mut out = Self { model, places: Places { list: vec![Affine::IDENTITY] }, bodies: Vec::new() };
        let root = out.place(&model.root, 0, Orientation::Forward)?;
        let mut visited = 0;
        out.walk(root, 0, &mut visited)?;
        if out.bodies.is_empty() {
            return Err("the file holds no solid, sheet or wire".into());
        }
        Ok(out)
    }

    pub fn len(&self) -> usize {
        self.bodies.len()
    }

    fn place(&mut self, child: &ShapeUse, within: usize, turned: Orientation) -> Result<Placed, String> {
        let place = locate(self.model, &mut self.places, within, child.location);
        Ok(Placed { shape: child.shape, place, orientation: child.orientation.within(turned) })
    }

    fn children(&mut self, parent: Placed) -> Result<Vec<Placed>, String> {
        let model = self.model;
        model.shapes[parent.shape].children.iter().map(|c| self.place(c, parent.place, parent.orientation)).collect()
    }

    fn walk(&mut self, at: Placed, depth: usize, visited: &mut usize) -> Result<(), String> {
        *visited += 1;
        if *visited > MOST_USES || depth > 200 {
            return Err("the file nests its shapes too deep or uses too many".into());
        }
        let model = self.model;
        let number = model.number(at.shape);
        let kind = &model.shapes[at.shape].kind;
        if matches!(at.orientation, Orientation::Internal | Orientation::External) {
            return Err(format!("{} {number} is a body used as internal or external, which is not read", kind.name()));
        }
        match kind {
            Kind::Compound | Kind::CompSolid => {
                // Loose edges side by side are one wireframe.
                let mut loose = Vec::new();
                for child in self.children(at)? {
                    if matches!(model.shapes[child.shape].kind, Kind::Edge { .. }) {
                        loose.push(child);
                    } else {
                        self.walk(child, depth + 1, visited)?;
                    }
                }
                if !loose.is_empty() {
                    self.bodies.push(Body { kind: BodyKind::Wire, parts: vec![loose] });
                }
            }
            Kind::Solid => {
                // A solid turned over bounds the same material: only its
                // shells' own faces say which side that is.
                let mut parts = Vec::new();
                for shell in self.children(Placed { orientation: Orientation::Forward, ..at })? {
                    let kind = &model.shapes[shell.shape].kind;
                    if !matches!(kind, Kind::Shell) || matches!(shell.orientation, Orientation::Internal | Orientation::External) {
                        return Err(format!("solid {number} holds a loose {} inside it, which is not read", kind.name()));
                    }
                    parts.push(self.faces(shell)?);
                }
                if parts.is_empty() {
                    return Err(format!("solid {number} has no shell"));
                }
                self.bodies.push(Body { kind: BodyKind::Solid, parts });
            }
            Kind::Shell => {
                let faces = self.faces(at)?;
                self.bodies.push(Body { kind: BodyKind::Sheet, parts: vec![faces] });
            }
            Kind::Face { .. } => self.bodies.push(Body { kind: BodyKind::Sheet, parts: vec![vec![at]] }),
            Kind::Wire => {
                let edges = self.children(at)?;
                if edges.is_empty() {
                    return Err(format!("wire {number} has no edge"));
                }
                self.bodies.push(Body { kind: BodyKind::Wire, parts: vec![edges] });
            }
            Kind::Edge { .. } => self.bodies.push(Body { kind: BodyKind::Wire, parts: vec![vec![at]] }),
            Kind::Vertex { .. } => return Err(format!("vertex {number} stands on its own; a lone point is not a body")),
        }
        Ok(())
    }

    fn faces(&mut self, shell: Placed) -> Result<Vec<Placed>, String> {
        let number = self.model.number(shell.shape);
        let faces = self.children(shell)?;
        if faces.is_empty() {
            return Err(format!("shell {number} has no face"));
        }
        for face in &faces {
            let kind = &self.model.shapes[face.shape].kind;
            if !matches!(kind, Kind::Face { .. }) {
                return Err(format!("shell {number} holds a loose {}, which is not read", kind.name()));
            }
            if matches!(face.orientation, Orientation::Internal | Orientation::External) {
                return Err(format!("shell {number} has a face inside its material (internal or external), which is not read"));
            }
        }
        Ok(faces)
    }

    /// Body `index` as Part 21, `inverted` with every face turned over.
    pub fn step(&mut self, index: usize, inverted: bool) -> Result<BodyStep, String> {
        let body = &self.bodies[index];
        let mut writer = Writer {
            model: self.model,
            places: &mut self.places,
            text: String::new(),
            next: 1,
            vertices: HashMap::default(),
            edges: HashMap::default(),
            loosest: 0.0,
            fitted: 0,
            inverted,
        };
        writer.body(body)?;
        let loosest = writer.loosest;
        if loosest > 0.0 {
            // Said the STEP way, so the import holds the geometry to it as it
            // does a STEP file's stated precision.
            let unit = writer.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
            writer.add(&format!(
                "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({}),#{unit},'distance_accuracy_value','BRep tolerance')",
                real(loosest)
            ));
        }
        Ok(BodyStep {
            kind: body.kind,
            step: format!("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n{}ENDSEC;\nEND-ISO-10303-21;\n", writer.text),
            fitted_curves: writer.fitted,
        })
    }
}

/// The placement `within` followed inwards by the file's location `number`.
fn locate(model: &Model, places: &mut Places, within: usize, number: usize) -> usize {
    match number {
        0 => within,
        n => {
            let at = places.list[within].after(&model.locations[n - 1]);
            places.intern(at)
        }
    }
}

/// Shortest round-trip real, Part 21 style (a `.` before any exponent).
fn real(value: f64) -> String {
    let text = format!("{value:E}");
    if text.contains('.') { text } else { text.replacen('E', ".E", 1) }
}

fn refs(ids: &[usize]) -> String {
    ids.iter().map(|id| format!("#{id}")).collect::<Vec<_>>().join(",")
}

/// Distinct knots and their multiplicities as Part 21 lists.
fn knot_runs(knots: &[f64]) -> (String, String) {
    let mut runs: Vec<(f64, usize)> = Vec::new();
    for &k in knots {
        match runs.last_mut() {
            Some(run) if run.0 == k => run.1 += 1,
            _ => runs.push((k, 1)),
        }
    }
    let list = |f: &dyn Fn(&(f64, usize)) -> String| runs.iter().map(f).collect::<Vec<_>>().join(",");
    (list(&|r| r.1.to_string()), list(&|r| real(r.0)))
}

/// A use of an edge in a loop: which vertices it runs between, and its ends
/// in the face's parameters when the file gives them.
struct LoopEdge {
    edge: Placed,
    ends: [(usize, usize); 2],
    uv: Option<[Vec3; 2]>,
    degenerate: bool,
}

struct Writer<'a> {
    model: &'a Model,
    places: &'a mut Places,
    text: String,
    next: usize,
    /// (shape, place) → entity.
    vertices: HashMap<(usize, usize), usize>,
    edges: HashMap<(usize, usize), usize>,
    loosest: f64,
    fitted: usize,
    inverted: bool,
}

impl<'a> Writer<'a> {
    fn add(&mut self, entity: &str) -> usize {
        let id = self.next;
        self.next += 1;
        let _ = writeln!(self.text, "#{id}={entity};");
        id
    }

    fn point(&mut self, p: Vec3) -> usize {
        self.add(&format!("CARTESIAN_POINT('',({},{},{}))", real(p.x), real(p.y), real(p.z)))
    }

    fn direction(&mut self, d: Vec3) -> Result<usize, String> {
        let d = d.normalized()?;
        Ok(self.add(&format!("DIRECTION('',({},{},{}))", real(d.x), real(d.y), real(d.z))))
    }

    fn placement(&mut self, p: Vec3, z: Vec3, x: Vec3) -> Result<usize, String> {
        let (p, z, x) = (self.point(p), self.direction(z)?, self.direction(x)?);
        Ok(self.add(&format!("AXIS2_PLACEMENT_3D('',#{p},#{z},#{x})")))
    }

    // -----------------------------------------------------------------
    // Topology
    // -----------------------------------------------------------------

    fn body(&mut self, body: &Body) -> Result<(), String> {
        let (kind, items) = match body.kind {
            BodyKind::Wire => {
                let mut ids = Vec::new();
                for edge in &body.parts[0] {
                    if !self.degenerate(edge.shape) {
                        ids.push(self.edge(*edge, None)?);
                    }
                }
                if ids.is_empty() {
                    return Err("a wire's edges are all single points".into());
                }
                let set = self.add(&format!("CONNECTED_EDGE_SET('',({}))", refs(&ids)));
                let model = self.add(&format!("EDGE_BASED_WIREFRAME_MODEL('',(#{set}))"));
                ("EDGE_BASED_WIREFRAME_SHAPE_REPRESENTATION", model)
            }
            BodyKind::Sheet => {
                let faces = body.parts[0].iter().map(|f| self.face(*f)).collect::<Result<Vec<_>, _>>()?;
                let shell = self.add(&format!("OPEN_SHELL('',({}))", refs(&faces)));
                let model = self.add(&format!("SHELL_BASED_SURFACE_MODEL('',(#{shell}))"));
                ("MANIFOLD_SURFACE_SHAPE_REPRESENTATION", model)
            }
            BodyKind::Solid => {
                let mut shells = Vec::new();
                for part in &body.parts {
                    let faces = part.iter().map(|f| self.face(*f)).collect::<Result<Vec<_>, _>>()?;
                    let size = self.shell_box(part)?;
                    shells.push((self.add(&format!("CLOSED_SHELL('',({}))", refs(&faces))), size));
                }
                if shells.len() == 1 {
                    ("ADVANCED_BREP_SHAPE_REPRESENTATION", self.add(&format!("MANIFOLD_SOLID_BREP('',#{})", shells[0].0)))
                } else {
                    let outer = (0..shells.len()).max_by(|&a, &b| shells[a].1.total_cmp(&shells[b].1)).unwrap_or(0);
                    let mut voids = Vec::new();
                    for (k, shell) in shells.iter().enumerate() {
                        if k != outer {
                            voids.push(self.add(&format!("ORIENTED_CLOSED_SHELL('',*,#{},.F.)", shell.0)));
                        }
                    }
                    let solid = self.add(&format!("BREP_WITH_VOIDS('',#{},({}))", shells[outer].0, refs(&voids)));
                    ("ADVANCED_BREP_SHAPE_REPRESENTATION", solid)
                }
            }
        };
        self.add(&format!("{kind}('',(#{items}),$)"));
        Ok(())
    }

    /// The squared diagonal of a shell's box, over points along its edges:
    /// the outer shell's holds every void's.
    fn shell_box(&mut self, faces: &[Placed]) -> Result<f64, String> {
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for face in faces {
            for wire in self.children(*face) {
                for edge in self.children(wire) {
                    let Some((curve, [a, b])) = self.curve_of(edge)? else { continue };
                    for k in 0..=8 {
                        let p = curve.point(a + (b - a) * f64::from(k) / 8.0)?;
                        for (k, c) in [p.x, p.y, p.z].into_iter().enumerate() {
                            lo[k] = lo[k].min(c);
                            hi[k] = hi[k].max(c);
                        }
                    }
                }
            }
        }
        Ok((0..3).map(|k| (hi[k] - lo[k]).max(0.0).powi(2)).sum())
    }

    fn children(&mut self, parent: Placed) -> Vec<Placed> {
        let model = self.model;
        let place = |c: &ShapeUse| Placed {
            shape: c.shape,
            place: locate(model, self.places, parent.place, c.location),
            orientation: c.orientation.within(parent.orientation),
        };
        model.shapes[parent.shape].children.iter().map(place).collect()
    }

    fn degenerate(&self, shape: usize) -> bool {
        matches!(self.model.shapes[shape].kind, Kind::Edge { degenerate: true, .. })
    }

    fn scale_at(&self, place: usize) -> f64 {
        self.places.list[place].scale().unwrap_or(1.0)
    }

    fn face(&mut self, face: Placed) -> Result<usize, String> {
        let number = self.model.number(face.shape);
        self.face_inner(face).map_err(|e| format!("face {number}: {e}"))
    }

    fn face_inner(&mut self, face: Placed) -> Result<usize, String> {
        let model = self.model;
        let &Kind::Face { surface: index, location } = &model.shapes[face.shape].kind else {
            return Err("it is not a face".into());
        };
        if index == 0 {
            return Err("it has only a triangulation, no surface; export the shape with its surfaces".into());
        }
        let stored = model.surfaces.get(index - 1).ok_or_else(|| format!("surface {index} is not in the file"))?;
        let place = locate(model, self.places, face.place, location);
        let surface = stored.placed(&self.places.list[place], self.scale_at(place)).simplified();
        let on = OnSurface { surface: &surface, index, place };

        // The face's own orientation is applied once the loops are known: a
        // loop runs with the face on its left about Su × Sv.
        let turned = matches!(face.orientation, Orientation::Reversed) != self.inverted;
        let mut loops = Vec::new();
        for wire in self.children(Placed { orientation: Orientation::Forward, ..face }) {
            let kind = &model.shapes[wire.shape].kind;
            if !matches!(kind, Kind::Wire) {
                return Err(format!("it holds a loose {}, which is not read", kind.name()));
            }
            loops.extend(self.loops(wire, &on)?);
        }
        if loops.is_empty() {
            return Err("it has no edges; a face that is a whole surface is not read".into());
        }
        let bounds = uv_box(loops.iter().flatten(), &on, self)?;
        let (id, flipped) = self.surface(&surface, &bounds)?;

        let mut ids = Vec::new();
        for mut uses in loops {
            if uses.iter().all(|e| e.degenerate) {
                let vertex = self.vertex(uses[0].ends[0])?;
                let point = self.add(&format!("VERTEX_LOOP('',#{vertex})"));
                ids.push(self.add(&format!("FACE_BOUND('',#{point},.T.)")));
                continue;
            }
            if turned {
                uses.reverse();
            }
            let mut members = Vec::new();
            for used in uses.iter().filter(|e| !e.degenerate) {
                let edge = self.edge(used.edge, Some(&on))?;
                let forward = matches!(used.edge.orientation, Orientation::Forward) != turned;
                members.push(self.add(&format!("ORIENTED_EDGE('',*,*,#{edge},{})", if forward { ".T." } else { ".F." })));
            }
            let looped = self.add(&format!("EDGE_LOOP('',({}))", refs(&members)));
            ids.push(self.add(&format!("FACE_BOUND('',#{looped},.T.)")));
        }
        let sense = if turned == flipped { ".T." } else { ".F." };
        Ok(self.add(&format!("ADVANCED_FACE('',({}),#{id},{sense})", refs(&ids))))
    }

    /// A wire's edges in loop order, one list per closed loop. A wire lists
    /// its edges in any order; where several leave a vertex, the one that
    /// goes on from the last in the face's parameters is next.
    fn loops(&mut self, wire: Placed, on: &OnSurface) -> Result<Vec<Vec<LoopEdge>>, String> {
        let number = self.model.number(wire.shape);
        let mut left = Vec::new();
        for edge in self.children(wire) {
            let kind = &self.model.shapes[edge.shape].kind;
            if !matches!(kind, Kind::Edge { .. }) {
                return Err(format!("wire {number} holds a loose {}, which is not read", kind.name()));
            }
            if matches!(edge.orientation, Orientation::Internal | Orientation::External) {
                return Err(format!("wire {number} has an edge inside the face (internal or external), which is not read"));
            }
            let forward = matches!(edge.orientation, Orientation::Forward);
            let [start, end] = self.edge_ends(edge)?;
            let uv = match self.pcurve_of(edge, on) {
                Some((curve, [a, b])) => Some([curve.point(a)?, curve.point(b)?]),
                None => None,
            };
            left.push(LoopEdge {
                edge,
                ends: if forward { [start, end] } else { [end, start] },
                uv: uv.map(|[a, b]| if forward { [a, b] } else { [b, a] }),
                degenerate: self.degenerate(edge.shape),
            });
        }
        let mut loops = Vec::new();
        while !left.is_empty() {
            let mut run = vec![left.remove(0)];
            loop {
                let (first, last) = (&run[0], &run[run.len() - 1]);
                let gap = |to: Option<[Vec3; 2]>| match (last.uv, to) {
                    (Some(from), Some(to)) => from[1].sub(to[0]).length(),
                    _ => 0.0,
                };
                let next = (0..left.len())
                    .filter(|&k| left[k].ends[0] == last.ends[1])
                    .map(|k| (k, gap(left[k].uv)))
                    .min_by(|a, b| a.1.total_cmp(&b.1));
                let closes = (first.ends[0] == last.ends[1]).then(|| gap(first.uv));
                match (closes, next) {
                    (Some(close), next) if next.map_or(true, |(_, best)| close <= best + 1e-6) => break,
                    (_, Some((k, _))) => run.push(left.remove(k)),
                    _ => return Err(format!("wire {number} does not close")),
                }
            }
            loops.push(run);
        }
        Ok(loops)
    }

    /// The vertices at an edge's lower and upper parameter.
    fn edge_ends(&mut self, edge: Placed) -> Result<[(usize, usize); 2], String> {
        let number = self.model.number(edge.shape);
        let vertices = self.children(Placed { orientation: Orientation::Forward, ..edge });
        // Points on the edge (internal, external) divide nothing.
        let at = |wanted: Orientation| vertices.iter().find(|v| v.orientation == wanted).map(|v| (v.shape, v.place));
        match (at(Orientation::Forward), at(Orientation::Reversed)) {
            (Some(start), Some(end)) => Ok([start, end]),
            _ => Err(format!("edge {number} is not bounded by a vertex at each end")),
        }
    }

    fn vertex(&mut self, key: (usize, usize)) -> Result<usize, String> {
        if let Some(&id) = self.vertices.get(&key) {
            return Ok(id);
        }
        let number = self.model.number(key.0);
        let Kind::Vertex { tolerance, point } = self.model.shapes[key.0].kind else {
            return Err(format!("shape {number} is used as a vertex and is not one"));
        };
        let at = self.point(self.places.list[key.1].point(point));
        let tolerance = tolerance * self.scale_at(key.1);
        self.loosest = self.loosest.max(tolerance);
        // The one place Part 21 leaves for a vertex's tolerance is its name;
        // the STEP lane closes a loop's gap at the vertex within it.
        let name = match tolerance > 2e-7 {
            true => format!("{}{}", crate::step_import::VERTEX_TOLERANCE_NAME, real(tolerance)),
            false => String::new(),
        };
        let id = self.add(&format!("VERTEX_POINT('{name}',#{at})"));
        self.vertices.insert(key, id);
        Ok(id)
    }

    /// An edge's 3D curve in place, with its range; `None` if the file gives
    /// it only on surfaces.
    fn curve_of(&mut self, edge: Placed) -> Result<Option<(Curve, [f64; 2])>, String> {
        let model = self.model;
        let Kind::Edge { curve: Some(Curve3dUse { curve, location, range }), .. } = model.shapes[edge.shape].kind else {
            return Ok(None);
        };
        let stored = model.curves.get(curve - 1).ok_or_else(|| format!("curve {curve} is not in the file"))?;
        let place = locate(model, self.places, edge.place, location);
        Ok(Some((stored.placed(&self.places.list[place], self.scale_at(place)).simplified(), range)))
    }

    /// The curve of this use of an edge in the parameters of a face's surface.
    fn pcurve_of(&mut self, edge: Placed, on: &OnSurface) -> Option<(&'a Curve, [f64; 2])> {
        let model = self.model;
        let Kind::Edge { pcurves, .. } = &model.shapes[edge.shape].kind else { return None };
        let candidates: Vec<&PcurveUse> = pcurves.iter().filter(|p| p.surface == on.index).collect();
        let used = candidates.iter().find(|p| locate(model, self.places, edge.place, p.location) == on.place)?;
        let side = usize::from(matches!(edge.orientation, Orientation::Reversed));
        Some((model.curves2d.get(used.curves[side].checked_sub(1)?)?, used.range))
    }

    fn edge(&mut self, edge: Placed, on: Option<&OnSurface>) -> Result<usize, String> {
        let key = (edge.shape, edge.place);
        if let Some(&id) = self.edges.get(&key) {
            return Ok(id);
        }
        let number = self.model.number(edge.shape);
        let id = self.edge_inner(edge, on).map_err(|e| format!("edge {number}: {e}"))?;
        self.edges.insert(key, id);
        Ok(id)
    }

    fn edge_inner(&mut self, edge: Placed, on: Option<&OnSurface>) -> Result<usize, String> {
        let Kind::Edge { tolerance, .. } = self.model.shapes[edge.shape].kind else {
            return Err("it is used as an edge and is not one".into());
        };
        self.loosest = self.loosest.max(tolerance * self.scale_at(edge.place));
        let [start, end] = self.edge_ends(edge)?;
        let (curve, [a, b]) = match (self.curve_of(edge)?, on) {
            (Some(found), _) => found,
            (None, Some(on)) => {
                let (flat, range) = self.pcurve_of(edge, on).ok_or("it has no curve in space or on its face")?;
                (self.lifted(flat, range, on.surface)?, range)
            }
            (None, None) => self.free_lifted(edge)?,
        };
        if !(b - a > 0.0) || a.abs() > 1e50 || b.abs() > 1e50 {
            return Err(format!("its curve runs over [{a}, {b}]"));
        }
        let id = match &curve {
            Curve::Line { p, d } => {
                let (p, d) = (self.point(*p), self.direction(*d)?);
                let vector = self.add(&format!("VECTOR('',#{d},1.)"));
                self.add(&format!("LINE('',#{p},#{vector})"))
            }
            // The arc runs from the edge's first vertex, up in angle about
            // x × y whichever hand the file's frame has.
            Curve::Ellipse { c, x, y } if is_circle(*x, *y) && b - a <= TAU + 1e-9 => {
                let from = curve.point(a)?.sub(*c);
                let placement = self.placement(*c, x.cross(*y), from)?;
                self.add(&format!("CIRCLE('',#{placement},{})", real(x.length())))
            }
            Curve::Ellipse { c, x, y } if b - a <= TAU + 1e-9 && x.length() > y.length() => {
                let placement = self.placement(*c, x.cross(*y), *x)?;
                self.add(&format!("ELLIPSE('',#{placement},{},{})", real(x.length()), real(y.length())))
            }
            _ => {
                let (nurbs, fitted) = curve.nurbs(a, b)?;
                self.fitted += usize::from(fitted);
                self.nurbs_curve(&nurbs)?
            }
        };
        let (start, end) = (self.vertex(start)?, self.vertex(end)?);
        Ok(self.add(&format!("EDGE_CURVE('',#{start},#{end},#{id},.T.)")))
    }

    /// The 3D curve of an edge on no face, given only on a surface.
    fn free_lifted(&mut self, edge: Placed) -> Result<(Curve, [f64; 2]), String> {
        let model = self.model;
        let Kind::Edge { pcurves, .. } = &model.shapes[edge.shape].kind else { return Err("it is not an edge".into()) };
        let used = pcurves.first().ok_or("it has no curve in space")?;
        let stored = used.surface.checked_sub(1).and_then(|k| model.surfaces.get(k)).ok_or_else(|| format!("surface {} is not in the file", used.surface))?;
        let flat = used.curves[0].checked_sub(1).and_then(|k| model.curves2d.get(k)).ok_or_else(|| format!("2D curve {} is not in the file", used.curves[0]))?;
        let place = locate(model, self.places, edge.place, used.location);
        let surface = stored.placed(&self.places.list[place], self.scale_at(place)).simplified();
        Ok((self.lifted(flat, used.range, &surface)?, used.range))
    }

    /// The 3D curve of an edge given only on a surface.
    fn lifted(&mut self, flat: &Curve, [a, b]: [f64; 2], surface: &Surface) -> Result<Curve, String> {
        if let Surface::Plane(Frame { p, x, y, .. }) = surface {
            let scale = x.length();
            let z = x.cross(*y).scale(1.0 / scale);
            let rows = [(x.x, y.x, z.x, p.x), (x.y, y.y, z.y, p.y), (x.z, y.z, z.z, p.z)];
            return Ok(flat.placed(&Affine(rows.map(|(a, b, c, d)| [a, b, c, d])), scale).simplified());
        }
        if let Some((curve, fitted)) = surface.isoline(flat, [a, b])? {
            self.fitted += usize::from(fitted);
            return Ok(curve);
        }
        self.fitted += 1;
        let fitted = fit(
            &|t| {
                let uv = flat.point(t)?;
                surface.point(uv.x, uv.y)
            },
            a,
            b,
        )?;
        let runs = {
            let mut runs: Vec<(f64, usize)> = Vec::new();
            for &k in &fitted.knots {
                match runs.last_mut() {
                    Some(run) if run.0 == k => run.1 += 1,
                    _ => runs.push((k, 1)),
                }
            }
            runs
        };
        let poles = fitted.control_points.clone();
        Ok(Curve::Spline { knots: Knots::new(fitted.degree, &runs, poles.len(), false)?, poles })
    }

    // -----------------------------------------------------------------
    // Geometry
    // -----------------------------------------------------------------

    fn nurbs_curve(&mut self, curve: &NurbsCurve) -> Result<usize, String> {
        let mut poles = Vec::with_capacity(curve.control_points.len());
        for c in &curve.control_points {
            poles.push(self.point(c.point()?));
        }
        let (mults, values) = knot_runs(&curve.knots);
        let (degree, poles) = (curve.degree, refs(&poles));
        Ok(if curve.control_points.iter().any(|c| c.w != 1.0) {
            let weights: Vec<String> = curve.control_points.iter().map(|c| real(c.w)).collect();
            self.add(&format!("(BOUNDED_CURVE()B_SPLINE_CURVE({degree},({poles}),.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS(({mults}),({values}),.UNSPECIFIED.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE(({}))REPRESENTATION_ITEM(''))", weights.join(",")))
        } else {
            self.add(&format!("B_SPLINE_CURVE_WITH_KNOTS('',{degree},({poles}),.UNSPECIFIED.,.F.,.F.,({mults}),({values}),.UNSPECIFIED.)"))
        })
    }

    fn nurbs_surface(&mut self, surface: &NurbsSurface) -> Result<usize, String> {
        let mut rows = Vec::new();
        for row in &surface.control_points {
            let mut poles = Vec::with_capacity(row.len());
            for c in row {
                poles.push(self.point(c.point()?));
            }
            rows.push(format!("({})", refs(&poles)));
        }
        let ((mu, ku), (mv, kv)) = (knot_runs(&surface.knots_u), knot_runs(&surface.knots_v));
        let (du, dv, rows) = (surface.degree_u, surface.degree_v, rows.join(","));
        let rational = |c: &Vec4| c.w != 1.0;
        Ok(if surface.control_points.iter().flatten().any(rational) {
            let weights: Vec<String> = surface
                .control_points
                .iter()
                .map(|row| format!("({})", row.iter().map(|c| real(c.w)).collect::<Vec<_>>().join(",")))
                .collect();
            self.add(&format!("(BOUNDED_SURFACE()B_SPLINE_SURFACE({du},{dv},({rows}),.UNSPECIFIED.,.F.,.F.,.F.)B_SPLINE_SURFACE_WITH_KNOTS(({mu}),({mv}),({ku}),({kv}),.UNSPECIFIED.)GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_SURFACE(({}))REPRESENTATION_ITEM('')SURFACE())", weights.join(",")))
        } else {
            self.add(&format!("B_SPLINE_SURFACE_WITH_KNOTS('',{du},{dv},({rows}),.UNSPECIFIED.,.F.,.F.,.F.,({mu}),({mv}),({ku}),({kv}),.UNSPECIFIED.)"))
        })
    }

    /// The part of a swept surface's profile the face uses.
    fn profile(&mut self, curve: &Curve, used: Option<[f64; 2]>) -> Result<usize, String> {
        let [a, b] = range_of(curve.natural_range(), curve.period().is_some(), used)?;
        let (nurbs, fitted) = curve.nurbs(a, b)?;
        self.fitted += usize::from(fitted);
        self.nurbs_curve(&nurbs)
    }

    /// Write a surface; also whether its normal is the reverse of Su × Sv.
    fn surface(&mut self, surface: &Surface, used: &Option<[[f64; 2]; 2]>) -> Result<(usize, bool), String> {
        // A left-handed frame's Su × Sv points at the axis.
        let round = |this: &mut Self, name: &str, p: Vec3, z: Vec3, frame: &Frame, sizes: &[f64]| -> Result<(usize, bool), String> {
            let placement = this.placement(p, z, frame.x)?;
            let sizes: Vec<String> = sizes.iter().map(|s| real(*s)).collect();
            Ok((this.add(&format!("{name}('',#{placement},{})", sizes.join(","))), frame.left_handed()))
        };
        match surface {
            Surface::Plane(f) => {
                let placement = self.placement(f.p, f.x.cross(f.y), f.x)?;
                Ok((self.add(&format!("PLANE('',#{placement})")), false))
            }
            Surface::Cylinder { frame, radius } => {
                round(self, "CYLINDRICAL_SURFACE", frame.p, frame.z, frame, &[radius * frame.x.length()])
            }
            Surface::Sphere { frame, radius } => {
                round(self, "SPHERICAL_SURFACE", frame.p, frame.z, frame, &[radius * frame.x.length()])
            }
            Surface::Torus { frame, major, minor } => {
                if minor >= major {
                    return Err(format!("its torus meets its own axis (radii {major} and {minor}), which is not read"));
                }
                let scale = frame.x.length();
                round(self, "TOROIDAL_SURFACE", frame.p, frame.z, frame, &[major * scale, minor * scale])
            }
            Surface::Cone { frame, radius, angle } => {
                // The nappe the face is on, written with its axis towards
                // the wide end.
                let scale = frame.x.length();
                let rho = |v: f64| radius + v * angle.sin();
                let (mut p, mut r) = (frame.p, *radius);
                let mut z = if *angle < 0.0 { frame.z.scale(-1.0) } else { frame.z };
                if let Some([_, [v0, v1]]) = used {
                    if rho(*v0) + rho(*v1) < 0.0 {
                        let v = if rho(*v0) < rho(*v1) { *v0 } else { *v1 };
                        p = p.add(frame.z.scale(v * angle.cos()));
                        r = -rho(v);
                        z = z.scale(-1.0);
                    }
                }
                round(self, "CONICAL_SURFACE", p, z, frame, &[r * scale, angle.abs()])
            }
            Surface::Extrusion { curve, d } => {
                let profile = self.profile(curve, used.map(|b| b[0]))?;
                let d = self.direction(*d)?;
                let vector = self.add(&format!("VECTOR('',#{d},1.)"));
                Ok((self.add(&format!("SURFACE_OF_LINEAR_EXTRUSION('',#{profile},#{vector})")), false))
            }
            Surface::Revolution { p, axis, curve } => {
                let profile = self.profile(curve, used.map(|b| b[1]))?;
                let (p, axis) = (self.point(*p), self.direction(*axis)?);
                let placement = self.add(&format!("AXIS1_PLACEMENT('',#{p},#{axis})"));
                Ok((self.add(&format!("SURFACE_OF_REVOLUTION('',#{profile},#{placement})")), false))
            }
            Surface::Spline { u, v, .. } => {
                let part = |knots: &Knots, used: Option<[f64; 2]>| match knots.period() {
                    Some(_) => range_of(Some(knots.domain()), true, used),
                    None => Ok(knots.domain()),
                };
                let nurbs = surface.nurbs(part(u, used.map(|b| b[0]))?, part(v, used.map(|b| b[1]))?)?;
                Ok((self.nurbs_surface(&nurbs)?, false))
            }
            Surface::Offset { base, distance } => {
                let (id, flipped) = self.surface(base, used)?;
                let distance = if flipped { -distance } else { *distance };
                Ok((self.add(&format!("OFFSET_SURFACE('',#{id},{},.F.)", real(distance))), flipped))
            }
        }
    }
}

/// A face's surface in place, and how its edges' curves name it.
struct OnSurface<'s> {
    surface: &'s Surface,
    index: usize,
    place: usize,
}

/// The range of a curve or spline direction to write: all of a bounded one;
/// of a closed one, one turn from where the face starts; of an endless one,
/// what the face uses.
fn range_of(natural: Option<[f64; 2]>, closed: bool, used: Option<[f64; 2]>) -> Result<[f64; 2], String> {
    match (natural, used) {
        (Some([a, b]), Some([lo, hi])) if closed => {
            let turn = b - a;
            Ok(if hi - lo >= turn * (1.0 - 1e-9) { [lo, lo + turn] } else { [lo, hi] })
        }
        (Some(all), _) => Ok(all),
        (None, Some([lo, hi])) if hi > lo => Ok([lo, hi]),
        _ => Err("its surface sweeps an endless curve, and its edges do not say what part".into()),
    }
}

/// The box of a face's edges in its surface's parameters; `None` when an
/// edge's curve there is missing.
fn uv_box<'e>(
    edges: impl Iterator<Item = &'e LoopEdge>,
    on: &OnSurface,
    writer: &mut Writer,
) -> Result<Option<[[f64; 2]; 2]>, String> {
    if matches!(on.surface, Surface::Plane(_)) {
        return Ok(None);
    }
    let mut bounds = [[f64::INFINITY, f64::NEG_INFINITY]; 2];
    for used in edges {
        let Some((curve, [a, b])) = writer.pcurve_of(used.edge, on) else { return Ok(None) };
        let line = matches!(curve, Curve::Line { .. });
        let steps = if line { 1 } else { 64 };
        for k in 0..=steps {
            let uv = curve.point(a + (b - a) * f64::from(k) / f64::from(steps))?;
            for (bound, value) in bounds.iter_mut().zip([uv.x, uv.y]) {
                *bound = [bound[0].min(value), bound[1].max(value)];
            }
        }
    }
    Ok(Some(bounds))
}
