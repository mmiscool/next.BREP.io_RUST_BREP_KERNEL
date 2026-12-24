//! Kernel solids, sheets and wires to OpenCASCADE BRep text, version 1.
//!
//! Every number is written so that it reads back to the same bits. A plane,
//! cylinder, cone, sphere, torus or straight sweep is written as the surface
//! it is and anything else as its own B-spline; an edge is a line, a circle
//! or its own B-spline. Every edge carries its curve in the parameters of
//! each of its faces, in step with its curve in space, and the tolerance
//! stated for it is how far apart the two were measured to be. A face whose
//! edges cannot be followed on the analytic surface is written on the
//! kernel's B-spline, with the kernel's own parameter curves.

use crate::step::pcurve::{between_knots, build_pcurve, stations, EmittedCurve, EmittedSurface, Pcurve2d};
use crate::step::{edge_subcurve, emitted_carrier, emitted_curve};
use crate::topology::{BodyKind, BrepSolid, CoedgeRecord, EdgeRecord, FaceRecord, ShellRecord};
use crate::{KernelTolerances, NurbsCurve, NurbsSurface, Vec3, Vec4};
use rustc_hash::FxHashMap as HashMap;
use std::f64::consts::TAU;
use std::fmt::Write as _;

/// The tolerance written where nothing measured is wider: the format's own
/// customary one.
const LEAST_TOLERANCE: f64 = 1e-7;

/// What [`export_opencascade_brep_report`] returns.
#[derive(Clone, Debug)]
pub struct OpencascadeBrepExportReport {
    pub text: String,
    /// The widest tolerance (mm) an edge or vertex had to be given.
    pub widest_tolerance: f64,
    /// Faces on a recognised analytic surface that were written on the
    /// kernel's B-spline because an edge could not be followed on it.
    pub faces_kept_as_splines: usize,
}

/// Bodies as OpenCASCADE BRep text (`.brep`), lengths in millimetres: one
/// body as itself, several as a compound of them in order.
pub fn export_opencascade_brep(bodies: &[&BrepSolid]) -> Result<String, String> {
    Ok(export_opencascade_brep_report(bodies)?.text)
}

/// [`export_opencascade_brep`] with what was measured on the way.
pub fn export_opencascade_brep_report(bodies: &[&BrepSolid]) -> Result<OpencascadeBrepExportReport, String> {
    let failed = |e: String| format!("opencascade_brep_export: {e}");
    if bodies.is_empty() {
        return Err(failed("there is no body to write".into()));
    }
    let mut writer = Writer { widest: LEAST_TOLERANCE, ..Writer::default() };
    let mut roots = Vec::new();
    for (index, body) in bodies.iter().enumerate() {
        let named = |e: String| failed(if bodies.len() == 1 { e } else { format!("body {}: {e}", index + 1) });
        roots.extend(writer.body(body).map_err(named)?);
    }
    let root = match roots[..] {
        [only] => only,
        _ => writer.shape("Co\n\n", "1100000", &roots.iter().map(|&r| (r, true)).collect::<Vec<_>>()),
    };
    Ok(OpencascadeBrepExportReport {
        text: writer.document(root),
        widest_tolerance: writer.widest,
        faces_kept_as_splines: writer.kept,
    })
}

#[derive(Default)]
struct Records {
    text: String,
    count: usize,
}

impl Records {
    /// Append a record; its number, from 1.
    fn add(&mut self, record: &str) -> usize {
        self.text.push_str(record);
        self.text.push('\n');
        self.count += 1;
        self.count
    }
}

#[derive(Default)]
struct Writer {
    curves2d: Records,
    curves: Records,
    surfaces: Records,
    /// Each shape's data, flags and children (index, forward).
    shapes: Vec<(String, &'static str, Vec<(usize, bool)>)>,
    widest: f64,
    kept: usize,
}

/// The shortest text that reads back to the same number.
fn real(out: &mut String, value: f64) {
    let size = value.abs();
    let _ = if value == 0.0 {
        write!(out, " 0")
    } else if (1e-4..1e16).contains(&size) {
        write!(out, " {value}")
    } else {
        write!(out, " {value:e}")
    };
}

fn reals(values: &[f64]) -> String {
    let mut out = String::new();
    values.iter().for_each(|v| real(&mut out, *v));
    out
}

fn triple(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn frame(p: Vec3, z: Vec3, x: Vec3, y: Vec3) -> String {
    reals(&[p, z, x, y].map(triple).concat())
}

/// Distinct knots with their multiplicities, on one line each run.
fn knot_runs(knots: &[f64], degree: usize) -> Result<(usize, String), String> {
    let near = 1e-12 * (knots[knots.len() - 1] - knots[0]);
    let mut runs: Vec<(f64, usize)> = Vec::new();
    for &k in knots {
        match runs.last_mut() {
            Some(run) if k - run.0 <= near => run.1 += 1,
            _ => runs.push((k, 1)),
        }
    }
    let last = runs.len() - 1;
    if runs.iter().enumerate().any(|(i, r)| r.1 > if i == 0 || i == last { degree + 1 } else { degree }) {
        return Err("a B-spline breaks apart at a knot, which the format does not allow".into());
    }
    let mut out = String::new();
    for (k, m) in &runs {
        real(&mut out, *k);
        let _ = write!(out, " {m}");
    }
    Ok((runs.len(), out))
}

fn poles<'c>(controls: impl Iterator<Item = &'c Vec4>, rational: bool, flat: bool) -> Result<String, String> {
    let mut out = String::new();
    for c in controls {
        let p = c.point()?;
        real(&mut out, p.x);
        real(&mut out, p.y);
        if !flat {
            real(&mut out, p.z);
        }
        if rational {
            real(&mut out, c.w);
        }
    }
    Ok(out)
}

fn spline_curve(curve: &NurbsCurve, flat: bool) -> Result<String, String> {
    let rational = curve.control_points.iter().any(|c| c.w != 1.0);
    let (runs, knots) = knot_runs(&curve.knots, curve.degree)?;
    let poles = poles(curve.control_points.iter(), rational, flat)?;
    let count = curve.control_points.len();
    Ok(format!("7 {} 0 {} {count} {runs}{poles}\n{knots}", u8::from(rational), curve.degree))
}

fn spline_surface(surface: &NurbsSurface) -> Result<String, String> {
    let rational = surface.control_points.iter().flatten().any(|c| c.w != 1.0);
    let ((ru, ku), (rv, kv)) = (knot_runs(&surface.knots_u, surface.degree_u)?, knot_runs(&surface.knots_v, surface.degree_v)?);
    let poles = poles(surface.control_points.iter().flatten(), rational, false)?;
    let (nu, nv) = (surface.control_points.len(), surface.control_points[0].len());
    let r = u8::from(rational);
    Ok(format!("9 {r} {r} 0 0 {} {} {nu} {nv} {ru} {rv}{poles}\n{ku}\n{kv}", surface.degree_u, surface.degree_v))
}

/// An edge's curve as the file parameterises it: a line by length, a circle
/// by angle, a spline by its own knots.
fn edge_range(curve: &EmittedCurve) -> Result<[f64; 2], String> {
    Ok(match curve {
        EmittedCurve::Line { start, end } => [0.0, end.sub(*start).length()],
        other => other.domain()?,
    })
}

/// A curve in a face's parameters, as the format measures them.
enum Record {
    /// A line by length from a point along a unit direction.
    Line([f64; 2], [f64; 2]),
    Spline(NurbsCurve),
    /// The rest of a circle's record, after its centre.
    Circle([f64; 2], String),
}

impl Record {
    fn text(&self) -> Result<String, String> {
        match self {
            Record::Line(p, d) => Ok(format!("1{}", reals(&[p[0], p[1], d[0], d[1]]))),
            Record::Circle(c, rest) => Ok(format!("2{}{rest}", reals(c))),
            Record::Spline(curve) => spline_curve(curve, true),
        }
    }
}

/// A curve in a face's parameters over its edge's range.
struct Flat {
    record: Record,
    /// Where it starts and ends, as [`EmittedSurface`] measures.
    ends: [[f64; 2]; 2],
    /// How far it was measured from the edge's curve in space.
    deviation: f64,
}

impl Flat {
    /// Move it by whole turns of its surface: only round surfaces turn, and on
    /// those a turn is the same in the format's measure (see [`generatrix`]).
    fn turn(&mut self, by: [f64; 2]) -> Result<(), String> {
        if by == [0.0; 2] {
            return Ok(());
        }
        let moved = |p: [f64; 2]| [p[0] + by[0], p[1] + by[1]];
        self.ends = self.ends.map(moved);
        match &mut self.record {
            Record::Line(p, _) | Record::Circle(p, _) => *p = moved(*p),
            Record::Spline(curve) => {
                let pole = |c: &Vec4| Vec4 { x: c.x + by[0] * c.w, y: c.y + by[1] * c.w, ..*c };
                *curve = NurbsCurve::new(curve.degree, curve.knots.clone(), curve.control_points.iter().map(pole).collect())?;
            }
        }
        Ok(())
    }
}

/// How a face's surface is written, and whether its Su × Sv is the reverse of
/// the kernel surface's.
struct Chart {
    surface: EmittedSurface,
    flipped: bool,
}

/// One edge with everything that has to agree about it.
struct EdgePlan<'s> {
    edge: &'s EdgeRecord,
    /// Each face that uses it, by its place in the shell, and how.
    uses: Vec<(usize, &'s CoedgeRecord)>,
    curve: EmittedCurve,
    flats: Vec<Flat>,
}

impl Writer {
    /// Append a shape; its index.
    fn shape(&mut self, data: &str, flags: &'static str, children: &[(usize, bool)]) -> usize {
        self.shapes.push((data.to_string(), flags, children.to_vec()));
        self.shapes.len() - 1
    }

    fn document(&self, root: usize) -> String {
        let total = self.shapes.len();
        let mut out = String::from("DBRep_DrawableShape\n\nCASCADE Topology V1, (c) Matra-Datavision\nLocations 0\n");
        let _ = write!(out, "Curve2ds {}\n{}", self.curves2d.count, self.curves2d.text);
        let _ = write!(out, "Curves {}\n{}", self.curves.count, self.curves.text);
        out.push_str("Polygon3D 0\nPolygonOnTriangulations 0\n");
        let _ = write!(out, "Surfaces {}\n{}", self.surfaces.count, self.surfaces.text);
        let _ = write!(out, "Triangulations 0\n\nTShapes {total}\n");
        for (data, flags, children) in &self.shapes {
            let _ = write!(out, "{data}\n{flags}\n");
            for (child, forward) in children {
                let _ = write!(out, "{}{} 0 ", if *forward { '+' } else { '-' }, total - child);
            }
            out.push_str("*\n");
        }
        let _ = writeln!(out, "\n+{} 0", total - root);
        out
    }

    fn body(&mut self, body: &BrepSolid) -> Result<Vec<usize>, String> {
        match body.kind {
            BodyKind::Cellular => return Err("a cellular body has walls inside its material, which is not written".into()),
            BodyKind::Wire => return Ok(vec![self.wire_body(body)?]),
            BodyKind::Solid | BodyKind::Sheet => {}
        }
        let policy = KernelTolerances::for_solid(body, 1e-7);
        let issues = body.validate_with_tolerances(&KernelTolerances { pcurve_consistency: policy.export_knit, ..policy });
        if !issues.is_empty() {
            return Err(format!("the body is not valid: {issues:?}"));
        }
        let mut shared = Shared { band: policy.export_knit, ..Shared::new(self, body) };
        let edges: HashMap<u64, &EdgeRecord> = body.edges.iter().map(|e| (e.id, e)).collect();
        let shells = body.shells.iter().map(|s| self.shell(s, body.kind, &edges, &mut shared)).collect::<Result<Vec<_>, _>>()?;
        shared.finish(self);
        if body.kind == BodyKind::Sheet {
            return Ok(shells);
        }
        let lumps = crate::parasolid::lumps(body)?.lumps;
        Ok(lumps
            .iter()
            .map(|(outer, voids)| {
                let children: Vec<(usize, bool)> = std::iter::once(outer).chain(voids).map(|&s| (shells[s], true)).collect();
                self.shape("So\n", "1100000", &children)
            })
            .collect())
    }

    /// A wireframe: its edges side by side in a compound.
    fn wire_body(&mut self, body: &BrepSolid) -> Result<usize, String> {
        let mut shared = Shared::new(self, body);
        let mut children = Vec::new();
        for edge in body.edges.iter().filter(|e| !e.degenerate) {
            let curve = emitted_curve(&edge_subcurve(edge)?)?;
            let plan = EdgePlan { edge, uses: Vec::new(), curve, flats: Vec::new() };
            children.push((self.edge(&plan, &[], &mut shared)?, true));
        }
        shared.finish(self);
        match children[..] {
            [] => Err("the wire has no edge".into()),
            [(only, _)] => Ok(only),
            _ => Ok(self.shape("Co\n", "1100000", &children)),
        }
    }

    fn shell(&mut self, shell: &ShellRecord, kind: BodyKind, edges: &HashMap<u64, &EdgeRecord>, shared: &mut Shared) -> Result<usize, String> {
        let faces: Vec<&FaceRecord> = shell.faces.iter().collect();
        let mut charts = faces
            .iter()
            .map(|f| emitted_carrier(&f.surface).map(|(flipped, surface)| Chart { surface, flipped }))
            .collect::<Result<Vec<_>, _>>()?;
        let mut plans = plan_edges(&faces, edges)?;
        // Follow every edge on every face. A face it cannot be followed on is
        // put on the kernel's own surface, and its edges are followed again.
        let mut again: Vec<usize> = (0..plans.len()).collect();
        while !again.is_empty() {
            let mut dropped = Vec::new();
            for &k in &again {
                dropped.extend(plans[k].follow(&faces, &charts, shared.band)?);
            }
            dropped.sort_unstable();
            dropped.dedup();
            for &f in &dropped {
                charts[f] = Chart { surface: EmittedSurface::Spline, flipped: false };
                self.kept += 1;
            }
            again = (0..plans.len()).filter(|&k| plans[k].uses.iter().any(|u| dropped.contains(&u.0))).collect();
        }

        let index: HashMap<u64, usize> = plans.iter().enumerate().map(|(k, p)| (p.edge.id, k)).collect();
        for (f, face) in faces.iter().enumerate() {
            chain(f, face, &charts[f], &mut plans, &index, shared)?;
        }

        let mut surfaces = Vec::new();
        for (face, chart) in faces.iter().zip(&charts) {
            surfaces.push(self.surface(&face.surface, chart)?);
        }
        let forward: Vec<bool> = faces.iter().zip(&charts).map(|(f, c)| f.same_sense != c.flipped).collect();
        let on: Vec<(usize, bool)> = surfaces.iter().copied().zip(forward.iter().copied()).collect();
        let mut shapes = Vec::new();
        for plan in &plans {
            shapes.push(self.edge(plan, &on, shared)?);
        }

        let mut children = Vec::new();
        for (f, face) in faces.iter().enumerate() {
            let made = self.face(f, face, &charts[f], on[f], &plans, &index, &shapes, shared);
            children.push((made.map_err(|e| format!("face {}: {e}", face.id))?, forward[f]));
        }
        let closed = kind == BodyKind::Solid || plans.iter().all(|p| p.uses.len() == 2);
        Ok(self.shape("Sh\n", if closed { "0101100" } else { "0101000" }, &children))
    }

    #[allow(clippy::too_many_arguments)]
    fn face(
        &mut self,
        f: usize,
        face: &FaceRecord,
        chart: &Chart,
        (surface, forward): (usize, bool),
        plans: &[EdgePlan],
        index: &HashMap<u64, usize>,
        shapes: &[usize],
        shared: &Shared,
    ) -> Result<usize, String> {
        let mut wires = Vec::new();
        for looped in &face.loops {
            // A loop is written as it runs about Su × Sv: the kernel's runs
            // about the face's own normal.
            let mut uses: Vec<&CoedgeRecord> = looped.coedges.iter().filter(|c| index.contains_key(&c.edge_id)).collect();
            if !forward {
                uses.reverse();
            }
            if uses.is_empty() {
                return Err("a loop is a single point, which is not written".into());
            }
            // Each use: its shape, direction, and ends in the face's parameters.
            let mut run = Vec::new();
            for coedge in uses {
                let k = index[&coedge.edge_id];
                let plan = &plans[k];
                let at = plan.uses.iter().position(|u| u.0 == f && u.1.id == coedge.id).ok_or("an edge lost its use")?;
                let with = coedge.forward == forward;
                let [a, b] = plan.flats[at].ends;
                let ends = if with { [plan.edge.start_vertex_id, plan.edge.end_vertex_id] } else { [plan.edge.end_vertex_id, plan.edge.start_vertex_id] };
                run.push((shapes[k], with, if with { [a, b] } else { [b, a] }, ends));
            }
            let mut children = Vec::new();
            for (k, used) in run.iter().enumerate() {
                children.push((used.0, used.1));
                let next = &run[(k + 1) % run.len()];
                let (from, to) = (used.2[1], next.2[0]);
                let step = [to[0] - from[0], to[1] - from[1]];
                if step[0].hypot(step[1]) <= 1e-6 * (1.0 + from[0].hypot(from[1])) {
                    continue;
                }
                // The loop goes on elsewhere in the parameters without
                // moving: along a pole, which takes an edge of its own.
                let (vertex, point, tolerance) = shared.vertex(used.3[1])?;
                let middle = chart.surface.evaluate(&face.surface, from[0] + 0.5 * step[0], from[1] + 0.5 * step[1])?;
                if middle.sub(point).length() > tolerance.max(1e-6) {
                    return Err(format!("a loop does not close in the parameters of its surface (from {from:?} to {to:?})"));
                }
                if !round_a_pole(&chart.surface, &face.surface, step)? {
                    // A corner whose curves end a little apart: the vertex's
                    // tolerance says so, and an edge there would overlap.
                    continue;
                }
                let scale = generatrix(&chart.surface);
                let (record, length) = straight([from[0], from[1] * scale], [step[0], step[1] * scale]);
                let curve = self.curves2d.add(&record.text()?);
                let mut data = String::from("Ed\n");
                real(&mut data, tolerance);
                let _ = write!(data, " 1 1 1\n2 {curve} {surface} 0{}\n0\n", reals(&[0.0, length]));
                let pole = self.shape(&data, "0101000", &[(vertex, true), (vertex, false)]);
                children.push((pole, true));
            }
            wires.push((self.shape("Wi\n", "0101100", &children), true));
        }
        if wires.is_empty() {
            return Err("it has no loop".into());
        }
        let data = format!("Fa\n0{} {surface} 0\n", reals(&[LEAST_TOLERANCE]));
        Ok(self.shape(&data, "0101000", &wires))
    }

    /// Write an edge; `on` gives each face's surface number and direction.
    fn edge(&mut self, plan: &EdgePlan, on: &[(usize, bool)], shared: &mut Shared) -> Result<usize, String> {
        let range = reals(&edge_range(&plan.curve)?);
        let record = match &plan.curve {
            EmittedCurve::Line { start, end } => {
                format!("1{}", reals(&[*start, end.sub(*start).normalized()?].map(triple).concat()))
            }
            EmittedCurve::Circle { center, x_axis, y_axis, radius, .. } => {
                format!("2{}{}", frame(*center, x_axis.cross(*y_axis), *x_axis, *y_axis), reals(&[*radius]))
            }
            EmittedCurve::Spline { curve } => spline_curve(curve, false)?,
        };
        let curve = self.curves.add(&record);
        let mut representations = format!("1 {curve} 0{range}\n");
        let mut written = vec![false; plan.uses.len()];
        for (k, (face, coedge)) in plan.uses.iter().enumerate() {
            if std::mem::replace(&mut written[k], true) {
                continue;
            }
            let (surface, forward) = on[*face];
            let first = self.curves2d.add(&plan.flats[k].record.text()?);
            let twin = (k + 1..plan.uses.len()).find(|&j| plan.uses[j].0 == *face && plan.uses[j].1.forward != coedge.forward);
            if let Some(j) = twin {
                // A seam: the curve of the forward use first.
                written[j] = true;
                let second = self.curves2d.add(&plan.flats[j].record.text()?);
                let (a, b) = if coedge.forward == forward { (first, second) } else { (second, first) };
                let _ = writeln!(representations, "3 {a} {b} CN {surface} 0{range}");
            } else {
                let _ = writeln!(representations, "2 {first} {surface} 0{range}");
            }
        }
        let deviation = plan.flats.iter().map(|f| f.deviation).fold(0.0, f64::max);
        // A little over what the samples showed.
        let tolerance = (1.1 * deviation).max(LEAST_TOLERANCE);
        self.widest = self.widest.max(tolerance);
        let [a, b] = plan.curve.domain()?;
        shared.reach(plan.edge.start_vertex_id, plan.curve.evaluate(a)?, tolerance)?;
        shared.reach(plan.edge.end_vertex_id, plan.curve.evaluate(b)?, tolerance)?;
        let (start, end) = (shared.vertex(plan.edge.start_vertex_id)?.0, shared.vertex(plan.edge.end_vertex_id)?.0);
        let data = format!("Ed\n{} 1 1 0\n{representations}0\n", reals(&[tolerance]));
        Ok(self.shape(&data, "0101000", &[(start, true), (end, false)]))
    }

    fn surface(&mut self, stored: &NurbsSurface, chart: &Chart) -> Result<usize, String> {
        let record = match &chart.surface {
            EmittedSurface::Plane { origin, x_axis, y_axis } => format!("1{}", frame(*origin, x_axis.cross(*y_axis), *x_axis, *y_axis)),
            EmittedSurface::Cylinder { frame: f, radius } => format!("2{}{}", frame(f.origin, f.axis, f.x_axis, f.y_axis), reals(&[*radius])),
            EmittedSurface::Cone { frame: f, radius, semi_angle } => {
                format!("3{}{}", frame(f.origin, f.axis, f.x_axis, f.y_axis), reals(&[*radius, *semi_angle]))
            }
            EmittedSurface::Sphere { frame: f, radius } => format!("4{}{}", frame(f.origin, f.axis, f.x_axis, f.y_axis), reals(&[*radius])),
            EmittedSurface::Torus { frame: f, major_radius, minor_radius } => {
                format!("5{}{}", frame(f.origin, f.axis, f.x_axis, f.y_axis), reals(&[*major_radius, *minor_radius]))
            }
            EmittedSurface::Extrusion { profile, direction, .. } => {
                format!("6{}\n{}", reals(&triple(*direction)), spline_curve(profile, false)?)
            }
            EmittedSurface::Spline => spline_surface(stored)?,
            EmittedSurface::SplineRevolution { .. } => return Err("a revolution was not written as its B-spline".into()),
        };
        Ok(self.surfaces.add(&record))
    }
}

/// The format measures a cone's v along its slope, not its axis: the factor
/// from the one to the other (1 on every other surface).
fn generatrix(surface: &EmittedSurface) -> f64 {
    match surface {
        EmittedSurface::Cone { semi_angle, .. } => 1.0 / semi_angle.cos(),
        _ => 1.0,
    }
}

/// A straight 2D curve by length from `p` along `d`, and that length.
fn straight(p: [f64; 2], d: [f64; 2]) -> (Record, f64) {
    let length = d[0].hypot(d[1]);
    (Record::Line(p, d.map(|c| c / length)), length)
}

/// Whether a step in the parameters of a surface, taken without moving, goes
/// round a pole of it. A plane, a cylinder or a sweep has none; elsewhere a
/// step this short is only the gap between two curves at a corner.
fn round_a_pole(surface: &EmittedSurface, stored: &NurbsSurface, step: [f64; 2]) -> Result<bool, String> {
    const SHORTEST: f64 = 1e-3;
    Ok(match surface {
        EmittedSurface::Cone { .. } | EmittedSurface::Sphere { .. } | EmittedSurface::Torus { .. } => step[0].abs() > SHORTEST,
        EmittedSurface::Spline => {
            let (u, v) = (stored.domain_u()?, stored.domain_v()?);
            step[0].abs() > SHORTEST * (u[1] - u[0]) || step[1].abs() > SHORTEST * (v[1] - v[0])
        }
        _ => false,
    })
}

/// Put the curves of each loop of a face end to end. Round a closed surface
/// each was found on whichever turn it fell; the loop goes on from one to the
/// next, except along a pole (see `Writer::face`). The loop as a whole stays
/// on the turn where most of its curves were, or in its spline's range.
fn chain(f: usize, face: &FaceRecord, chart: &Chart, plans: &mut [EdgePlan], index: &HashMap<u64, usize>, shared: &Shared) -> Result<(), String> {
    let never = f64::INFINITY;
    // A closed spline's turn is its whole range, which a loop has to stay in.
    let (turns, range) = match &chart.surface {
        EmittedSurface::Cylinder { .. } | EmittedSurface::Cone { .. } | EmittedSurface::Sphere { .. } => ([TAU, never], None),
        EmittedSurface::Torus { .. } => ([TAU, TAU], None),
        EmittedSurface::Spline => {
            let (u, v) = (face.surface.domain_u()?, face.surface.domain_v()?);
            let closed = face.surface.closed_directions()?;
            ([(closed.0, u), (closed.1, v)].map(|(closed, r)| if closed { r[1] - r[0] } else { never }), Some([u[0], v[0]]))
        }
        EmittedSurface::Extrusion { profile, .. } => {
            let [a, b] = profile.domain()?;
            let closed = profile.evaluate(a)?.sub(profile.evaluate(b)?).length() <= LEAST_TOLERANCE;
            ([if closed { b - a } else { never }, never], Some([a, 0.0]))
        }
        _ => return Ok(()),
    };
    if turns == [never; 2] {
        return Ok(());
    }
    for looped in &face.loops {
        let mut placed: Vec<(usize, usize, [f64; 2])> = Vec::new();
        let mut last: Option<([f64; 2], u64)> = None;
        for coedge in &looped.coedges {
            let Some(&k) = index.get(&coedge.edge_id) else { continue };
            let at = plans[k].uses.iter().position(|u| u.0 == f && u.1.id == coedge.id).ok_or("an edge lost its use")?;
            let edge = plans[k].edge;
            let ([a, b], ends) = (plans[k].flats[at].ends, [edge.start_vertex_id, edge.end_vertex_id]);
            let (from, to, vertex) = if coedge.forward { (a, b, ends[1]) } else { (b, a, ends[0]) };
            let mut by = [0.0; 2];
            if let Some((end, shared_vertex)) = last {
                let (_, point, tolerance) = shared.vertex(shared_vertex)?;
                let middle = chart.surface.evaluate(&face.surface, 0.5 * (end[0] + from[0]), 0.5 * (end[1] + from[1]))?;
                let quarter = chart.surface.evaluate(&face.surface, 0.75 * end[0] + 0.25 * from[0], 0.75 * end[1] + 0.25 * from[1])?;
                let still = [middle, quarter].iter().all(|p| p.sub(point).length() <= tolerance.max(1e-6));
                if !still {
                    by = [0, 1].map(|i| if turns[i].is_finite() { ((end[i] - from[i]) / turns[i]).round() * turns[i] } else { 0.0 });
                }
            }
            placed.push((k, at, by));
            last = Some(([to[0] + by[0], to[1] + by[1]], vertex));
        }
        let most = |i: usize| {
            let mut by: Vec<f64> = placed.iter().map(|p| p.2[i]).collect();
            by.sort_by(f64::total_cmp);
            by.get(by.len() / 2).copied().unwrap_or(0.0)
        };
        let mut back = [most(0), most(1)];
        for i in 0..2 {
            let Some(start) = range.map(|r| r[i]).filter(|_| turns[i].is_finite()) else { continue };
            let low = placed.iter().flat_map(|&(k, at, by)| plans[k].flats[at].ends.map(|e| e[i] + by[i])).fold(never, f64::min);
            back[i] = ((low - start) / turns[i] + 1e-6).floor() * turns[i];
        }
        for (k, at, by) in placed {
            plans[k].flats[at].turn([by[0] - back[0], by[1] - back[1]])?;
        }
    }
    Ok(())
}

/// The vertices of a body: written before its edges, and given at the end
/// a tolerance that reaches every curve ending at them.
struct Shared {
    band: f64,
    /// Kernel vertex → shape, point, tolerance.
    vertices: HashMap<u64, (usize, Vec3, f64)>,
}

impl Shared {
    fn new(writer: &mut Writer, body: &BrepSolid) -> Self {
        let mut used: Vec<u64> = body.edges.iter().filter(|e| !e.degenerate).flat_map(|e| [e.start_vertex_id, e.end_vertex_id]).collect();
        used.sort_unstable();
        used.dedup();
        let known = body.vertices.iter().filter(|v| used.binary_search(&v.id).is_ok());
        let vertices = known.map(|v| (v.id, (writer.shape("", "0101101", &[]), v.point, LEAST_TOLERANCE))).collect();
        Self { band: 0.0, vertices }
    }

    fn vertex(&self, id: u64) -> Result<(usize, Vec3, f64), String> {
        self.vertices.get(&id).copied().ok_or_else(|| format!("vertex {id} is missing"))
    }

    /// Reach `end`, the end of a curve of tolerance `tolerance`, from `id`.
    fn reach(&mut self, id: u64, end: Vec3, tolerance: f64) -> Result<(), String> {
        let vertex = self.vertices.get_mut(&id).ok_or_else(|| format!("vertex {id} is missing"))?;
        let gap = end.sub(vertex.1).length();
        vertex.2 = vertex.2.max(tolerance).max(if gap > 0.0 { tolerance + gap } else { 0.0 });
        Ok(())
    }

    /// Write the vertices' own data, their tolerances now known.
    fn finish(self, writer: &mut Writer) {
        for (shape, point, tolerance) in self.vertices.into_values() {
            writer.widest = writer.widest.max(tolerance);
            writer.shapes[shape].0 = format!("Ve\n{}\n{}\n0 0\n", reals(&[tolerance]).trim_start(), reals(&triple(point)).trim_start());
        }
    }
}

/// The edges of a shell in the order its loops meet them, with their uses.
fn plan_edges<'s>(faces: &[&'s FaceRecord], edges: &HashMap<u64, &'s EdgeRecord>) -> Result<Vec<EdgePlan<'s>>, String> {
    let mut plans: Vec<EdgePlan> = Vec::new();
    let mut at: HashMap<u64, usize> = HashMap::default();
    for (f, face) in faces.iter().enumerate() {
        for coedge in face.loops.iter().flat_map(|l| &l.coedges) {
            let edge = *edges.get(&coedge.edge_id).ok_or_else(|| format!("edge {} is missing", coedge.edge_id))?;
            if edge.degenerate {
                continue;
            }
            let k = match at.get(&edge.id) {
                Some(&k) => k,
                None => {
                    let curve = emitted_curve(&edge_subcurve(edge)?)?;
                    plans.push(EdgePlan { edge, uses: Vec::new(), curve, flats: Vec::new() });
                    at.insert(edge.id, plans.len() - 1);
                    plans.len() - 1
                }
            };
            plans[k].uses.push((f, coedge));
        }
    }
    Ok(plans)
}

impl EdgePlan<'_> {
    /// Find this edge's curve on each of its faces; the faces, if any, whose
    /// surface as charted it cannot be followed on. An edge that fails, or
    /// fits loosely, as a line or circle is tried as the kernel's own curve.
    fn follow(&mut self, faces: &[&FaceRecord], charts: &[Chart], band: f64) -> Result<Vec<usize>, String> {
        let missed = self.try_follow(faces, charts, band)?;
        let loosest = |flats: &[Flat]| flats.iter().map(|f| f.deviation).fold(0.0, f64::max);
        if matches!(self.curve, EmittedCurve::Spline { .. }) || missed.is_empty() && loosest(&self.flats) <= LEAST_TOLERANCE {
            return Ok(missed);
        }
        let own = EmittedCurve::Spline { curve: edge_subcurve(self.edge)? };
        let known = (std::mem::replace(&mut self.curve, own), std::mem::take(&mut self.flats));
        let missed_own = self.try_follow(faces, charts, band)?;
        if missed.is_empty() && (!missed_own.is_empty() || loosest(&self.flats) >= loosest(&known.1)) {
            (self.curve, self.flats) = known;
            return Ok(missed);
        }
        Ok(missed_own)
    }

    fn try_follow(&mut self, faces: &[&FaceRecord], charts: &[Chart], band: f64) -> Result<Vec<usize>, String> {
        self.flats.clear();
        let mut missed = Vec::new();
        for (f, coedge) in &self.uses {
            let (stored, chart) = (&faces[*f].surface, &charts[*f]);
            // The kernel's curve runs with the loop; the file's with the edge.
            let oriented = if coedge.forward { coedge.pcurve.clone() } else { coedge.pcurve.reversed()? };
            let range = edge_range(&self.curve)?;
            let flat = match on_plane(&chart.surface, &self.curve)? {
                Some(record) => Some(record),
                None => {
                    // The tightest that can be had, before one the format's
                    // customary tolerance has to be widened for.
                    let mut found = None;
                    for within in [LEAST_TOLERANCE, 1e-5, band] {
                        let outcome = build_pcurve(stored, &chart.surface, &self.curve, &oriented, within.min(band))?;
                        let Some(curve) = outcome.curve else { continue };
                        // Its stations are even; a sharp turn between two of
                        // them shows between the curves' own knots.
                        let deviation = outcome.bound.unwrap_or(outcome.deviation).max(outcome.deviation);
                        let deviation = deviation.max(between_knots(stored, &chart.surface, &curve, &self.curve)?);
                        if deviation <= band && found.as_ref().is_none_or(|(_, best)| deviation < *best) {
                            found = Some((curve, deviation));
                        }
                        if deviation <= within {
                            break;
                        }
                    }
                    match found {
                        Some((curve, deviation)) => Some(flat(&curve, &chart.surface, &self.curve, deviation)?),
                        // On its own surface the kernel's own curve stands,
                        // however far off: that distance is what is stated.
                        None if matches!(chart.surface, EmittedSurface::Spline) && matches!(self.curve, EmittedCurve::Spline { .. }) => {
                            let curve = rescaled(&oriented, range)?;
                            let deviation = apart(stored, &curve, &self.curve, range)?;
                            Some(flat(&Pcurve2d::Spline(curve), &chart.surface, &self.curve, deviation)?)
                        }
                        None => None,
                    }
                }
            };
            match flat {
                Some(flat) => self.flats.push(flat),
                None => missed.push(*f),
            }
        }
        // An edge's own form is at fault, not its faces', while it is still
        // a circle or line (see `follow`).
        missed.retain(|&f| !matches!(charts[f].surface, EmittedSurface::Spline) || !matches!(self.curve, EmittedCurve::Spline { .. }));
        Ok(missed)
    }
}

/// The largest distance, over [`stations`], between a face's surface along
/// `flat` and the edge's curve.
fn apart(stored: &NurbsSurface, flat: &NurbsCurve, curve: &EmittedCurve, range: [f64; 2]) -> Result<f64, String> {
    let own: &[f64] = if let EmittedCurve::Spline { curve } = curve { &curve.knots } else { &[] };
    let mut worst = 0.0f64;
    for t in stations(range, &[own, &flat.knots]) {
        let uv = flat.evaluate(t)?;
        worst = worst.max(stored.evaluate_extended(uv.x, uv.y)?.sub(curve.evaluate(t)?).length());
    }
    Ok(worst)
}

/// `curve` with its knots moved evenly onto `range`.
fn rescaled(curve: &NurbsCurve, [a, b]: [f64; 2]) -> Result<NurbsCurve, String> {
    let [q0, q1] = curve.domain()?;
    // The ends exactly: a knot run must stay one knot.
    let moved = |k: f64| if k == q0 { a } else if k == q1 { b } else { a + (b - a) * (k - q0) / (q1 - q0) };
    NurbsCurve::new(curve.degree, curve.knots.iter().map(|&k| moved(k)).collect(), curve.control_points.clone())
}

/// A line or circle in a plane, exactly, whichever way round the circle runs
/// there.
fn on_plane(surface: &EmittedSurface, curve: &EmittedCurve) -> Result<Option<Flat>, String> {
    let EmittedSurface::Plane { origin, x_axis, y_axis } = surface else { return Ok(None) };
    let along = |d: Vec3| [d.dot(*x_axis), d.dot(*y_axis)];
    let normal = x_axis.cross(*y_axis);
    let off = |p: Vec3| p.sub(*origin).dot(normal).abs();
    Ok(match curve {
        EmittedCurve::Line { start, end } => {
            let (a, d) = (along(start.sub(*origin)), along(end.sub(*start)));
            let length = end.sub(*start).length();
            // Tilted out of the plane it would not keep step by length.
            if (d[0].hypot(d[1]) - length).abs() > 1e-12 * length {
                return Ok(None);
            }
            Some(Flat { record: straight(a, d).0, ends: [a, [a[0] + d[0], a[1] + d[1]]], deviation: off(*start).max(off(*end)) })
        }
        EmittedCurve::Circle { center, x_axis: x, y_axis: y, radius, sweep, .. } => {
            let tilt = x.dot(normal).abs().max(y.dot(normal).abs()) * radius;
            if tilt > LEAST_TOLERANCE {
                return Ok(None);
            }
            let (c, x, y) = (along(center.sub(*origin)), along(*x), along(*y));
            let at = |t: f64| [0, 1].map(|k| c[k] + radius * (t.cos() * x[k] + t.sin() * y[k]));
            let record = Record::Circle(c, reals(&[x[0], x[1], y[0], y[1], *radius]));
            Some(Flat { record, ends: [at(0.0), at(*sweep)], deviation: off(*center) + tilt })
        }
        EmittedCurve::Spline { .. } => None,
    })
}

/// A curve found by [`build_pcurve`] as the file parameterises its edge.
fn flat(found: &Pcurve2d, surface: &EmittedSurface, curve: &EmittedCurve, deviation: f64) -> Result<Flat, String> {
    let scale = generatrix(surface);
    let [a, b] = edge_range(curve)?;
    let ([s0, s1], spline) = match found {
        Pcurve2d::Line { point, vector } => {
            let [s0, s1] = curve.domain()?;
            let at = |s: f64| [point[0] + s * vector[0], point[1] + s * vector[1]];
            let (p, q) = (at(s0), at(s1));
            let d = [(q[0] - p[0]) / (b - a), (q[1] - p[1]) * scale / (b - a)];
            let speed = d[0].hypot(d[1]);
            if (speed - 1.0).abs() <= 1e-12 {
                // Its parameter is the edge's: p is where the edge starts.
                let from = [p[0] - a * d[0], p[1] * scale - a * d[1]];
                return Ok(Flat { record: straight(from, d).0, ends: [p, q], deviation });
            }
            let pole = |p: [f64; 2]| Vec4 { x: p[0], y: p[1], z: 0.0, w: 1.0 };
            ([p, q], NurbsCurve::new(1, vec![a, a, b, b], vec![pole(p), pole(q)])?)
        }
        Pcurve2d::Spline(found) => {
            let curve = rescaled(found, [a, b])?;
            let end = |t: f64| curve.evaluate(t).map(|p| [p.x, p.y]);
            ([end(a)?, end(b)?], curve)
        }
        Pcurve2d::Circle { .. } => return Err("a circle was found where none was asked for".into()),
    };
    let slope = |c: &Vec4| Vec4 { y: c.y * scale, ..*c };
    let spline = NurbsCurve::new(spline.degree, spline.knots.clone(), spline.control_points.iter().map(slope).collect())?;
    Ok(Flat { record: Record::Spline(spline), ends: [s0, s1], deviation })
}
