//! The grown rounded parallel body of a LAYERED solid, built face by face.
//!
//! A solid whose every face is square to one axis (a cap) or runs along it (a
//! plane or cylinder wall) is a stack of layers, each a plane region of
//! segments and circular arcs times a height interval. A point at height z is
//! within d of a layer exactly when its plan position is within
//! s = sqrt(d² − u²) of that layer's region, u the height above or below the
//! layer (zero beside it). So the section of the grown body at z is the union
//! of the layers' regions, each grown in the plane by its own s.
//!
//! Growing a region by s moves a segment out by s, changes an arc's radius by
//! s and puts an arc of radius s about each convex corner. Every joint of the
//! grown outline is `vertex + s·w` for a fixed w: the element's normal, or at
//! a concave corner the vector to the two moved segments' meeting point. As z
//! runs over a layer's rounded end, (s, z) runs over a quarter circle, so a
//! joint sweeps an affine image of that quarter, a segment sweeps a cylinder,
//! an arc a torus and a corner a ball, all exact rational quadratics.
//!
//! The outlines of one layer keep their structure for every s in (0, d] when
//! they do at d: a point of a moved element that comes nearer than s to the
//! region elsewhere comes nearer than d when carried on to d along the same
//! normal, and a moved segment's length is linear in s. Layers may cover each
//! other, but only whole outlines at a time; an outline that is covered in
//! part, or anything else in doubt, declines.
//!
//! One change of structure is followed: a concave round of radius r between
//! two straight walls shrinks to its centre at s = r, and from there on the
//! walls meet in a corner. The outline then has a form for the growths on
//! each side of r, and the height where s = r is a level like any other.
use super::*;
use crate::{make_arc, make_line, make_revolution, NurbsCurve, NurbsSurface, Vec4};
use std::f64::consts::{PI, TAU};

type Plan = [f64; 2];

fn minus(a: Plan, b: Plan) -> Plan {
    [a[0] - b[0], a[1] - b[1]]
}
fn along(a: Plan, w: Plan, s: f64) -> Plan {
    [a[0] + s * w[0], a[1] + s * w[1]]
}
fn dot(a: Plan, b: Plan) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn cross(a: Plan, b: Plan) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn norm(a: Plan) -> f64 {
    a[0].hypot(a[1])
}
fn gap(a: Plan, b: Plan) -> f64 {
    norm(minus(a, b))
}
fn polar(angle: f64) -> Plan {
    [angle.cos(), angle.sin()]
}
/// The normal on the right of a direction: outward, the region on the left.
fn right(t: Plan) -> Plan {
    [t[1], -t[0]]
}

/// The axis and the plan's own directions, right-handed.
#[derive(Clone, Copy)]
struct Frame {
    e1: Vec3,
    e2: Vec3,
    up: Vec3,
}

impl Frame {
    fn plan(&self, p: Vec3) -> Plan {
        [p.dot(self.e1), p.dot(self.e2)]
    }
    fn space(&self, p: Plan, z: f64) -> Vec3 {
        self.direction(p).add(self.up.scale(z))
    }
    fn direction(&self, p: Plan) -> Vec3 {
        self.e1.scale(p[0]).add(self.e2.scale(p[1]))
    }
}

/// An outline element, directed with the region on its left.
#[derive(Clone, Copy, Debug)]
struct Element {
    from: Plan,
    to: Plan,
    arc: Option<Arc>,
    source: u64,
}

#[derive(Clone, Copy, Debug)]
struct Arc {
    center: Plan,
    radius: f64,
    start: f64,
    /// Positive anticlockwise.
    sweep: f64,
}

impl Element {
    fn tangent(&self, end: bool) -> Plan {
        match self.arc {
            None => {
                let run = minus(self.to, self.from);
                let length = norm(run);
                [run[0] / length, run[1] / length]
            }
            Some(arc) => {
                let r = polar(if end { arc.start + arc.sweep } else { arc.start });
                let turn = arc.sweep.signum();
                [-turn * r[1], turn * r[0]]
            }
        }
    }
    fn closed(&self) -> bool {
        self.arc.is_some_and(|arc| arc.sweep.abs() >= TAU)
    }
    fn distance(&self, p: Plan) -> f64 {
        match self.arc {
            None => {
                let run = minus(self.to, self.from);
                let t = (dot(minus(p, self.from), run) / dot(run, run)).clamp(0.0, 1.0);
                gap(p, along(self.from, run, t))
            }
            Some(arc) => {
                let r = minus(p, arc.center);
                if self.closed() || turned(arc, r[1].atan2(r[0])) <= arc.sweep.abs() {
                    (norm(r) - arc.radius).abs()
                } else {
                    gap(p, self.from).min(gap(p, self.to))
                }
            }
        }
    }
    /// The angle this element turns through as seen from `p`.
    fn winding(&self, p: Plan) -> f64 {
        let seen = |a: Plan, b: Plan| cross(minus(a, p), minus(b, p)).atan2(dot(minus(a, p), minus(b, p)));
        match self.arc {
            None => seen(self.from, self.to),
            Some(arc) => {
                // Steps under a quarter turn, summed as chords: a point
                // between a chord and its arc is told apart below.
                let steps = 8;
                let at = |k: usize| along(arc.center, polar(arc.start + arc.sweep * k as f64 / steps as f64), arc.radius);
                (0..steps)
                    .map(|k| {
                        let (a, b) = (at(k), at(k + 1));
                        let beyond = arc.sweep.signum() * cross(minus(b, a), minus(p, a)) < 0.0;
                        let turn = seen(a, b);
                        if beyond && gap(p, arc.center) < arc.radius && in_step(arc, k, steps, p) {
                            turn + arc.sweep.signum() * TAU
                        } else {
                            turn
                        }
                    })
                    .sum()
            }
        }
    }
}

/// How far `angle` lies past the arc's start, in the arc's own sense.
fn turned(arc: Arc, angle: f64) -> f64 {
    (arc.sweep.signum() * (angle - arc.start)).rem_euclid(TAU)
}

fn in_step(arc: Arc, k: usize, steps: usize, p: Plan) -> bool {
    let r = minus(p, arc.center);
    let step = arc.sweep.abs() / steps as f64;
    let at = turned(arc, r[1].atan2(r[0]));
    at >= step * k as f64 && at <= step * (k + 1) as f64
}

/// One moved piece of an outline: an element, or the arc about a convex corner.
#[derive(Clone, Copy)]
enum Item {
    Side(Element),
    Corner { at: Plan, start: f64, sweep: f64 },
}

/// `vertex + s·w`, where one item ends and the next begins.
#[derive(Clone, Copy)]
struct Joint {
    vertex: Plan,
    w: Plan,
}

impl Joint {
    fn at(&self, s: f64) -> Plan {
        along(self.vertex, self.w, s)
    }
}

/// A grown outline: `joints[i]` is where `items[i]` begins.
struct Outline {
    items: Vec<Item>,
    joints: Vec<Joint>,
}

impl Outline {
    fn end(&self, index: usize) -> Joint {
        self.joints[(index + 1) % self.joints.len()]
    }
    /// The arc of item `index` grown by `s`; `None` for a segment.
    fn arc(&self, index: usize, s: f64) -> Option<Arc> {
        match self.items[index] {
            Item::Side(element) => element.arc.map(|arc| Arc { radius: arc.radius + arc.sweep.signum() * s, ..arc }),
            Item::Corner { at, start, sweep } => Some(Arc { center: at, radius: s, start, sweep }),
        }
    }
    fn sample(&self, index: usize, s: f64, t: f64) -> Plan {
        match self.arc(index, s) {
            Some(arc) => along(arc.center, polar(arc.start + arc.sweep * t), arc.radius),
            None => {
                let (a, b) = (self.joints[index].at(s), self.end(index).at(s));
                along(a, minus(b, a), t)
            }
        }
    }
}

struct Layer {
    low: f64,
    high: f64,
    outlines: Vec<Vec<Element>>,
}

impl Layer {
    /// The distance from `p` to the region: zero inside.
    fn distance(&self, p: Plan) -> f64 {
        if self.contains(p) { 0.0 } else { self.boundary(p) }
    }
    fn boundary(&self, p: Plan) -> f64 {
        self.outlines.iter().flatten().map(|e| e.distance(p)).fold(f64::INFINITY, f64::min)
    }
    fn contains(&self, p: Plan) -> bool {
        self.outlines.iter().flatten().map(|e| e.winding(p)).sum::<f64>() > PI
    }
    /// The part of the layer's growth that height `z` lies in.
    fn zone(&self, z: f64) -> Zone {
        if z > self.high { Zone::Above(self.high) } else if z < self.low { Zone::Below(self.low) } else { Zone::Beside }
    }
    /// How far the region is grown at height `z`, or `None` past its reach.
    fn growth(&self, z: f64, d: f64, band: f64) -> Option<f64> {
        let u = (self.low - z).max(z - self.high).max(0.0);
        (u <= d + band).then(|| (d * d - u * u).max(0.0).sqrt())
    }
}

/// Which part of a layer's growth an outline sweeps.
#[derive(Clone, Copy, PartialEq)]
enum Zone {
    Beside,
    Above(f64),
    Below(f64),
}

impl Zone {
    fn growth(&self, z: f64, d: f64) -> f64 {
        let u = match *self {
            Zone::Beside => return d,
            Zone::Above(level) => z - level,
            Zone::Below(level) => level - z,
        };
        // The ends of the quarter are exactly d and 0.
        if u.abs() <= 1e-12 * d { d } else if (u - d).abs() <= 1e-12 * d { 0.0 } else { (d * d - u * u).max(0.0).sqrt() }
    }
}

/// One outline swept over a height interval, in one or more forms.
struct Sweep<'a> {
    /// Each form with the height it runs up to, from the lowest.
    parts: Vec<(&'a Outline, f64)>,
    zone: Zone,
    low: f64,
    high: f64,
    /// The layers whose outline this is where it begins and where it ends.
    layers: [usize; 2],
}

impl Sweep<'_> {
    /// The outline where the sweep begins, or where it ends.
    fn outline(&self, at_end: bool) -> &Outline {
        self.parts[if at_end { self.parts.len() - 1 } else { 0 }].0
    }
}

/// The grown rounded parallel body of `source` by `distance` (> 0), or `None`.
pub(super) fn try_build(source: &BrepSolid, distance: f64) -> Option<OffsetShellResultRecord> {
    if !crate::switch!("BREP_OFFSET_LAYERED_GROWTH", true) || !(distance > 0.0) || !distance.is_finite() {
        return None;
    }
    match build(source, distance) {
        Ok(result) => {
            if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!("layered growth: {} faces", result.face_images.len());
            }
            Some(result)
        }
        Err(reason) => {
            os_debug!("layered growth declined: {reason}");
            None
        }
    }
}

fn build(source: &BrepSolid, d: f64) -> Result<OffsetShellResultRecord, String> {
    let [shell] = source.shells.as_slice() else { return Err("not one shell".into()) };
    if !source.cells.is_empty() || !source.kind.is_solid() {
        return Err("not a plain solid".into());
    }
    let scale = crate::solid_scale(source);
    let band = 1e-9 * scale;
    if !(d > 1e3 * band) {
        return Err("a growth near the model's resolution".into());
    }
    // The axis is a plane's normal or square to all of them, so the first two
    // directions met and their cross product are every candidate.
    let mut axes: Vec<Vec3> = Vec::new();
    for normal in shell.faces.iter().filter_map(plane_normal) {
        if axes.iter().all(|axis| axis.cross(normal).length() > 1e-9) {
            axes.push(normal);
        }
        if let &[a, b] = axes.as_slice() {
            axes.push(a.cross(b).normalized()?);
            break;
        }
    }
    let mut readings = axes
        .into_iter()
        .filter_map(|axis| read_layers(source, axis, band).ok())
        .collect::<Vec<_>>();
    readings.sort_by_key(|(_, layers)| layers.len());
    let (frame, layers) = readings.into_iter().next().ok_or("no axis every face is square to or along")?;
    let grown = layers
        .iter()
        .map(|layer| layer.outlines.iter().map(|outline| grow_forms(outline, d, band)).collect::<Result<Vec<_>, _>>())
        .collect::<Result<Vec<_>, _>>()?;
    // A convex prism of planes has a direct builder already.
    let convex = |outline: &Outline| {
        outline.items.iter().all(|item| !matches!(item, Item::Side(Element { arc: Some(_), .. })))
            && outline.items.len() == 2 * outline.items.iter().filter(|item| matches!(item, Item::Side(_))).count()
    };
    if layers.len() == 1 && grown[0].len() == 1 && grown[0][0].len() == 1 && convex(&grown[0][0][0].outline) {
        return Err("a convex prism".into());
    }
    for (layer, outlines) in layers.iter().zip(&grown) {
        // At the end of every form's growths, each outline in the form it has there.
        let mut ends = outlines.iter().flatten().map(|form| form.to).collect::<Vec<_>>();
        ends.sort_by(f64::total_cmp);
        ends.dedup();
        for s in ends {
            keeps_structure(layer, &outlines.iter().map(|forms| form_at(forms, s)).collect::<Vec<_>>(), s, band)?;
        }
    }
    let sweeps = visible_sweeps(&layers, &grown, d, band)?;
    let solid = Assembly::new(source, frame, &layers, d, band).build(&sweeps)?;
    if !solid.solid.validate().is_empty() {
        return Err(format!("the body does not validate: {:?}", solid.solid.validate().first()));
    }
    if layers.len() == 1 {
        return Ok(solid);
    }
    let OffsetShellResultRecord { solid, face_images } = solid;
    let report = crate::solid_self_intersections(&solid, crate::SelfIntersectionOptions::for_solid(&solid)).map_err(|e| e.to_string())?;
    if report.is_flagged() || report.undecided > 0 || report.truncated {
        return Err("the layers' growths cross".into());
    }
    Ok(OffsetShellResultRecord { solid, face_images })
}

/// The outward unit normal of a planar face.
fn plane_normal(face: &FaceRecord) -> Option<Vec3> {
    let Some(crate::AnalyticSurface::Plane { u_dir, v_dir, .. }) = face.surface.analytic() else { return None };
    let normal = u_dir.cross(*v_dir).normalized().ok()?;
    Some(if face.same_sense { normal } else { normal.scale(-1.0) })
}

/// The circle a face's surface sweeps along `up`: its plan centre and radius,
/// and whether the face looks away from the centre.
fn cylinder_wall(face: &FaceRecord, frame: &Frame, band: f64) -> Option<(Plan, f64, bool)> {
    let surface = &face.surface;
    let [u0, u1] = surface.domain_u().ok()?;
    let [v0, v1] = surface.domain_v().ok()?;
    let ruled = |a: Vec3, b: Vec3| {
        let run = b.sub(a);
        run.cross(frame.up).length() <= 1e-9 * run.length().max(band)
    };
    let along_v = surface.degree_v == 1 && surface.control_points.iter().all(|row| {
        row.len() == 2 && (row[0].w - row[1].w).abs() <= 1e-12 * row[0].w.abs()
            && row[0].point().is_ok_and(|a| row[1].point().is_ok_and(|b| ruled(a, b)))
    });
    let along_u = surface.degree_u == 1 && surface.control_points.len() == 2
        && surface.control_points[0].iter().zip(&surface.control_points[1]).all(|(a, b)| {
            (a.w - b.w).abs() <= 1e-12 * a.w.abs() && a.point().is_ok_and(|a| b.point().is_ok_and(|b| ruled(a, b)))
        });
    let (degree, spans) = if along_v { (surface.degree_u, surface.control_points.len()) } else if along_u { (surface.degree_v, surface.control_points[0].len()) } else { return None };
    if degree != 2 || spans > 17 {
        return None;
    }
    // Five points settle a conic span; thirteen a span leave no doubt.
    let count = 13 * spans;
    let at = |k: usize| {
        let t = k as f64 / count as f64;
        let p = if along_v { surface.evaluate(u0 + (u1 - u0) * t, 0.5 * (v0 + v1)) } else { surface.evaluate(0.5 * (u0 + u1), v0 + (v1 - v0) * t) };
        p.ok().map(|p| frame.plan(p))
    };
    let points = (0..=count).map(at).collect::<Option<Vec<_>>>()?;
    let (a, b, c) = (points[0], points[count / 3], points[2 * count / 3]);
    let (p, q) = (minus(b, a), minus(c, a));
    let twice = 2.0 * cross(p, q);
    if twice.abs() <= 1e-9 * norm(p) * norm(q) {
        return None;
    }
    let center = [a[0] + (q[1] * dot(p, p) - p[1] * dot(q, q)) / twice, a[1] + (p[0] * dot(q, q) - q[0] * dot(p, p)) / twice];
    let radius = gap(a, center);
    if points.iter().any(|&p| (gap(p, center) - radius).abs() > 1e-3 * band) {
        return None;
    }
    let (u, v) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
    let normal = frame.plan(surface.normal(u, v).ok()?);
    let outward = dot(normal, minus(frame.plan(surface.evaluate(u, v).ok()?), center)) > 0.0;
    Some((center, radius, outward == face.same_sense))
}

/// Read `source` as layers along `up`.
fn read_layers(source: &BrepSolid, up: Vec3, band: f64) -> Result<(Frame, Vec<Layer>), String> {
    enum Wall {
        Flat(Vec3),
        Round(Plan, f64, bool),
    }
    let e1 = up.perpendicular()?;
    let frame = Frame { e1, e2: up.cross(e1), up };
    let points: HashMap<u64, Vec3> = source.vertices.iter().map(|v| (v.id, v.point)).collect();
    let edges: HashMap<u64, &EdgeRecord> = source.edges.iter().map(|e| (e.id, e)).collect();
    let mut levels: Vec<f64> = Vec::new();
    let mut walls = Vec::new();
    for face in &source.shells[0].faces {
        match plane_normal(face) {
            Some(normal) if normal.cross(up).length() <= 1e-10 => {
                let edge = edges.get(&face.loops[0].coedges[0].edge_id).ok_or("a missing edge")?;
                levels.push(points[&edge.start_vertex_id].dot(up));
            }
            Some(normal) if normal.dot(up).abs() <= 1e-10 => walls.push((face, Wall::Flat(normal))),
            Some(_) => return Err("a slanted plane".into()),
            None => {
                let (center, radius, outward) = cylinder_wall(face, &frame, band).ok_or("a wall that is no cylinder along the axis")?;
                walls.push((face, Wall::Round(center, radius, outward)));
            }
        }
    }
    levels.sort_by(f64::total_cmp);
    levels.dedup_by(|a, b| *a - *b <= 1e-3 * band);
    if levels.len() < 2 || levels.windows(2).any(|w| w[1] - w[0] <= 1e3 * band) {
        return Err("caps nearer than the reading separates".into());
    }
    let mut layers = Vec::new();
    for pair in levels.windows(2) {
        let (low, high) = (pair[0], pair[1]);
        let middle = 0.5 * (low + high);
        let mut elements = Vec::new();
        for (face, wall) in &walls {
            // Where the wall's own boundary passes this height: up at the end
            // of an element, down at the start of one. A seam is neither.
            let mut uses: HashMap<u64, i32> = HashMap::default();
            let mut spans = false;
            for coedge in face.loops.iter().flat_map(|l| &l.coedges) {
                let edge = edges.get(&coedge.edge_id).ok_or("a missing edge")?;
                if edge.degenerate {
                    return Err("a wall with a pole".into());
                }
                let (a, b) = (points[&edge.start_vertex_id].dot(up), points[&edge.end_vertex_id].dot(up));
                if (a - b).abs() <= 1e-3 * band {
                    let [t0, t1] = [edge.t0, edge.t1];
                    let mid = edge.curve.evaluate(0.5 * (t0 + t1))?.dot(up);
                    if (mid - a).abs() > 1e-3 * band {
                        return Err("a wall edge that leaves its level".into());
                    }
                    continue;
                }
                if edge.curve.straight_segment(1e-3 * band).is_none()
                    || gap(frame.plan(points[&edge.start_vertex_id]), frame.plan(points[&edge.end_vertex_id])) > 1e-2 * band
                {
                    return Err("a wall edge neither level nor along the axis".into());
                }
                if a.min(b) < middle && a.max(b) > middle {
                    spans = true;
                    *uses.entry(edge.id).or_default() += if (a < b) == coedge.forward { 1 } else { -1 };
                }
            }
            let mut starts = Vec::new();
            let mut ends = Vec::new();
            for (id, way) in uses {
                let at = frame.plan(points[&edges[&id].start_vertex_id]);
                match way {
                    1 => ends.push(at),
                    -1 => starts.push(at),
                    _ => {}
                }
            }
            if starts.len() != ends.len() {
                return Err("a wall that does not close at this height".into());
            }
            match wall {
                Wall::Flat(normal) => {
                    let way = frame.plan(up.cross(*normal));
                    let order = |a: &Plan, b: &Plan| dot(*a, way).total_cmp(&dot(*b, way));
                    starts.sort_by(order);
                    ends.sort_by(order);
                    for (k, (&from, &to)) in starts.iter().zip(&ends).enumerate() {
                        if dot(minus(to, from), way) <= 1e3 * band || (k > 0 && dot(minus(from, ends[k - 1]), way) <= band) {
                            return Err("a wall's pieces do not alternate".into());
                        }
                        elements.push(Element { from, to, arc: None, source: face.id });
                    }
                }
                Wall::Round(center, radius, outward) => {
                    let turn = if *outward { 1.0 } else { -1.0 };
                    match (starts.as_slice(), ends.as_slice()) {
                        ([], []) => {
                            let reach = face.loops.iter().flat_map(|l| &l.coedges).map(|c| points[&edges[&c.edge_id].start_vertex_id].dot(up));
                            let (bottom, top) = reach.fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), z| (l.min(z), h.max(z)));
                            if spans || (bottom < middle && top > middle) {
                                let from = along(*center, [1.0, 0.0], *radius);
                                elements.push(Element { from, to: from, arc: Some(Arc { center: *center, radius: *radius, start: 0.0, sweep: turn * TAU }), source: face.id });
                            }
                        }
                        (&[from], &[to]) => {
                            let angle = |p: Plan| (p[1] - center[1]).atan2(p[0] - center[0]);
                            let start = angle(from);
                            let sweep = (turn * (angle(to) - start)).rem_euclid(TAU);
                            if sweep * radius <= 1e3 * band || (TAU - sweep) * radius <= 1e3 * band {
                                return Err("an arc too short or too long to read".into());
                            }
                            elements.push(Element { from, to, arc: Some(Arc { center: *center, radius: *radius, start, sweep: turn * sweep }), source: face.id });
                        }
                        _ => return Err("a round wall in pieces".into()),
                    }
                }
            }
        }
        let outlines = chain(elements, band)?;
        if outlines.is_empty() {
            return Err("an empty layer".into());
        }
        layers.push(Layer { low, high, outlines });
    }
    Ok((frame, layers))
}

/// Chain elements end to start into closed outlines, joining a segment to the
/// one that carries straight on.
fn chain(mut rest: Vec<Element>, band: f64) -> Result<Vec<Vec<Element>>, String> {
    let mut outlines = Vec::new();
    while let Some(first) = rest.pop() {
        let mut outline = vec![first];
        while !first.closed() && gap(outline[outline.len() - 1].to, first.from) > band {
            let end = outline[outline.len() - 1].to;
            let mut next = rest.iter().enumerate().filter(|(_, e)| !e.closed() && gap(e.from, end) <= band).map(|(k, _)| k);
            let (Some(k), None) = (next.next(), next.next()) else { return Err("an outline that stops or branches".into()) };
            outline.push(rest.swap_remove(k));
        }
        let mut k = 0;
        while outline.len() > 2 && k < outline.len() {
            let next = (k + 1) % outline.len();
            let (a, b) = (outline[k], outline[next]);
            if a.arc.is_none() && b.arc.is_none() && cross(a.tangent(true), b.tangent(false)).abs() <= 1e-10 && dot(a.tangent(true), b.tangent(false)) > 0.0 {
                outline[k].to = b.to;
                outline.remove(next);
                k = 0;
            } else {
                k += 1;
            }
        }
        outlines.push(outline);
    }
    Ok(outlines)
}

/// An outline as it is for the growths above `from`, up to `to`.
struct Form {
    from: f64,
    to: f64,
    outline: Outline,
}

/// The form in force at growth `s`.
fn form_at(forms: &[Form], s: f64) -> &Outline {
    &forms.iter().find(|form| s <= form.to).unwrap_or(&forms[forms.len() - 1]).outline
}

/// The outline's forms over the growths from 0 to `d`: a new one at the radius
/// of every concave round between straight walls that the growth closes.
fn grow_forms(outline: &[Element], d: f64, band: f64) -> Result<Vec<Form>, String> {
    let count = outline.len();
    let mut radii = outline.iter().filter_map(|e| e.arc).filter(|a| a.sweep < 0.0 && a.radius < d).map(|a| a.radius).collect::<Vec<_>>();
    if !radii.is_empty() && !crate::switch!("BREP_OFFSET_LAYERED_CLOSED_ROUNDS", true) {
        return Err("a concave round the growth closes".into());
    }
    radii.sort_by(f64::total_cmp);
    radii.dedup_by(|a, b| *a - *b <= 1e-3 * band);
    let mut forms = Vec::new();
    let mut from = 0.0;
    for to in radii.into_iter().chain([d]) {
        if to - from <= 1e3 * band {
            return Err("two rounds that close too near each other to tell".into());
        }
        // The rounds closed by now are gone, their walls run on to a corner.
        let gone = |e: &Element| e.arc.is_some_and(|a| a.sweep < 0.0 && a.radius <= from + 1e-3 * band);
        let mut left = Vec::with_capacity(count);
        for (k, element) in outline.iter().enumerate() {
            if gone(element) {
                continue;
            }
            let mut element = *element;
            for (other, end) in [((k + count - 1) % count, false), ((k + 1) % count, true)] {
                if !gone(&outline[other]) {
                    continue;
                }
                let round = &outline[other];
                let beyond = &outline[if end { (k + 2) % count } else { (k + count - 2) % count }];
                let (t, u) = (element.tangent(end), beyond.tangent(!end));
                let smooth = |a: Plan, b: Plan| cross(a, b).abs() <= 1e-9 && dot(a, b) > 0.0;
                let turn = cross(t, u);
                if element.arc.is_some() || beyond.arc.is_some() || gone(beyond) || turn.abs() <= 1e-6
                    || !smooth(t, round.tangent(!end)) || !smooth(u, round.tangent(end))
                    || round.arc.is_none_or(|a| a.sweep.abs() >= PI - 1e-6)
                {
                    return Err("a round the growth closes that is not between two straight walls".into());
                }
                let (here, there) = if end { (element.to, beyond.from) } else { (element.from, beyond.to) };
                let corner = along(here, t, cross(minus(there, here), u) / turn);
                if end { element.to = corner } else { element.from = corner }
            }
            left.push(element);
        }
        forms.push(Form { from, to, outline: grow_outline(&left, to, to < d, band)? });
        from = to;
    }
    Ok(forms)
}

/// `closing`: a round may shrink to a point at `d`, where the next form begins.
fn grow_outline(outline: &[Element], d: f64, closing: bool, band: f64) -> Result<Outline, String> {
    if let [only] = outline {
        let arc = only.arc.filter(|_| only.closed()).ok_or("an outline of one open element")?;
        if arc.sweep < 0.0 && arc.radius <= d + 1e3 * band {
            return Err("a bore the growth closes".into());
        }
        let joint = Joint { vertex: only.from, w: [arc.sweep.signum(), 0.0] };
        return Ok(Outline { items: vec![Item::Side(*only)], joints: vec![joint] });
    }
    let count = outline.len();
    let mut items = Vec::new();
    let mut joints = Vec::new();
    for (k, element) in outline.iter().enumerate() {
        let before = &outline[(k + count - 1) % count];
        let vertex = element.from;
        let (t0, t1) = (before.tangent(true), element.tangent(false));
        let (n0, n1) = (right(t0), right(t1));
        let turn = cross(t0, t1).atan2(dot(t0, t1));
        if turn.abs() <= 1e-9 {
            joints.push(Joint { vertex, w: n1 });
        } else if turn >= PI - 1e-6 || turn <= 1e-6 - PI {
            return Err("an outline that turns back on itself".into());
        } else if turn > 1e-6 {
            joints.push(Joint { vertex, w: n0 });
            items.push(Item::Corner { at: vertex, start: n0[1].atan2(n0[0]), sweep: turn });
            joints.push(Joint { vertex, w: n1 });
        } else if turn < -1e-6 && before.arc.is_none() && element.arc.is_none() {
            // Both moved segments pass through vertex + s·w: w·n0 = w·n1 = 1.
            let sum = [n0[0] + n1[0], n0[1] + n1[1]];
            joints.push(Joint { vertex, w: along([0.0; 2], sum, 1.0 / (1.0 + dot(n0, n1))) });
        } else {
            return Err("a concave corner on an arc, or a turn too slight to tell".into());
        }
        let closes = |arc: Arc| arc.sweep < 0.0 && arc.radius <= d + 1e3 * band;
        if element.arc.is_some_and(|arc| closes(arc) && !(closing && (arc.radius - d).abs() <= 1e-3 * band)) {
            return Err("a concave round the growth closes".into());
        }
        items.push(Item::Side(*element));
    }
    Ok(Outline { items, joints })
}

const STATIONS: usize = 16;

/// A moved piece as it lies in the plane.
#[derive(Clone, Copy, Debug)]
enum Piece {
    Segment(Plan, Plan),
    Round(Arc),
}

impl Outline {
    /// Whether item `index` is an arc shrunk to a point at growth `s`.
    fn gone(&self, index: usize, s: f64, band: f64) -> bool {
        self.arc(index, s).is_some_and(|arc| arc.radius <= band)
    }
    fn piece(&self, index: usize, s: f64) -> Piece {
        match self.arc(index, s) {
            Some(arc) => Piece::Round(arc),
            None => Piece::Segment(self.joints[index].at(s), self.end(index).at(s)),
        }
    }
}

/// Whether two pieces meet, or come within `band` of it where they would
/// touch. Closed forms: nothing between two samples is missed.
fn meet(a: Piece, b: Piece, band: f64) -> bool {
    let on_segment = |a: Plan, b: Plan, x: Plan| {
        let run = minus(b, a);
        let t = dot(minus(x, a), run) / norm(run);
        t >= -band && t <= norm(run) + band
    };
    let on_arc = |arc: Arc, x: Plan| {
        let r = minus(x, arc.center);
        let slack = band / arc.radius.max(band);
        let at = turned(arc, r[1].atan2(r[0]));
        at <= arc.sweep.abs() + slack || at >= TAU - slack
    };
    match (a, b) {
        (Piece::Segment(a, b), Piece::Segment(p, q)) => {
            let (u, w) = (minus(b, a), minus(q, p));
            let den = cross(u, w);
            if den.abs() <= 1e-12 * norm(u) * norm(w) {
                // Parallel: they meet when one runs over the other.
                return cross(u, minus(p, a)).abs() <= band * norm(u)
                    && (on_segment(a, b, p) || on_segment(a, b, q) || on_segment(p, q, a));
            }
            let x = along(a, u, cross(minus(p, a), w) / den);
            on_segment(a, b, x) && on_segment(p, q, x)
        }
        (Piece::Segment(a, b), Piece::Round(arc)) | (Piece::Round(arc), Piece::Segment(a, b)) => {
            let run = minus(b, a);
            let way = [run[0] / norm(run), run[1] / norm(run)];
            let foot = along(a, way, dot(minus(arc.center, a), way));
            let height = gap(foot, arc.center);
            if height > arc.radius + band {
                return false;
            }
            let half = (arc.radius * arc.radius - height * height).max(0.0).sqrt();
            [-half, half].into_iter().any(|t| {
                let x = along(foot, way, t);
                on_segment(a, b, x) && on_arc(arc, x)
            })
        }
        (Piece::Round(a), Piece::Round(b)) => {
            let run = minus(b.center, a.center);
            let between = norm(run);
            if between > a.radius + b.radius + band || between < (a.radius - b.radius).abs() - band {
                return false;
            }
            if between <= band {
                // One circle: they meet when one's end lies on the other.
                let end = |arc: Arc, t: f64| along(arc.center, polar(arc.start + arc.sweep * t), arc.radius);
                return on_arc(a, end(b, 0.0)) || on_arc(a, end(b, 1.0)) || on_arc(b, end(a, 0.0));
            }
            let way = [run[0] / between, run[1] / between];
            let t = (between * between + a.radius * a.radius - b.radius * b.radius) / (2.0 * between);
            let half = (a.radius * a.radius - t * t).max(0.0).sqrt();
            [-half, half].into_iter().any(|h| {
                let x = along(along(a.center, way, t), right(way), h);
                on_arc(a, x) && on_arc(b, x)
            })
        }
    }
}

/// How far apart two pieces lie: zero where they meet.
fn apart(a: Piece, b: Piece) -> f64 {
    let within = |arc: Arc, x: Plan| {
        let r = minus(x, arc.center);
        arc.sweep.abs() >= TAU || turned(arc, r[1].atan2(r[0])) <= arc.sweep.abs()
    };
    let end = |piece: Piece, last: bool| match piece {
        Piece::Segment(a, b) => if last { b } else { a },
        Piece::Round(arc) => along(arc.center, polar(arc.start + if last { arc.sweep } else { 0.0 }), arc.radius),
    };
    let to = |piece: Piece, x: Plan| match piece {
        Piece::Round(arc) if within(arc, x) => (gap(x, arc.center) - arc.radius).abs(),
        Piece::Segment(a, b) if norm(minus(b, a)) > 0.0 => {
            let run = minus(b, a);
            gap(x, along(a, run, (dot(minus(x, a), run) / dot(run, run)).clamp(0.0, 1.0)))
        }
        _ => gap(x, end(piece, false)).min(gap(x, end(piece, true))),
    };
    if meet(a, b, 0.0) {
        return 0.0;
    }
    // The nearest pair has an end in it, or lies on a normal of both.
    let mut least = f64::INFINITY;
    for (one, two) in [(a, b), (b, a)] {
        for last in [false, true] {
            least = least.min(to(two, end(one, last)));
        }
        let Piece::Round(arc) = two else { continue };
        match one {
            Piece::Segment(p, q) => {
                let run = minus(q, p);
                let t = dot(minus(arc.center, p), run) / dot(run, run);
                if t > 0.0 && t < 1.0 {
                    least = least.min(to(two, along(p, run, t)));
                }
            }
            Piece::Round(own) => {
                let between = gap(own.center, arc.center);
                if between > 0.0 {
                    let way = minus(arc.center, own.center);
                    for sign in [-1.0, 1.0] {
                        let x = along(own.center, way, sign * own.radius / between);
                        if within(own, x) {
                            least = least.min(to(two, x));
                        }
                    }
                }
            }
        }
    }
    least
}

/// Whether an outline keeps to one side of another layer's outlines over the
/// whole height between two levels: `Ok`, or that it could not be told.
///
/// Between two levels each growth only rises or only falls, and a growth's
/// change moves no point of its outline further than the change times the
/// longest joint. So over a stretch of height the outlines come nearer by no
/// more than those two moves, and where the distances at the stretch's ends
/// add up to more they do not meet in it. Otherwise the stretch is halved.
/// Outlines may touch AT a level, where one layer's growth begins or ends;
/// next to such a level the stretch is halved until nothing can be hidden.
fn never_cross(ours: (&Outline, Zone), theirs: (&[&Outline], Zone), levels: [f64; 2], d: f64, band: f64) -> Result<(), String> {
    const HALVINGS: usize = 44;
    let touch = 1e-3 * band;
    let longest = |outline: &Outline| outline.joints.iter().map(|joint| norm(joint.w)).fold(1.0, f64::max);
    let (our_pace, their_pace) = (longest(ours.0), theirs.0.iter().map(|o| longest(o)).fold(1.0, f64::max));
    let read = |z: f64| {
        // At a level the growths are exactly d or 0; next to one they are not.
        let growth = |zone: Zone| match zone {
            Zone::Above(level) | Zone::Below(level) if !levels.contains(&z) => ((d - (z - level).abs()) * (d + (z - level).abs())).max(0.0).sqrt(),
            _ => zone.growth(z, d),
        };
        let (s, t) = (growth(ours.1), growth(theirs.1));
        let others = theirs.0.iter().flat_map(|o| (0..o.items.len()).map(move |k| o.piece(k, t))).collect::<Vec<_>>();
        let least = (0..ours.0.items.len())
            .flat_map(|k| others.iter().map(move |&other| (k, other)))
            .map(|(k, other)| apart(ours.0.piece(k, s), other))
            .fold(f64::INFINITY, f64::min);
        (z, s, t, least)
    };
    let mut stretches = vec![(read(levels[0]), read(levels[1]), 0)];
    while let Some((low, high, halvings)) = stretches.pop() {
        let moves = our_pace * (low.1 - high.1).abs() + their_pace * (low.2 - high.2).abs();
        if low.3 + high.3 > moves + touch {
            continue;
        }
        let touches = |end: &(f64, f64, f64, f64)| levels.contains(&end.0) && end.3 <= touch;
        if (touches(&low) || touches(&high)) && (moves <= band || high.0 - low.0 <= 1e-9 * d) {
            continue;
        }
        let middle = read(0.5 * (low.0 + high.0));
        if halvings == HALVINGS || middle.3 <= touch {
            return Err("an outline another layer crosses".into());
        }
        stretches.extend([(low, middle, halvings + 1), (middle, high, halvings + 1)]);
    }
    Ok(())
}

/// The layer's outlines at the full growth are the boundary of the grown
/// region: no segment turned round and no two pieces meeting but where they
/// join. An outline that crosses nothing is nearer the region than the growth
/// everywhere or nowhere, which its samples then tell.
fn keeps_structure(layer: &Layer, outlines: &[&Outline], d: f64, band: f64) -> Result<(), String> {
    let mut pieces: Vec<(usize, usize, usize, Piece)> = Vec::new();
    for (which, outline) in outlines.iter().enumerate() {
        let count = outline.items.len();
        for index in 0..count {
            if outline.gone(index, d, band) {
                continue;
            }
            let piece = outline.piece(index, d);
            if let (Item::Side(element), Piece::Segment(a, b)) = (outline.items[index], piece) {
                if dot(minus(b, a), element.tangent(false)) <= 1e3 * band {
                    return Err("a wall the growth closes".into());
                }
            }
            pieces.push((which, index, count, piece));
            for k in 0..=STATIONS {
                let p = outline.sample(index, d, k as f64 / STATIONS as f64);
                if layer.distance(p) < d - 1e-3 * band {
                    return Err("an outline that grows into itself".into());
                }
            }
        }
    }
    for (k, &(which, i, count, a)) in pieces.iter().enumerate() {
        for &(other, j, _, b) in &pieces[k + 1..] {
            // Neighbours, or parted only by rounds shrunk to a point.
            let runs_on = |a: usize, b: usize| {
                let mut k = (a + 1) % count;
                while k != b && outlines[which].gone(k, d, band) {
                    k = (k + 1) % count;
                }
                k == b
            };
            let joined = which == other && (runs_on(i, j) || runs_on(j, i));
            if !joined && meet(a, b, band) {
                return Err("two grown walls meet".into());
            }
        }
    }
    Ok(())
}

/// Every outline's sweeps that bound the union, each over its whole height.
fn visible_sweeps<'a>(layers: &[Layer], grown: &'a [Vec<Vec<Form>>], d: f64, band: f64) -> Result<Vec<Sweep<'a>>, String> {
    let mut levels: Vec<f64> = layers.iter().flat_map(|l| [l.low - d, l.low, l.low + d, l.high - d, l.high, l.high + d]).collect();
    for (layer, outlines) in layers.iter().zip(grown) {
        for form in outlines.iter().flatten().filter(|form| form.from > 0.0) {
            let u = ((d - form.from) * (d + form.from)).sqrt();
            levels.extend([layer.low - u, layer.high + u]);
        }
    }
    levels.sort_by(f64::total_cmp);
    levels.dedup_by(|a, b| *a - *b <= 1e-3 * band);
    let mut sweeps: Vec<Sweep> = Vec::new();
    for pair in levels.windows(2) {
        let (low, high) = (pair[0], pair[1]);
        if high - low <= 1e3 * band {
            return Err("two events nearer than the reading separates".into());
        }
        for (own, layer) in layers.iter().enumerate() {
            let middle = 0.5 * (low + high);
            let zone = layer.zone(middle);
            if layer.growth(middle, d, 0.0).is_none() {
                continue;
            }
            for forms in &grown[own] {
                let outline = form_at(forms, zone.growth(middle, d));
                let mut clear = true;
                for (other, layer) in layers.iter().enumerate().filter(|&(other, _)| other != own) {
                    let Some(reach) = layer.growth(middle, d, 0.0) else { continue };
                    let theirs = grown[other].iter().map(|forms| form_at(forms, reach)).collect::<Vec<_>>();
                    never_cross((outline, zone), (&theirs, layer.zone(middle)), [low, high], d, band)?;
                    // One side of all of theirs, so any point tells which.
                    let margin = layer.distance(outline.sample(0, zone.growth(middle, d), 0.5)) - reach;
                    if margin.abs() <= band {
                        return Err("two layers' growths touch".into());
                    }
                    clear &= margin > 0.0;
                }
                if !clear {
                    continue;
                }
                // The same outline carried on, by this layer or by the next
                // one where the walls run on past a level.
                match sweeps.iter_mut().find(|s| {
                    let ended = s.outline(true);
                    (s.high - low).abs() <= band && s.zone == zone
                        && (same_outline(ended, outline, d, band) || forms.iter().any(|form| std::ptr::eq(&form.outline, ended)))
                }) {
                    Some(sweep) => {
                        sweep.high = high;
                        let last = sweep.parts.len() - 1;
                        if same_outline(sweep.parts[last].0, outline, d, band) {
                            sweep.parts[last].1 = high;
                        } else {
                            sweep.parts.push((outline, high));
                        }
                        sweep.layers[1] = own;
                    }
                    None => sweeps.push(Sweep { parts: vec![(outline, high)], zone, low, high, layers: [own; 2] }),
                }
            }
        }
    }
    Ok(sweeps)
}

fn same_outline(a: &Outline, b: &Outline, d: f64, band: f64) -> bool {
    std::ptr::eq(a, b) || (a.items.len() == b.items.len() && [0.5 * d, d].iter().all(|&s| offset_between(a, s, b, s, band).is_some()))
}

/// For each item of `b` grown by `t`, the item of `a` grown by `s` that lies
/// on it, `None` for one shrunk to a point: or `None` where the two are not
/// one outline.
fn offset_between(a: &Outline, s: f64, b: &Outline, t: f64, band: f64) -> Option<Vec<Option<usize>>> {
    let live = |o: &Outline, s: f64| (0..o.items.len()).filter(|&k| !o.gone(k, s, band)).collect::<Vec<_>>();
    let (ours, theirs) = (live(a, s), live(b, t));
    let count = ours.len();
    if count == 0 || count != theirs.len() {
        return None;
    }
    let turn = (0..count).find(|k| {
        (0..count).all(|n| {
            let (i, j) = (ours[n], theirs[(n + k) % count]);
            gap(a.joints[i].at(s), b.joints[j].at(t)) <= band
                && gap(a.sample(i, s, 0.5), b.sample(j, t, 0.5)) <= band
                && a.arc(i, s).is_some() == b.arc(j, t).is_some()
        })
    })?;
    let mut map = vec![None; b.items.len()];
    for n in 0..count {
        map[theirs[(n + turn) % count]] = Some(ours[n]);
    }
    Some(map)
}

/// A level outline's edges as an outline's items walk them: `None` where the
/// item has shrunk to a point.
type Ring = Vec<Option<u64>>;

struct Assembly<'a> {
    source: &'a BrepSolid,
    frame: Frame,
    layers: &'a [Layer],
    d: f64,
    band: f64,
    next: u64,
    vertices: Vec<VertexRecord>,
    edges: Vec<EdgeRecord>,
    faces: Vec<FaceRecord>,
    images: Vec<u64>,
}

impl<'a> Assembly<'a> {
    fn new(source: &'a BrepSolid, frame: Frame, layers: &'a [Layer], d: f64, band: f64) -> Self {
        Assembly { source, frame, layers, d, band, next: 0, vertices: Vec::new(), edges: Vec::new(), faces: Vec::new(), images: Vec::new() }
    }

    fn id(&mut self) -> u64 {
        self.next += 1;
        self.next
    }

    fn vertex(&mut self, point: Vec3) -> u64 {
        if let Some(known) = self.vertices.iter().find(|v| v.point.sub(point).length() <= self.band) {
            return known.id;
        }
        let id = self.id();
        self.vertices.push(VertexRecord { id, point });
        id
    }

    fn edge(&mut self, curve: NurbsCurve, from: u64, to: u64, degenerate: bool) -> Result<u64, String> {
        let [t0, t1] = curve.domain()?;
        let id = self.id();
        self.edges.push(EdgeRecord { id, curve, t0, t1, start_vertex_id: from, end_vertex_id: to, degenerate, name: None });
        Ok(id)
    }

    fn curve(&self, id: u64) -> &NurbsCurve {
        &self.edges.iter().find(|e| e.id == id).expect("an edge of this assembly").curve
    }

    fn coedge(&mut self, edge_id: u64, forward: bool, pcurve: NurbsCurve) -> CoedgeRecord {
        CoedgeRecord { id: self.id(), edge_id, forward, pcurve }
    }

    fn face(&mut self, surface: NurbsSurface, loops: Vec<Vec<CoedgeRecord>>, source: u64) {
        let loops = loops.into_iter().map(|coedges| LoopRecord { id: self.id(), coedges }).collect();
        let id = self.id();
        self.faces.push(FaceRecord { id, surface, same_sense: true, loops, name: None });
        self.images.push(source);
    }

    /// The edges of `sweep`'s outline at height `z`.
    fn ring(&mut self, sweep: &Sweep, at_end: bool) -> Result<Ring, String> {
        let z = if at_end { sweep.high } else { sweep.low };
        let s = sweep.zone.growth(z, self.d);
        let outline = sweep.outline(at_end);
        let mut ring = Vec::with_capacity(outline.items.len());
        for index in 0..outline.items.len() {
            let (a, b) = (outline.joints[index].at(s), outline.end(index).at(s));
            let (p, q) = (self.frame.space(a, z), self.frame.space(b, z));
            let curve = match outline.arc(index, s) {
                Some(arc) if arc.radius <= self.band => {
                    ring.push(None);
                    continue;
                }
                Some(arc) => {
                    let start = polar(arc.start);
                    let across = [-arc.sweep.signum() * start[1], arc.sweep.signum() * start[0]];
                    make_arc(self.frame.space(arc.center, z), self.frame.direction(start), self.frame.direction(across), arc.radius, 0.0, arc.sweep.abs())?
                }
                None => make_line(p, q)?,
            };
            let (from, to) = (self.vertex(p), self.vertex(q));
            ring.push(Some(self.edge(curve, from, to, false)?));
        }
        Ok(ring)
    }

    /// The section's profile over the sweep's height as (growth, height,
    /// weight) control points: a line, or an arc of the quarter circle.
    fn profile(&self, sweep: &Sweep) -> Vec<[f64; 3]> {
        let d = self.d;
        let at = |z: f64| (sweep.zone.growth(z, d), z);
        let ((s0, z0), (s1, z1)) = (at(sweep.low), at(sweep.high));
        let level = match sweep.zone {
            Zone::Beside => return vec![[s0, z0, 1.0], [s1, z1, 1.0]],
            Zone::Above(level) | Zone::Below(level) => level,
        };
        // The tangents at the ends meet at (d·cos m, d·sin m)/cos h, m the
        // middle angle and h half the span.
        let (a, b) = ((z0 - level).atan2(s0), (z1 - level).atan2(s1));
        let (middle, half) = (0.5 * (a + b), 0.5 * (b - a));
        vec![[s0, z0, 1.0], [d * middle.cos() / half.cos(), level + d * middle.sin() / half.cos(), half.cos()], [s1, z1, 1.0]]
    }

    fn profile_curve(profile: &[[f64; 3]], place: impl Fn(f64, f64) -> Vec3) -> Result<NurbsCurve, String> {
        let degree = profile.len() - 1;
        let knots = [vec![0.0; degree + 1], vec![1.0; degree + 1]].concat();
        NurbsCurve::new(degree, knots, profile.iter().map(|&[s, z, w]| Vec4::from_point(place(s, z), w)).collect())
    }

    fn sweep_faces(&mut self, sweep: &Sweep, low: &Ring, high: &Ring) -> Result<(), String> {
        let frame = self.frame;
        let band = self.band;
        let profile = self.profile(sweep);
        let parts = &sweep.parts;
        // The forms' bounds, as heights, growths and the profile's parameter.
        let heights = std::iter::once(sweep.low).chain(parts.iter().map(|p| p.1)).collect::<Vec<_>>();
        let growths = heights.iter().map(|&z| sweep.zone.growth(z, self.d)).collect::<Vec<_>>();
        let level = |z: f64| match sweep.zone { Zone::Beside => 0.0, Zone::Above(l) | Zone::Below(l) => z - l };
        let turn = |k: usize| level(heights[k]).atan2(growths[k]);
        let last = parts.len();
        let bounds = (0..=last)
            .map(|k| if k == 0 { 0.0 } else if k == last { 1.0 } else {
                let (middle, half) = (0.5 * (turn(0) + turn(last)), 0.5 * (turn(last) - turn(0)));
                0.5 + 0.5 * (0.5 * (turn(k) - middle)).tan() / (0.5 * half).tan()
            })
            .collect::<Vec<_>>();
        // The items and joints of each form that run on into the next one.
        let mut onward: Vec<Vec<Option<usize>>> = Vec::with_capacity(last);
        for k in 1..last {
            let (below, above) = (parts[k - 1].0, parts[k].0);
            let map = offset_between(below, growths[k], above, growths[k], self.band).ok_or("two forms that do not meet")?;
            let mut on = vec![None; below.items.len()];
            for (item, from) in map.into_iter().enumerate() {
                if let Some(from) = from {
                    on[from] = Some(item);
                } else if !above.gone(item, growths[k], self.band) {
                    return Err("a form with a new side".into());
                }
            }
            if on.iter().enumerate().any(|(item, next)| next.is_none() && !below.gone(item, growths[k], self.band)) {
                return Err("a side that ends where a form does".into());
            }
            onward.push(on);
        }
        onward.push(vec![None; parts[last - 1].0.items.len()]);
        let runs_on = |k: usize, joint: usize| -> Option<usize> {
            let (below, next) = (parts[k].0, onward[k][joint]?);
            let above = parts.get(k + 1)?.0;
            let (a, b) = (below.joints[joint], above.joints[next]);
            (gap(a.vertex, b.vertex) <= band && gap(a.w, b.w) <= 1e-12).then_some(next)
        };
        // Every riser as (edge, joint, the parameters it spans), under each
        // form it passes.
        type Riser = (u64, Joint, f64, f64);
        let mut risers: Vec<Vec<Option<Riser>>> = parts.iter().map(|p| vec![None; p.0.joints.len()]).collect();
        for k in 0..last {
            for index in 0..parts[k].0.joints.len() {
                if risers[k][index].is_some() {
                    continue;
                }
                let joint = parts[k].0.joints[index];
                let mut under = vec![(k, index)];
                while let Some(next) = runs_on(under[under.len() - 1].0, under[under.len() - 1].1) {
                    under.push((under[under.len() - 1].0 + 1, next));
                }
                let end = under[under.len() - 1].0 + 1;
                let from = self.vertex(frame.space(joint.at(growths[k]), heights[k]));
                let to = self.vertex(frame.space(joint.at(growths[end]), heights[end]));
                let curve = stretch(&Self::profile_curve(&profile, |s, z| frame.space(joint.at(s), z))?, bounds[k], bounds[end])?;
                let riser = (self.edge(curve, from, to, false)?, joint, bounds[k], bounds[end]);
                for (form, joint) in under {
                    risers[form][joint] = Some(riser);
                }
            }
        }
        let line = |a: Plan, b: Plan| make_line(Vec3::new(a[0], a[1], 0.0), Vec3::new(b[0], b[1], 0.0));
        for first in 0..last {
            for index in 0..parts[first].0.items.len() {
                // A face starts with its item, where no form below has it.
                if first > 0 && onward[first - 1].contains(&Some(index)) {
                    continue;
                }
                let mut chain = vec![(first, index)];
                while let Some(next) = onward[chain[chain.len() - 1].0][chain[chain.len() - 1].1] {
                    chain.push((chain[chain.len() - 1].0 + 1, next));
                }
                let finish = chain[chain.len() - 1].0 + 1;
                let mut left: Vec<Riser> = Vec::new();
                let mut across: Vec<Riser> = Vec::new();
                for &(form, item) in &chain {
                    let count = parts[form].0.items.len();
                    for (side, at) in [(&mut left, item), (&mut across, (item + 1) % count)] {
                        let riser = risers[form][at].ok_or("a joint with no riser")?;
                        if side.last().is_none_or(|known| known.0 != riser.0) {
                            side.push(riser);
                        }
                    }
                }
                let outline = parts[first].0;
                let (v0, v1) = (bounds[first], bounds[finish]);
                // Each riser's track in the chart, from its lower end.
                let (surface, source, tracks): (_, _, [Vec<NurbsCurve>; 2]) = match (outline.items[index], outline.arc(index, 0.0)) {
                    (item, Some(arc)) => {
                        let way = arc.sweep.signum();
                        let out = polar(arc.start);
                        let whole = Self::profile_curve(&profile, |s, z| frame.space(along(arc.center, out, arc.radius + if arc.radius == 0.0 { s } else { way * s }), z))?;
                        let surface = make_revolution(frame.space(arc.center, 0.0), frame.up.scale(way), &stretch(&whole, v0, v1)?, arc.sweep.abs())?;
                        let source = match item { Item::Side(e) if sweep.zone == Zone::Beside => e.source, _ => 0 };
                        // The stretch keeps the profile's parameter up to an affine change.
                        let v = |x: f64| (x - v0) / (v1 - v0);
                        let track = |side: &[Riser], u: f64| side.iter().map(|r| line([u, v(r.2)], [u, v(r.3)])).collect::<Result<Vec<_>, _>>();
                        (surface, source, [track(&left, 0.0)?, track(&across, 1.0)?])
                    }
                    (Item::Side(element), None) => {
                        let way = element.tangent(false);
                        let normal = right(way);
                        let place = |joint: Joint, s: f64| dot(minus(joint.at(s), element.from), way);
                        let (mut least, mut most) = (f64::INFINITY, f64::NEG_INFINITY);
                        for &(form, item) in &chain {
                            for joint in [parts[form].0.joints[item], parts[form].0.end(item)] {
                                for s in [growths[form], growths[form + 1]] {
                                    least = least.min(place(joint, s));
                                    most = most.max(place(joint, s));
                                }
                            }
                        }
                        let whole = |x: f64| Self::profile_curve(&profile, |s, z| frame.space(along(along(element.from, way, x), normal, s), z)).and_then(|c| stretch(&c, v0, v1));
                        let (near, far) = (whole(least)?, whole(most)?);
                        let surface = NurbsSurface::new(1, near.degree, vec![0.0, 0.0, 1.0, 1.0], near.knots.clone(), vec![near.control_points, far.control_points])?;
                        let unit = |x: f64| (x - least) / (most - least);
                        let track = |side: &[Riser]| {
                            side.iter()
                                .map(|&(_, joint, from, to)| {
                                    let mut track = stretch(&riser_trace(&profile, |s| unit(place(joint, s)))?, from, to)?;
                                    for control in &mut track.control_points {
                                        control.y = (control.y - v0 * control.w) / (v1 - v0);
                                    }
                                    Ok(track)
                                })
                                .collect::<Result<Vec<_>, String>>()
                        };
                        (surface, if sweep.zone == Zone::Beside { element.source } else { 0 }, [track(&left)?, track(&across)?])
                    }
                    (Item::Corner { .. }, None) => unreachable!("a corner is an arc"),
                };
                // Where the two level edges run in the chart, by the risers' ends.
                let end = |curve: &NurbsCurve, last: bool| -> Result<Plan, String> {
                    let [t0, t1] = curve.domain()?;
                    let p = curve.evaluate(if last { t1 } else { t0 })?;
                    Ok([p.x, p.y])
                };
                let [down, rise] = tracks;
                let bottom = line(end(&down[0], false)?, end(&rise[0], false)?)?;
                let top = line(end(&rise[rise.len() - 1], true)?, end(&down[down.len() - 1], true)?)?;
                let pole = |this: &mut Self, form: usize, at: usize, joint: Joint| -> Result<u64, String> {
                    let point = frame.space(joint.at(growths[at]), heights[at]);
                    if !parts[form].0.gone(chain[form - first].1, growths[at], this.band) {
                        return Err("a face with an open end".into());
                    }
                    let vertex = this.vertex(point);
                    this.edge(make_line(point, point)?, vertex, vertex, true)
                };
                let mut coedges = Vec::with_capacity(4);
                let edge = match low.get(index).copied().flatten().filter(|_| first == 0) {
                    Some(edge) => edge,
                    None => pole(self, first, first, left[0].1)?,
                };
                coedges.push(self.coedge(edge, true, bottom));
                for (riser, track) in across.iter().zip(rise) {
                    coedges.push(self.coedge(riser.0, true, track));
                }
                let (tip, item) = chain[chain.len() - 1];
                let (edge, forward) = match high.get(item).copied().flatten().filter(|_| finish == last) {
                    Some(edge) => (edge, false),
                    None => (pole(self, tip, finish, left[left.len() - 1].1)?, true),
                };
                coedges.push(self.coedge(edge, forward, top));
                for (riser, track) in left.iter().zip(down).rev() {
                    coedges.push(self.coedge(riser.0, false, track.reversed()?));
                }
                self.face(surface, vec![coedges], source);
            }
        }
        Ok(())
    }

    /// Whether a layer other than `own`, whose outline `p` is on, reaches `p`
    /// just past height `z`.
    fn covered(&self, p: Plan, z: f64, side: f64, own: usize) -> Result<bool, String> {
        for (_, layer) in self.layers.iter().enumerate().filter(|&(k, _)| k != own) {
            let Some(_) = layer.growth(z + side * 1e2 * self.band, self.d, 0.0) else { continue };
            let reach = layer.growth(z, self.d, self.band).unwrap_or(0.0);
            let reach = if reach <= (2.0 * self.d * self.band).sqrt() { 0.0 } else { reach };
            let margin = if layer.contains(p) { -layer.boundary(p) } else { layer.boundary(p) } - reach;
            if margin.abs() <= self.band {
                return Err("a level where two outlines touch".into());
            }
            if margin < 0.0 {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// The plane faces at height `z` between the outlines that end there and
    /// the outlines that begin there.
    fn caps(&mut self, z: f64, open: Vec<(&Sweep, Ring, bool)>) -> Result<(), String> {
        // Facing up: below it material, above it none; and the other way.
        let mut boundaries: [Vec<(Vec<Plan>, Vec<(u64, bool)>)>; 2] = Default::default();
        for (sweep, ring, ends_here) in open {
            let s = sweep.zone.growth(z, self.d);
            let outline = sweep.outline(ends_here);
            let probe = |index: usize| outline.sample(index, s, 0.5);
            let side = if ends_here { 1.0 } else { -1.0 };
            let own = sweep.layers[usize::from(ends_here)];
            let mut inside = None;
            for index in (0..ring.len()).filter(|&k| ring[k].is_some()) {
                let covered = self.covered(probe(index), z, side, own)?;
                if *inside.get_or_insert(covered) != covered {
                    return Err("a level outline covered in part".into());
                }
            }
            let inside = inside.ok_or("an outline of no length")?;
            let up = ends_here != inside;
            let mut walk = ring.iter().flatten().map(|&edge| (edge, true)).collect::<Vec<_>>();
            let mut points = (0..ring.len())
                .filter(|&k| ring[k].is_some())
                .flat_map(|k| (0..STATIONS).map(move |i| (k, i)))
                .map(|(k, i)| outline.sample(k, s, i as f64 / STATIONS as f64))
                .collect::<Vec<_>>();
            // As it stands an outline keeps the region that it bounds on its left.
            if inside {
                walk.reverse();
                walk.iter_mut().for_each(|e| e.1 = false);
                points.reverse();
            }
            boundaries[usize::from(up)].push((points, walk));
        }
        for (up, loops) in boundaries.into_iter().enumerate() {
            let up = up == 1;
            let area = |points: &[Plan]| (0..points.len()).map(|k| cross(points[k], points[(k + 1) % points.len()])).sum::<f64>() * 0.5;
            let (outer, holes): (Vec<_>, Vec<_>) = loops.into_iter().partition(|(points, _)| area(points) > 0.0);
            let mut regions = outer.into_iter().map(|outer| vec![outer]).collect::<Vec<_>>();
            for hole in holes {
                let home = (0..regions.len())
                    .filter(|&k| winding(&regions[k][0].0, hole.0[0]) > PI)
                    .min_by(|&a, &b| area(&regions[a][0].0).total_cmp(&area(&regions[b][0].0)))
                    .ok_or("a hole in no cap")?;
                regions[home].push(hole);
            }
            for region in regions {
                self.cap(z, up, region)?;
            }
        }
        Ok(())
    }

    fn cap(&mut self, z: f64, up: bool, mut region: Vec<(Vec<Plan>, Vec<(u64, bool)>)>) -> Result<(), String> {
        let frame = self.frame;
        if !up {
            for (_, walk) in &mut region {
                walk.reverse();
                walk.iter_mut().for_each(|e| e.1 = !e.1);
            }
        }
        // The control hulls of the edges bound the chart.
        let (mut low, mut high) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for &(edge, _) in region.iter().flat_map(|(_, walk)| walk) {
            for control in &self.curve(edge).control_points {
                let p = frame.plan(control.point()?);
                for k in 0..2 {
                    low[k] = low[k].min(p[k]);
                    high[k] = high[k].max(p[k]);
                }
            }
        }
        let size = minus(high, low);
        // u × v along the face's outward normal.
        let chart = |p: Plan| if up { minus(p, low) } else { [p[1] - low[1], p[0] - low[0]] };
        let [lu, lv] = if up { size } else { [size[1], size[0]] };
        let place = |u: f64, v: f64| Vec4::from_point(frame.space(if up { [low[0] + u, low[1] + v] } else { [low[0] + v, low[1] + u] }, z), 1.0);
        let surface = NurbsSurface::new(1, 1, vec![0.0, 0.0, lu, lu], vec![0.0, 0.0, lv, lv], vec![vec![place(0.0, 0.0), place(0.0, lv)], vec![place(lu, 0.0), place(lu, lv)]])?;
        let mut loops = Vec::with_capacity(region.len());
        for (_, walk) in region {
            let mut coedges = Vec::with_capacity(walk.len());
            for (edge, forward) in walk {
                let curve = self.curve(edge);
                let controls = curve.control_points.iter()
                    .map(|c| c.point().map(|p| {
                        let q = chart(frame.plan(p));
                        Vec4::from_point(Vec3::new(q[0], q[1], 0.0), c.w)
                    }))
                    .collect::<Result<Vec<_>, _>>()?;
                let pcurve = NurbsCurve::new(curve.degree, curve.knots.clone(), controls)?;
                let pcurve = if forward { pcurve } else { pcurve.reversed()? };
                coedges.push(self.coedge(edge, forward, pcurve));
            }
            loops.push(coedges);
        }
        // The source cap this one was moved from, where only one can be.
        let from = if up { z - self.d } else { z + self.d };
        let facing = if up { 1.0 } else { -1.0 };
        let mut sources = self.source.shells[0].faces.iter().filter(|face| {
            plane_normal(face).is_some_and(|n| n.dot(frame.up) * facing > 0.5)
                && face.surface.control_points[0][0].point().is_ok_and(|p| (p.dot(frame.up) - from).abs() <= self.band)
        });
        let source = match (sources.next(), sources.next()) {
            (Some(face), None) => face.id,
            _ => 0,
        };
        self.face(surface, loops, source);
        Ok(())
    }

    fn build(mut self, sweeps: &[Sweep]) -> Result<OffsetShellResultRecord, String> {
        let mut levels: Vec<f64> = sweeps.iter().flat_map(|s| [s.low, s.high]).collect();
        levels.sort_by(f64::total_cmp);
        levels.dedup_by(|a, b| *a - *b <= self.band);
        let mut lows: Vec<Option<Ring>> = sweeps.iter().map(|_| None).collect();
        let mut highs = lows.clone();
        for z in levels {
            let ending = (0..sweeps.len()).filter(|&k| (sweeps[k].high - z).abs() <= self.band).collect::<Vec<_>>();
            let mut starting = (0..sweeps.len()).filter(|&k| (sweeps[k].low - z).abs() <= self.band).collect::<Vec<_>>();
            let mut open = Vec::new();
            for k in ending {
                let ring = self.ring(&sweeps[k], true)?;
                let growth = |k: usize| sweeps[k].zone.growth(z, self.d);
                // The outline that carries on from this one shares its edges.
                let mate = starting.iter().enumerate().find_map(|(slot, &m)| {
                    offset_between(sweeps[k].outline(true), growth(k), sweeps[m].outline(false), growth(m), self.band).map(|map| (slot, map))
                });
                match mate {
                    Some((slot, map)) => {
                        let shared = map.into_iter().map(|item| item.and_then(|k| ring[k])).collect();
                        lows[starting.swap_remove(slot)] = Some(shared);
                    }
                    None => open.push((&sweeps[k], ring.clone(), true)),
                }
                highs[k] = Some(ring);
            }
            for k in starting {
                let ring = self.ring(&sweeps[k], false)?;
                open.push((&sweeps[k], ring.clone(), false));
                lows[k] = Some(ring);
            }
            self.caps(z, open)?;
        }
        for (k, sweep) in sweeps.iter().enumerate() {
            let (Some(low), Some(high)) = (lows[k].take(), highs[k].take()) else { return Err("a sweep with an open end".into()) };
            self.sweep_faces(sweep, &low, &high)?;
        }
        self.finish()
    }

    fn finish(mut self) -> Result<OffsetShellResultRecord, String> {
        // One shell, every edge used once each way.
        let mut home: Vec<usize> = (0..self.faces.len()).collect();
        fn root(home: &mut [usize], mut k: usize) -> usize {
            while home[k] != k {
                home[k] = home[home[k]];
                k = home[k];
            }
            k
        }
        let mut uses: HashMap<u64, Vec<(usize, bool)>> = HashMap::default();
        for (index, face) in self.faces.iter().enumerate() {
            for coedge in face.loops.iter().flat_map(|l| &l.coedges) {
                uses.entry(coedge.edge_id).or_default().push((index, coedge.forward));
            }
        }
        for edge in self.edges.iter().filter(|e| !e.degenerate) {
            match uses.get(&edge.id).map(Vec::as_slice) {
                Some(&[(a, f), (b, g)]) if f != g => {
                    let (a, b) = (root(&mut home, a), root(&mut home, b));
                    home[a] = b;
                }
                _ => return Err("an edge not used once each way".into()),
            }
        }
        let first = root(&mut home, 0);
        if (0..self.faces.len()).any(|k| root(&mut home, k) != first) {
            return Err("more than one shell".into());
        }
        let edges = self.edges.iter().filter(|e| !e.degenerate).count();
        let holes = self.faces.iter().map(|f| f.loops.len() - 1).sum::<usize>();
        let euler = self.vertices.len() as i64 - edges as i64 + self.faces.len() as i64 - holes as i64;
        if euler > 2 || euler % 2 != 0 {
            return Err(format!("the shell's Euler characteristic is {euler}"));
        }
        let (shell, id) = (self.id(), self.id());
        let face_images = self.images.iter().map(|&source_face_id| OffsetShellFaceImageRecord { role: OffsetFaceRole::Offset, source_face_id }).collect();
        let solid = BrepSolid {
            mass_properties_cache: Default::default(),
            cells: Default::default(),
            id,
            vertices: self.vertices,
            edges: self.edges,
            shells: vec![ShellRecord { id: shell, faces: self.faces }],
            genus: ((2 - euler) / 2) as _,
            kind: crate::BodyKind::Solid,
        };
        Ok(OffsetShellResultRecord { solid, face_images })
    }
}

fn winding(points: &[Plan], p: Plan) -> f64 {
    (0..points.len())
        .map(|k| {
            let (a, b) = (minus(points[k], p), minus(points[(k + 1) % points.len()], p));
            cross(a, b).atan2(dot(a, b))
        })
        .sum()
}

/// The stretch of a single polynomial piece between two of its parameters, on
/// its own unit domain: de Casteljau from each end, exact in its form.
fn stretch(curve: &NurbsCurve, from: f64, to: f64) -> Result<NurbsCurve, String> {
    if from == 0.0 && to == 1.0 {
        return Ok(curve.clone());
    }
    let mix = |a: Vec4, b: Vec4, t: f64| {
        let m = |a: f64, b: f64| a + (b - a) * t;
        Vec4 { x: m(a.x, b.x), y: m(a.y, b.y), z: m(a.z, b.z), w: m(a.w, b.w) }
    };
    // The controls of the part up to `t`, or of the part from it.
    let cut = |controls: &[Vec4], t: f64, keep_low: bool| {
        let mut row = controls.to_vec();
        let mut kept = Vec::with_capacity(row.len());
        while !row.is_empty() {
            kept.push(row[if keep_low { 0 } else { row.len() - 1 }]);
            row = row.windows(2).map(|w| mix(w[0], w[1], t)).collect();
        }
        if !keep_low {
            kept.reverse();
        }
        kept
    };
    let mut controls = curve.control_points.clone();
    if to < 1.0 {
        controls = cut(&controls, to, true);
    }
    if from > 0.0 {
        controls = cut(&controls, from / to, false);
    }
    NurbsCurve::new(curve.degree, curve.knots.clone(), controls)
}

/// A riser in the chart of a segment's sweep: `v` is the profile's own
/// parameter t and `u` an affine function of the growth, so with the profile's
/// weight W the point (u·W, t·W, W) is a cubic in t, written here exactly.
fn riser_trace(profile: &[[f64; 3]], u: impl Fn(f64) -> f64) -> Result<NurbsCurve, String> {
    let ends = |k: usize| u(profile[k][0]);
    let &[_, [s, _, w], _] = profile else {
        return make_line(Vec3::new(ends(0), 0.0, 0.0), Vec3::new(ends(1), 1.0, 0.0));
    };
    let (a, m, b) = (ends(0), u(s), ends(2));
    if (a - b).abs() <= 1e-14 && (a - m).abs() <= 1e-14 {
        return make_line(Vec3::new(a, 0.0, 0.0), Vec3::new(a, 1.0, 0.0));
    }
    // Raised from degree two: (c0, (c0 + 2c1)/3, (2c1 + c2)/3, c2), and
    // t·W: (0, W0/3, 2·W1/3, W2).
    let raise = |c0: f64, c1: f64, c2: f64| [c0, (c0 + 2.0 * c1) / 3.0, (2.0 * c1 + c2) / 3.0, c2];
    let (x, y, weight) = (raise(a, m * w, b), [0.0, 1.0 / 3.0, 2.0 * w / 3.0, 1.0], raise(1.0, w, 1.0));
    let controls = (0..4).map(|k| Vec4 { x: x[k], y: y[k], z: 0.0, w: weight[k] }).collect();
    NurbsCurve::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], controls)
}

