//! Whether a point lies in a body, by rays; or no answer.
//!
//! Only balls and planes are read. The side of a crossing is told in space, by how the face's ring goes round a line through it, so that no
//! chart and no pole of one takes part. This is a sampled reading with margins, no proof: that the stored surface lies on its ball or plane
//! and does not fold is read at places in each of its spans, and that a trim follows its edge at stations along it. The margin a ray keeps
//! off every edge and every start, three resolutions, is far above what such a reading may miss by.
use super::winding::{passes, place, reversed, spans, turns, Span};
use crate::topology::{adaptive_coedge_error, BrepSolid, CoedgeRecord, EdgeRecord, FaceRecord, ShellRecord};
use brep_geometry::projection::project_point_to_surface;
use crate::{AnalyticSurface, BodyKind, NurbsSurface, Vec3};
use std::cell::OnceCell;
use std::collections::{BTreeMap, HashMap};

/// Why there is no answer, counted.
pub type Why = BTreeMap<&'static str, usize>;

/// Fixed up front and all asked, whatever the first ones say; three have to answer, and all that do have to agree.
const RAYS: [[f64; 3]; 6] = [
    [0.577215, 0.618034, 0.532088],
    [-0.707107, 0.267949, 0.654321],
    [0.316228, -0.741657, 0.585786],
    [-0.414214, -0.552786, -0.723607],
    [0.9482, 0.11893, -0.29456],
    [-0.13947, 0.90271, -0.40718],
];
const AGREE: usize = 3;
/// The least slope at which a ray may pass through a surface.
const SLOPE: f64 = 1e-2;

#[derive(Clone, Copy)]
enum Shape {
    Ball { centre: Vec3, radius: f64 },
    Plane { at: Vec3, normal: Vec3 },
}

/// A face that is read: its rings in space. `outward`: the shape's own normal, away from the centre of a ball, leads out of the body.
struct Read {
    shape: Shape,
    outward: bool,
    rings: Vec<Vec<Span>>,
}

struct Side<'a> {
    face: &'a FaceRecord,
    /// It holds the face and its edges.
    held: [Vec3; 2],
    /// Looked at when a ray or a question first comes near; `None` within: another kind, or not to be read.
    read: OnceCell<Option<Read>>,
}

/// A body all of whose shells close.
pub(super) struct Body<'a> {
    faces: Vec<Side<'a>>,
    edges: Edges<'a>,
    /// It holds all of the faces.
    held: [Vec3; 2],
    resolution: f64,
    /// What a ray and a line keep off everything they are said to miss.
    clear: f64,
}

type Edges<'a> = HashMap<u64, (&'a EdgeRecord, Vec<Span>)>;

impl<'a> Body<'a> {
    /// `resolution` is that of both operands. `Err` says why the body is not judged.
    pub(super) fn of(solid: &'a BrepSolid, resolution: f64) -> Result<Self, &'static str> {
        if solid.kind != BodyKind::Solid || !solid.cells.is_empty() || !(resolution > 0.0 && resolution.is_finite()) {
            return Err("no plain solid");
        }
        let mut edges = Edges::new();
        for edge in &solid.edges {
            if edges.insert(edge.id, (edge, spans(edge).ok_or("an edge cannot be read")?)).is_some() {
                return Err("two edges of one id");
            }
        }
        let vertices: HashMap<u64, Vec3> = solid.vertices.iter().map(|vertex| (vertex.id, vertex.point)).collect();
        if !solid.shells.iter().all(|shell| closes(shell, &edges, &vertices, resolution)) {
            return Err("a shell does not close");
        }
        let faces = solid.shells.iter().flat_map(|shell| &shell.faces);
        let faces = faces.map(|face| Some(Side { face, held: holds(face, &edges)?, read: OnceCell::new() })).collect::<Option<Vec<_>>>().ok_or("a face has no bound")?;
        let held = hull(faces.iter().flat_map(|side| side.held)).ok_or("a face has no bound")?;
        Ok(Self { faces, edges, held, resolution, clear: 3.0 * resolution })
    }

    fn read<'b>(&self, side: &'b Side<'a>) -> Option<&'b Read> {
        side.read.get_or_init(|| read(side.face, &self.edges, self.resolution)).as_ref()
    }

    pub(super) fn held(&self) -> [Vec3; 2] {
        self.held
    }

    pub(super) fn edge(&self, id: u64) -> &'a EdgeRecord {
        self.edges[&id].0
    }

    /// Whether anything of the box may be in this body; of a point, whether it may.
    pub(super) fn near(&self, [low, high]: [Vec3; 2]) -> bool {
        let meets = |low: f64, high: f64, from: f64, to: f64| low - self.clear <= to && high + self.clear >= from;
        let own = self.held;
        meets(own[0].x, own[1].x, low.x, high.x) && meets(own[0].y, own[1].y, low.y, high.y) && meets(own[0].z, own[1].z, low.z, high.z)
    }

    /// Whether the trim follows its edge; one that does not may leave it anywhere.
    pub(super) fn follows(&self, face: &FaceRecord, coedge: &CoedgeRecord) -> bool {
        follows(face, coedge, self.edge(coedge.edge_id), self.resolution)
    }


    /// Whether `at` lies in the body.
    pub(super) fn side(&self, at: Vec3, why: &mut Why) -> Option<bool> {
        if !self.near([at, at]) {
            return at.length().is_finite().then_some(false);
        }
        let mut said = Vec::new();
        for [x, y, z] in RAYS {
            match self.starts_in(at, Vec3::new(x, y, z).normalized().ok()?) {
                Ok(inside) => said.push(inside),
                Err(reason) => *why.entry(reason).or_default() += 1,
            }
        }
        (said.len() >= AGREE && said.iter().all(|one| *one == said[0])).then(|| said[0])
    }

    /// Whether the ray starts in the body: it leaves it once more than it enters, by turns, and leaves it last.
    fn starts_in(&self, from: Vec3, along: Vec3) -> Result<bool, &'static str> {
        let mut crossings: Vec<(f64, f64, bool)> = Vec::new();
        // A ray that misses the box of a face misses its edges as well.
        for side in self.faces.iter().filter(|side| !misses(side.held, from, along, self.clear)) {
            let Some(Read { shape, outward, rings }) = self.read(side) else { return Err("through a face of another kind") };
            if !rings.iter().flatten().all(|span| passes(span, from, along, self.clear)) {
                return Err("near an edge");
            }
            for (far, width) in self.meets(shape, rings, from, along)? {
                if let Some(leaves) = self.leaves(shape, *outward, rings, from.add(along.scale(far)), along)? {
                    crossings.push((far, width, leaves));
                }
            }
        }
        crossings.sort_by(|one, two| one.0.total_cmp(&two.0));
        // Each somewhere within its width: two that may be in either order say nothing.
        if crossings.windows(2).any(|two| !(two[1].0 - two[0].0 > two[0].1 + two[1].1) || two[0].2 == two[1].2) || crossings.last().is_some_and(|last| !last.2) {
            return Err("crossings that do not alternate");
        }
        Ok(crossings.first().is_some_and(|first| first.2))
    }

    /// How far along the ray meets the shape, and within what of that.
    fn meets(&self, shape: &Shape, rings: &[Vec<Span>], from: Vec3, along: Vec3) -> Result<Vec<(f64, f64)>, &'static str> {
        match *shape {
            Shape::Plane { at, normal } => {
                let (height, slope) = (from.sub(at).dot(normal), along.dot(normal));
                if !(slope.abs() > SLOPE) {
                    return if height.abs() > self.clear && height * slope >= 0.0 { Ok(Vec::new()) } else { Err("along a plane") };
                }
                let (far, width) = (-height / slope, self.clear / slope.abs());
                if far > width {
                    return Ok(vec![(far, width)]);
                }
                // Beside the plane's face the ray may start on the plane itself: no ring near, and none round it.
                let beside = || rings.iter().map(|ring| turns(ring, from, normal, 3.0 * width)).sum::<Option<i64>>() == Some(0);
                if far < -width || beside() { Ok(Vec::new()) } else { Err("on a plane's face") }
            }
            Shape::Ball { centre, radius } => {
                let start = from.sub(centre);
                let middle = -start.dot(along);
                let nearest = start.add(along.scale(middle)).length();
                if nearest > radius + self.clear || (start.length() > radius + self.clear && middle <= 0.0) {
                    return Ok(Vec::new());
                }
                let half = ((radius - nearest) * (radius + nearest)).max(0.0).sqrt();
                let width = self.clear * radius / half;
                if !(half > SLOPE * radius && (start.length() - radius).abs() > self.clear && width < half) {
                    return Err("grazing a ball, or on it");
                }
                Ok([middle - half, middle + half].into_iter().filter(|far| *far > 0.0).map(|far| (far, width)).collect())
            }
        }
    }

    /// Whether the ray leaves the body at `at`, a place on the shape; `None` if the face is not there.
    fn leaves(&self, shape: &Shape, outward: bool, rings: &[Vec<Span>], at: Vec3, along: Vec3) -> Result<Option<bool>, &'static str> {
        let own = match *shape {
            Shape::Plane { normal, .. } => normal,
            Shape::Ball { centre, .. } => at.sub(centre),
        };
        let out = if outward { own } else { own.scale(-1.0) };
        let leaves = Some(along.dot(out) > 0.0);
        let Shape::Ball { centre, radius } = *shape else {
            // About the way out the rings go once round what is in the face, and not at all round what is not.
            let round = rings.iter().map(|ring| turns(ring, at, out, self.clear)).sum::<Option<i64>>().ok_or("too near a ring")?;
            return match round { 0 => Ok(None), 1 => Ok(leaves), _ => Err("rings that bound no face") };
        };
        // The line to another point of the ball: a ring that goes round it parts the two, and has the face to its left, seen from outside.
        for other in others(centre, radius, at, &rings[0]).into_iter().filter(|other| at.sub(*other).length() > 0.1 * radius) {
            match turns(&rings[0], at, at.sub(other), self.clear).map(|round| if outward { round } else { -round }) {
                Some(1) => return Ok(leaves),
                Some(-1) => return Ok(None),
                None | Some(0) => {}
                Some(_) => return Err("rings that bound no face"),
            }
        }
        Err("a ball's side is not told")
    }

    /// A place of the stored `face`, off its rings by the margin; `None` too where the face does not come near `other`.
    pub(super) fn on_face(&self, face: &FaceRecord, other: &Body, why: &mut Why) -> Option<Vec3> {
        // Only what comes near is of use to who asks.
        let side = self.faces.iter().find(|side| side.face.id == face.id && other.near(side.held))?;
        let Read { shape, outward, rings } = self.read(side)?;
        let ends: Vec<Vec3> = rings.iter().flatten().map(|span| place(&span[0])).collect();
        let middle = ends.iter().fold(Vec3::default(), |sum, at| sum.add(*at)).scale(1.0 / ends.len() as f64);
        let onto = |to: Vec3| match *shape {
            Shape::Plane { at, normal } => Some(to.sub(normal.scale(to.sub(at).dot(normal)))),
            Shape::Ball { centre, radius } => Some(centre.add(to.sub(centre).normalized().ok()?.scale(radius))),
        };
        let mut places: Vec<Vec3> = [0.0, 0.5, 0.9].iter().flat_map(|step| ends.iter().map(move |end| middle.add(end.sub(middle).scale(*step)))).collect();
        if let Shape::Ball { centre, .. } = shape {
            places.extend([Vec3::X, Vec3::Y, Vec3::Z].iter().flat_map(|line| [centre.add(*line), centre.sub(*line)]));
        }
        let ideal = places.into_iter().filter_map(onto).find(|at| {
            let across = match *shape { Shape::Plane { normal, .. } => normal, Shape::Ball { centre, .. } => at.sub(centre) };
            matches!(self.leaves(shape, *outward, rings, *at, across), Ok(Some(_)))
        })?;
        // The shape's point only says where to look: the one asked is the surface's own, and it may lie a third of the margin away.
        let found = project_point_to_surface(&face.surface, ideal).and_then(|found| face.surface.evaluate(found.u, found.v));
        let lifted = found.ok().filter(|at| at.sub(ideal).length() <= self.clear / 3.0);
        if lifted.is_none() {
            *why.entry("a face's point is not on its surface").or_default() += 1;
        }
        lifted
    }
}

/// Every edge of the shell used once each way within it, and every ring going from vertex to vertex. Only an edge collapsed at its own one
/// vertex, a pole, is left out of the count.
fn closes(shell: &ShellRecord, edges: &Edges, vertices: &HashMap<u64, Vec3>, join: f64) -> bool {
    let mut uses: HashMap<u64, [usize; 2]> = HashMap::new();
    for ring in shell.faces.iter().flat_map(|face| &face.loops) {
        let mut ends = Vec::new();
        for coedge in &ring.coedges {
            uses.entry(coedge.edge_id).or_default()[usize::from(coedge.forward)] += 1;
            let Some((edge, spans)) = edges.get(&coedge.edge_id) else { return false };
            let own = [(edge.start_vertex_id, &spans[0][0]), (edge.end_vertex_id, &spans[spans.len() - 1][spans[spans.len() - 1].len() - 1])];
            if !own.iter().all(|(id, end)| vertices.get(id).is_some_and(|at| at.sub(place(end)).length() <= join)) {
                return false;
            }
            ends.push(if coedge.forward { [own[0].0, own[1].0] } else { [own[1].0, own[0].0] });
        }
        if ends.is_empty() || (0..ends.len()).any(|index| ends[index][1] != ends[(index + 1) % ends.len()][0]) {
            return false;
        }
    }
    let collapsed = |id: &u64| {
        let (edge, spans) = &edges[id];
        let at = vertices[&edge.start_vertex_id];
        edge.degenerate && edge.start_vertex_id == edge.end_vertex_id && spans.iter().flatten().all(|pole| place(pole).sub(at).length() <= join)
    };
    !uses.is_empty() && uses.iter().all(|(id, uses)| *uses == [1, 1] || collapsed(id))
}

fn follows(face: &FaceRecord, coedge: &CoedgeRecord, edge: &EdgeRecord, join: f64) -> bool {
    adaptive_coedge_error(&face.surface, &coedge.pcurve, &edge.curve, edge, coedge.forward, join).is_ok_and(|off| off <= join)
}

fn read(face: &FaceRecord, edges: &Edges, join: f64) -> Option<Read> {
    let (shape, outward) = shape(&face.surface, SLOPE * join)?;
    // A ball's one ring says which of its two sides is the face; two do not say it of either.
    let told = face.loops.len() == 1 || (!face.loops.is_empty() && matches!(shape, Shape::Plane { .. }));
    if !told || !face.loops.iter().flat_map(|ring| &ring.coedges).all(|coedge| follows(face, coedge, edges[&coedge.edge_id].0, join)) {
        return None;
    }
    let way = |coedge: &CoedgeRecord| {
        let spans = edges[&coedge.edge_id].1.clone();
        if coedge.forward { spans } else { reversed(spans) }
    };
    let rings = face.loops.iter().map(|ring| ring.coedges.iter().flat_map(way).collect()).collect();
    Some(Read { shape, outward: outward == face.same_sense, rings })
}

/// The hull of a face's poles and its edges, wider by what its trims may reach beyond the chart.
fn holds(face: &FaceRecord, edges: &Edges) -> Option<[Vec3; 2]> {
    let coedges = face.loops.iter().flat_map(|ring| &ring.coedges);
    let mut places: Vec<Vec3> = coedges.flat_map(|coedge| &edges[&coedge.edge_id].1).flatten().map(place).collect();
    for pole in face.surface.control_points.iter().flatten() {
        places.push((pole.w > 0.0).then(|| place(pole))?);
    }
    let [low, high] = hull(places)?;
    let pad = reach(face)? * high.sub(low).length();
    let wide = Vec3::new(pad, pad, pad);
    pad.is_finite().then(|| [low.sub(wide), high.add(wide)])
}

fn hull(places: impl IntoIterator<Item = Vec3>) -> Option<[Vec3; 2]> {
    let mut places = places.into_iter();
    let first = places.next()?;
    places.chain([first]).try_fold([first; 2], |[low, high], at| {
        let pick = |of: fn(f64, f64) -> f64, end: Vec3| Vec3::new(of(end.x, at.x), of(end.y, at.y), of(end.z, at.z));
        at.length().is_finite().then(|| [pick(f64::min, low), pick(f64::max, high)])
    })
}

/// How far the trims of a face may reach beyond the hull of its poles, in diagonals of it. Beyond an open side of its chart a surface goes on
/// straight, by its slope there; that is at most degree / first knot span, times what the weights differ by, times a diagonal. Round a closed
/// one it stays in the chart.
fn reach(face: &FaceRecord) -> Option<f64> {
    let surface = &face.surface;
    let (closed_u, closed_v) = surface.closed_directions().ok()?;
    let poles = || face.loops.iter().flat_map(|ring| &ring.coedges).flat_map(|coedge| &coedge.pcurve.control_points);
    if !poles().all(|pole| pole.w > 0.0 && place(pole).length().is_finite()) {
        return None;
    }
    let weights = || surface.control_points.iter().flatten().map(|pole| pole.w);
    let ratio = weights().fold(0.0, f64::max) / weights().fold(f64::INFINITY, f64::min);
    let over = |knots: &[f64], degree: usize, closed: bool, at: &dyn Fn(Vec3) -> f64| -> Option<f64> {
        if closed {
            return Some(0.0);
        }
        let (first, last) = (*knots.first()?, *knots.last()?);
        // The chart ends where its first and last whole spans do: those have to be the outermost knots, to the last digit.
        if !(knots[..=degree].iter().all(|knot| *knot == first) && knots[knots.len() - degree - 1..].iter().all(|knot| *knot == last)) {
            return None;
        }
        // The hull of the trims' poles holds the trims.
        let out = poles().map(|pole| at(place(pole))).fold(0.0, |out: f64, at| out.max(first - at).max(at - last));
        if out == 0.0 {
            return Some(0.0);
        }
        let span = (knots[degree + 1] - first).min(last - knots[knots.len() - degree - 2]);
        (span > 0.0).then(|| ratio * degree as f64 * out / span)
    };
    let u = over(&surface.knots_u, surface.degree_u, closed_u, &|at| at.x)?;
    let v = over(&surface.knots_v, surface.degree_v, closed_v, &|at| at.y)?;
    // Beyond a corner the mixed slope as well.
    Some(u + v + 5.0 * u * v)
}

/// The ball or plane a surface lies on, within `band`, and whether its own normal is the shape's. `None` for every other kind, and where the
/// normal turns over or vanishes at one of the places asked, as it does where a surface folds back on itself.
fn shape(surface: &NurbsSurface, band: f64) -> Option<(Shape, bool)> {
    let shape = match surface.analytic()? {
        AnalyticSurface::Sphere { frame, radius } => Shape::Ball { centre: frame.origin, radius: *radius },
        AnalyticSurface::Plane { origin, u_dir, v_dir, .. } => Shape::Plane { at: *origin, normal: u_dir.cross(*v_dir).normalized().ok()? },
        _ => return None,
    };
    let places = |knots: &[f64]| -> Vec<f64> {
        knots.windows(2).filter(|ends| ends[1] > ends[0]).flat_map(|ends| [0.02, 0.2, 0.4, 0.6, 0.8, 0.98].map(|share| ends[0] + (ends[1] - ends[0]) * share)).collect()
    };
    let mut ways = Vec::new();
    for u in places(&surface.knots_u) {
        for v in places(&surface.knots_v) {
            let at = surface.derivatives(u, v, 1).ok()?;
            let across = at[1][0].cross(at[0][1]);
            let (off, normal) = match shape {
                Shape::Plane { at: origin, normal } => (at[0][0].sub(origin).dot(normal), normal),
                Shape::Ball { centre, radius } => (at[0][0].sub(centre).length() - radius, at[0][0].sub(centre).scale(1.0 / radius)),
            };
            let way = across.dot(normal) / across.length();
            if !(off.abs() <= band && way.abs() > 0.99) {
                return None;
            }
            ways.push(way > 0.0);
        }
    }
    ways.iter().all(|way| *way == ways[0]).then(|| (shape, ways[0]))
}

/// Other points of the ball to set a point against: the one opposite, and some to either side of the ring.
fn others(centre: Vec3, radius: f64, at: Vec3, ring: &[Span]) -> Vec<Vec3> {
    let mut others = vec![centre.add(centre.sub(at))];
    for (step, share) in [(0.05, 1), (0.05, 3), (0.05, 5), (0.2, 1), (0.2, 3), (0.2, 5)] {
        let span = &ring[share * ring.len() / 7];
        let (first, last) = (place(&span[0]), place(&span[span.len() - 1]));
        let (Ok(out), Ok(way)) = (first.sub(centre).normalized(), last.sub(first).normalized()) else { continue };
        let aside = out.cross(way).scale(step);
        others.extend([out.add(aside), out.sub(aside)].into_iter().filter_map(|to| Some(centre.add(to.normalized().ok()?.scale(radius)))));
    }
    others
}

/// Whether the ray keeps out of the box by `clear`.
fn misses([low, high]: [Vec3; 2], from: Vec3, along: Vec3, clear: f64) -> bool {
    let (mut first, mut last) = (0.0f64, f64::INFINITY);
    for [low, high, from, along] in [[low.x, high.x, from.x, along.x], [low.y, high.y, from.y, along.y], [low.z, high.z, from.z, along.z]] {
        // No ray of these goes along an axis.
        let (one, two) = ((low - clear - from) / along, (high + clear - from) / along);
        (first, last) = (first.max(one.min(two)), last.min(one.max(two)));
    }
    first > last
}
