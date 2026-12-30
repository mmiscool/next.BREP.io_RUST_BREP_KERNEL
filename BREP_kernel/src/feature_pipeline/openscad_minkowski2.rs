//! `minkowski()` of flat shapes whose outlines are lines and circular arcs,
//! exactly.
//!
//! The sum of unions is the union of the sums, so each region is summed with
//! each other. Regions `A` and `B` (each in one piece) with outlines `O` and
//! `P` and holes `H`, `K` sum to `O` with `P`, both filled, less every place
//! where the one lies wholly in a hole of the other: `H` shrunk by `P` and
//! `K` shrunk by `O`. So with
//!
//! - a circle, the sum is a round offset, moved by the circle's centre;
//! - both outlines convex, their edges follow one another by direction, and
//!   arcs that face the same way add their radii ([`convex_sum`]);
//! - any other outlines, they are cut into convex pieces, the pieces summed and
//!   the sums joined; beside an arc that bends inward, the hollow triangle
//!   between it and its end tangents is summed by sweeping the arc along the
//!   other's sides ([`swept_arc`]).

use super::*;

type P = [f64; 2];

const COMPUTED: &str = "a minkowski() is computed at import";

/// The most sums of pieces one `minkowski()` of two regions is joined from.
const MOST_SUMS: usize = 200;

/// Directions nearer than this are one.
const SAME_WAY: f64 = 1e-10;

/// A region in one piece: its outline and its holes.
#[derive(Clone)]
struct Region {
    outline: Loop2,
    holes: Vec<Loop2>,
}

/// What an outline is cut into.
enum Part {
    /// A convex loop, counter-clockwise.
    Convex(Vec<Travel>),
    /// Between an arc that bends inward (counter-clockwise about its centre
    /// from `a` to `b`) and the tangents at its ends, which meet at `t`.
    Hollow { center: P, radius: f64, a: P, b: P, t: P },
}

fn add(a: P, b: P) -> P {
    [a[0] + b[0], a[1] + b[1]]
}
fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1]]
}
fn cross(a: P, b: P) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn lone(curve: Curve2) -> Shape2 {
    Shape2::Loop(Loop2 { curve, symbolic: None })
}
fn joined(mut shapes: Vec<Shape2>) -> Option<Shape2> {
    if shapes.len() < 2 { shapes.pop() } else { Some(Shape2::Union(shapes)) }
}

impl Mapper<'_> {
    pub(super) fn minkowski2(&mut self, node: &CsgNode, at: &Affine2) -> Result<Option<Shape2>, OpenScadImportRefusal> {
        if node.children.len() == 1 {
            return self.shapes2_union(node, at);
        }
        let baked = self.bake_children2(node, &AFFINE2_IDENTITY, COMPUTED)?;
        let mut shapes = Vec::new();
        for (k, child) in node.children.iter().enumerate() {
            match self.shape2(child, &AFFINE2_IDENTITY)? {
                Some(shape) => shapes.push(shape.numeric()),
                // As OpenSCAD has it: nothing first makes nothing, nothing
                // later is left out.
                None if k == 0 => return Ok(None),
                None => {}
            }
        }
        if shapes.len() < 2 {
            return Ok(None);
        }
        let refuse = |m: &Self, why: String| m.refuse("openscad_minkowski", node, format!("minkowski(): {why}"));
        // Circles add up to one, and convex outlines to one, without a join;
        // the rest is summed in turn, then grown by those.
        let (mut centre, mut radius) = ([0.0; 2], 0.0);
        let mut convex: Option<Vec<Travel>> = None;
        let mut rest: Option<Shape2> = None;
        for shape in shapes {
            if let Shape2::Loop(Loop2 { curve: Curve2::Circle { center, radius: r }, .. }) = shape {
                centre = add(centre, center);
                radius += r;
                continue;
            }
            if let Shape2::Loop(l) = &shape {
                let travels = travels_of(l).map_err(|why| refuse(self, why))?;
                if is_convex(&travels) {
                    convex = Some(match convex {
                        Some(so_far) => travels_of(&looped(convex_sum(&so_far, &travels))).map_err(|why| refuse(self, why))?,
                        None => travels,
                    });
                    continue;
                }
            }
            rest = Some(match rest {
                Some(so_far) => self.sum2(node, &baked, &so_far, &shape)?,
                None => shape,
            });
        }
        let mut sum = match (rest, convex.map(|c| Shape2::Loop(looped(c.iter().map(Travel::segment).collect())))) {
            (Some(rest), Some(convex)) => Some(self.sum2(node, &baked, &rest, &convex)?),
            (rest, convex) => rest.or(convex),
        };
        if radius > 0.0 {
            sum = match sum {
                Some(shape) => self.grown(node, &baked, shape, radius)?,
                None => Some(lone(Curve2::Circle { center: [0.0; 2], radius })),
            };
        }
        let Some(sum) = sum else { return Ok(None) };
        let placed = compose2(at, &[[1.0, 0.0, centre[0]], [0.0, 1.0, centre[1]]]);
        moved(&sum, &placed).map(Some).map_err(|why| refuse(self, why))
    }

    /// `shape` grown all round by `distance` (shrunk when negative).
    fn grown(&mut self, node: &CsgNode, baked: &BTreeMap<String, &'static str>, shape: Shape2, distance: f64) -> Result<Option<Shape2>, OpenScadImportRefusal> {
        self.offset_shape(node, &AFFINE2_IDENTITY, baked, shape, distance, OffsetCorners::Round)
            .map_err(|r| self.refuse("openscad_minkowski", node, format!("minkowski(): {}", r.message)))
    }

    /// The regions `shape` fills; each is worked out apart when its outlines meet.
    fn regions2(&self, node: &CsgNode, baked: &BTreeMap<String, &'static str>, shape: &Shape2) -> Result<Vec<Region>, String> {
        let loops = match shape.single_sketch() {
            Some(loops) => loops,
            None => self
                .flat_regions(node, baked, shape)?
                .iter()
                .flatten()
                .map(|d| drawing_curve(d, &AFFINE2_IDENTITY).map(|curve| Loop2 { curve, symbolic: None }))
                .collect::<Result<_, _>>()?,
        };
        let holds = |i: usize, j: usize| i != j && loops[i].contains(loops[j].sample());
        let depth: Vec<usize> = (0..loops.len()).map(|j| (0..loops.len()).filter(|&i| holds(i, j)).count()).collect();
        Ok((0..loops.len())
            .filter(|&i| depth[i] % 2 == 0)
            .map(|i| Region {
                outline: loops[i].clone(),
                holes: (0..loops.len()).filter(|&j| depth[j] == depth[i] + 1 && holds(i, j)).map(|j| loops[j].clone()).collect(),
            })
            .collect())
    }

    fn sum2(&mut self, node: &CsgNode, baked: &BTreeMap<String, &'static str>, a: &Shape2, b: &Shape2) -> Result<Shape2, OpenScadImportRefusal> {
        let refuse = |m: &Self, why: String| m.refuse("openscad_minkowski", node, format!("minkowski(): {why}"));
        let first = self.regions2(node, baked, a).map_err(|why| refuse(self, why))?;
        let second = self.regions2(node, baked, b).map_err(|why| refuse(self, why))?;
        let mut sums = Vec::new();
        for a in &first {
            for b in &second {
                sums.push(self.region_sum(node, baked, a, b)?);
            }
        }
        joined(sums).ok_or_else(|| refuse(self, "one of its shapes has no area".into()))
    }

    fn region_sum(&mut self, node: &CsgNode, baked: &BTreeMap<String, &'static str>, a: &Region, b: &Region) -> Result<Shape2, OpenScadImportRefusal> {
        let refuse = |m: &Self, why: String| m.refuse("openscad_minkowski", node, format!("minkowski(): {why}"));
        // The holes left, and those of either that are summed as part of it.
        let mut left = Vec::new();
        let mut kept: [Vec<Loop2>; 2] = [Vec::new(), Vec::new()];
        for (k, (region, other)) in [(a, b), (b, a)].into_iter().enumerate() {
            for hole in &region.holes {
                if let Curve2::Circle { center, radius } = other.outline.curve {
                    let shrunk = self.grown(node, baked, Shape2::Loop(hole.clone()), -radius)?;
                    if let Some(shrunk) = shrunk {
                        left.push(moved(&shrunk, &[[1.0, 0.0, center[0]], [0.0, 1.0, center[1]]]).map_err(|why| refuse(self, why))?);
                    }
                    continue;
                }
                match shrunk_hole(hole, &other.outline).map_err(|why| refuse(self, why))? {
                    Some(shrunk) => left.extend(shrunk),
                    None => kept[k].push(hole.clone()),
                }
            }
        }
        if kept.iter().all(|k| !k.is_empty()) {
            return Err(refuse(self, "two shapes with holes of these forms are not built yet".into()));
        }
        let circled = [(a, b), (b, a)].into_iter().find_map(|(x, y)| match y.outline.curve {
            Curve2::Circle { center, radius } => Some((x, center, radius)),
            _ => None,
        });
        let whole = if let (Some((x, center, radius)), true) = (circled, kept.iter().all(Vec::is_empty)) {
            let grown = self.grown(node, baked, Shape2::Loop(x.outline.clone()), radius)?;
            let grown = grown.ok_or_else(|| refuse(self, "one of its shapes has no area".into()))?;
            moved(&grown, &[[1.0, 0.0, center[0]], [0.0, 1.0, center[1]]])
        } else {
            filled_sum(&a.outline, &kept[0], &b.outline, &kept[1])
        }
        .map_err(|why| refuse(self, why))?;
        left.insert(0, whole);
        Ok(if left.len() == 1 { left.remove(0) } else { Shape2::Difference(left) })
    }
}

/// `shape` moved by `at`.
fn moved(shape: &Shape2, at: &Affine2) -> Result<Shape2, String> {
    let of = |l: &Loop2| -> Result<Loop2, String> {
        let drawn = match &l.curve {
            Curve2::Polygon(ring) => return Ok(Loop2 { curve: Curve2::Polygon(ring.iter().map(|&p| apply2(at, p)).collect()), symbolic: None }),
            Curve2::Circle { center, radius } => DrawingLoop::Circle { center: *center, radius: *radius },
            Curve2::Ellipse { center, u, v } => DrawingLoop::Ellipse { center: *center, u: *u, v: *v },
            Curve2::Path(segments) => DrawingLoop::Path(segments.clone()),
        };
        Ok(Loop2 { curve: drawing_curve(&drawn, at)?, symbolic: None })
    };
    let all = |parts: &[Shape2]| parts.iter().map(|p| moved(p, at)).collect::<Result<Vec<_>, _>>();
    Ok(match shape {
        Shape2::Loop(l) => Shape2::Loop(of(l)?),
        Shape2::EvenOdd(loops) => Shape2::EvenOdd(loops.iter().map(of).collect::<Result<_, _>>()?),
        Shape2::Union(parts) => Shape2::Union(all(parts)?),
        Shape2::Difference(parts) => Shape2::Difference(all(parts)?),
        Shape2::Intersection(parts) => Shape2::Intersection(all(parts)?),
    })
}

fn looped(outline: Vec<DrawingSegment>) -> Loop2 {
    Loop2 { curve: outline_curve(outline), symbolic: None }
}

/// A loop counter-clockwise as travels, a circle as two halves.
fn travels_of(l: &Loop2) -> Result<Vec<Travel>, String> {
    if let Curve2::Circle { center, radius } = l.curve {
        let (east, west) = ([center[0] + radius, center[1]], [center[0] - radius, center[1]]);
        return Ok(vec![Travel::Arc { center, radius, a: east, b: west, ccw: true }, Travel::Arc { center, radius, a: west, b: east, ccw: true }]);
    }
    loop_travels(l).ok().flatten().ok_or_else(|| "a shape with an ellipse or a Bézier curve has no exact sum; only lines and circular arcs do".into())
}

fn reversed(travels: Vec<Travel>) -> Vec<Travel> {
    travels.into_iter().rev().map(Travel::reversed).collect()
}

fn is_convex(travels: &[Travel]) -> bool {
    travels.iter().all(|t| !matches!(t, Travel::Arc { ccw: false, .. }))
        && (0..travels.len()).all(|i| {
            let (p, q) = (tangent_at(&travels[i], true), tangent_at(&travels[(i + 1) % travels.len()], false));
            cross(p, q) >= -1e-12 * (dot2(p, p) * dot2(q, q)).sqrt()
        })
}

fn size_of(travels: &[Travel]) -> f64 {
    travels.iter().map(Travel::start).fold(f64::MIN_POSITIVE, |m, p| m.max(p[0].abs()).max(p[1].abs()))
}

/// An edge of a convex loop: the direction of travel turns from `from` to
/// `to` along it (a line's does not turn), both in 0..=2π.
#[derive(Clone, Copy)]
struct Edge {
    from: f64,
    to: f64,
    a: P,
    b: P,
    arc: Option<(P, f64)>,
}

/// A convex loop's edges by direction, from +x on; an arc that turns through
/// +x is cut there.
fn by_direction(travels: &[Travel]) -> Vec<Edge> {
    let way = |t: P| {
        let angle = t[1].atan2(t[0]).rem_euclid(TAU);
        if angle >= TAU - SAME_WAY { 0.0 } else { angle }
    };
    let mut edges = Vec::new();
    for t in travels {
        let from = way(tangent_at(t, false));
        match *t {
            Travel::Line { a, b } => edges.push(Edge { from, to: from, a, b, arc: None }),
            Travel::Arc { center, radius, a, b, .. } => {
                let to = from + arc_angles(center, a, b).1;
                let arc = Some((center, radius));
                if to > TAU + SAME_WAY {
                    let foot = [center[0], center[1] - radius];
                    edges.push(Edge { from, to: TAU, a, b: foot, arc });
                    edges.push(Edge { from: 0.0, to: to - TAU, a: foot, b, arc });
                } else {
                    edges.push(Edge { from, to: to.min(TAU), a, b, arc });
                }
            }
        }
    }
    edges.sort_by(|e, f| (e.from, e.to).partial_cmp(&(f.from, f.to)).expect("finite directions"));
    edges
}

/// The outline of the sum of two convex loops, counter-clockwise: at each
/// direction the lines of both follow one another, and between two directions
/// the arcs of both make one of their radii together, about the sum of their
/// centres (a corner counting as an arc without radius).
fn convex_sum(a: &[Travel], b: &[Travel]) -> Vec<DrawingSegment> {
    let loops = [by_direction(a), by_direction(b)];
    let tol = 1e-12 * (size_of(a) + size_of(b));
    let mut ways: Vec<f64> = loops.iter().flatten().flat_map(|e| [e.from, e.to]).chain([0.0, TAU]).collect();
    ways.sort_by(f64::total_cmp);
    ways.dedup_by(|x, y| *x - *y <= SAME_WAY);
    let same = |x: f64, y: f64| (x - y).abs() <= 2.0 * SAME_WAY;
    // Where each loop stands.
    let mut at = [loops[0][0].a, loops[1][0].a];
    let begin = add(at[0], at[1]);
    let mut here = begin;
    let mut out: Vec<DrawingSegment> = Vec::new();
    for (i, &way) in ways.iter().enumerate() {
        for (edges, at) in loops.iter().zip(&mut at) {
            if let Some(line) = edges.iter().rfind(|e| e.arc.is_none() && same(e.from, way)) {
                *at = line.b;
            }
        }
        let there = add(at[0], at[1]);
        if distance2(here, there) > tol {
            out.push(DrawingSegment::Line { a: here, b: there });
            here = there;
        }
        let Some(&next) = ways.get(i + 1) else { break };
        let (mut center, mut radius) = ([0.0; 2], 0.0);
        for (edges, at) in loops.iter().zip(&mut at) {
            let middle = 0.5 * (way + next);
            match edges.iter().find(|e| e.arc.is_some() && e.from < middle && middle < e.to) {
                Some(&Edge { arc: Some((c, r)), to, b, .. }) => {
                    center = add(center, c);
                    radius += r;
                    *at = if same(to, next) { b } else { [c[0] + r * next.sin(), c[1] - r * next.cos()] };
                }
                _ => center = add(center, *at),
            }
        }
        let there = add(at[0], at[1]);
        if radius > 0.0 && distance2(here, there) > tol {
            match out.last_mut() {
                Some(DrawingSegment::Arc { center: c, radius: r, b, .. }) if distance2(*c, center) <= tol && (*r - radius).abs() <= tol => *b = there,
                _ => out.push(DrawingSegment::Arc { center, radius, a: here, b: there }),
            }
            here = there;
        }
    }
    // Closed where it began, and an arc cut at +x made whole.
    if let Some(last) = out.last_mut() {
        *last = last.with_ends(last.start(), begin);
    }
    if let (Some(&DrawingSegment::Arc { center: c, radius: r, b, .. }), Some(&DrawingSegment::Arc { center, radius, a, .. })) = (out.first(), out.last()) {
        if out.len() > 1 && distance2(c, center) <= tol && (r - radius).abs() <= tol {
            out.pop();
            out[0] = DrawingSegment::Arc { center, radius, a, b };
        }
    }
    out
}

/// Where a shape lies wholly in `hole` once turned about the origin and moved:
/// what is left of the hole in the sum with the shape of outline `other`
/// (nothing: an empty list). `None` for forms this is not worked out for.
fn shrunk_hole(hole: &Loop2, other: &Loop2) -> Result<Option<Option<Shape2>>, String> {
    let sides = travels_of(hole)?;
    if !is_convex(&sides) {
        return Ok(None);
    }
    let other: Vec<DrawingSegment> = travels_of(other)?.iter().map(Travel::segment).collect();
    if let Some(ring) = straight_ring(hole) {
        // Each side moved in as far as the other shape reaches past it.
        let ring = if area2(&ring) < 0.0 { ring.into_iter().rev().collect() } else { ring };
        let reach = |d: P| super::super::openscad_hull2::reach(&other, d);
        let far = 4.0 * (size_of(&sides) + other.iter().map(|g| piece_box(g)).fold(0.0, |m, (lo, hi)| lo.iter().chain(&hi).fold(m, |m: f64, c| m.max(c.abs()))));
        let mut left = vec![[-far, -far], [far, -far], [far, far], [-far, far]];
        for (a, b) in edges(&ring) {
            let along = sub(b, a);
            let length = along[0].hypot(along[1]);
            if length == 0.0 {
                continue;
            }
            let out = [along[1] / length, -along[0] / length];
            let most = dot2(out, a) - reach([-out[0], -out[1]]);
            left = cut_off(&left, out, most);
        }
        let least = 1e-9 * far;
        left.dedup_by(|p, q| distance2(*p, *q) <= least);
        while left.len() > 1 && distance2(left[0], left[left.len() - 1]) <= least {
            left.pop();
        }
        return Ok(Some((left.len() > 2 && area2(&left) > least * far).then(|| lone(Curve2::Polygon(left)))));
    }
    // The hole moved to each corner of the other's hull, where all overlap.
    let Some(hull) = super::super::openscad_hull2::hull_outline(&other)? else { return Ok(None) };
    if !hull.iter().all(|g| matches!(g, DrawingSegment::Line { .. })) {
        return Ok(None);
    }
    let copies = hull.iter().map(|g| moved(&Shape2::Loop(hole.clone()), &[[1.0, 0.0, g.start()[0]], [0.0, 1.0, g.start()[1]]])).collect::<Result<Vec<_>, _>>()?;
    let boxes: Vec<(P, P)> = copies.iter().map(|c| if let Shape2::Loop(l) = c { l.bbox() } else { unreachable!("a loop moved") }).collect();
    let least = 1e-9 * boxes.iter().flat_map(|(lo, hi)| lo.iter().chain(hi)).fold(0.0f64, |m, c| m.max(c.abs()));
    let empty = (0..2).any(|k| {
        let lo = boxes.iter().fold(f64::NEG_INFINITY, |m, b| m.max(b.0[k]));
        let hi = boxes.iter().fold(f64::INFINITY, |m, b| m.min(b.1[k]));
        hi - lo <= least
    });
    // Circles overlap where their centres lie nearer one point than their
    // radius: none when two are a diameter apart.
    let apart = matches!(hole.curve, Curve2::Circle { radius, .. } if hull.iter().any(|g| hull.iter().any(|h| distance2(g.start(), h.start()) >= 2.0 * radius - least)));
    Ok(Some((!empty && !apart).then_some(Shape2::Intersection(copies))))
}

/// The part of a convex ring where `out · p <= most`.
fn cut_off(ring: &[P], out: P, most: f64) -> Vec<P> {
    let over = |p: P| dot2(out, p) - most;
    let mut left = Vec::with_capacity(ring.len() + 1);
    for (a, b) in edges(ring) {
        let (da, db) = (over(a), over(b));
        if da <= 0.0 {
            left.push(a);
        }
        if (da < 0.0 && db > 0.0) || (da > 0.0 && db < 0.0) {
            let s = da / (da - db);
            left.push([a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])]);
        }
    }
    left
}

/// The sum of two outlines, each filled but for the holes given with it.
fn filled_sum(a: &Loop2, a_holes: &[Loop2], b: &Loop2, b_holes: &[Loop2]) -> Result<Shape2, String> {
    let (first, second) = (travels_of(a)?, travels_of(b)?);
    if a_holes.is_empty() && b_holes.is_empty() && is_convex(&first) && is_convex(&second) {
        return Ok(Shape2::Loop(looped(convex_sum(&first, &second))));
    }
    let (first, second) = (parts_of(&first, a_holes)?, parts_of(&second, b_holes)?);
    let mut sums = Vec::new();
    for p in &first {
        for q in &second {
            match (p, q) {
                (Part::Convex(p), Part::Convex(q)) => sums.push(Shape2::Loop(looped(convex_sum(p, q)))),
                (Part::Hollow { center, radius, a, b, t }, Part::Convex(other)) | (Part::Convex(other), Part::Hollow { center, radius, a, b, t }) => {
                    if other.iter().any(|t| matches!(t, Travel::Arc { .. })) {
                        return Err("an arc that bends inward has no exact sum yet with a shape that has arcs and is no circle".into());
                    }
                    let by = other[0].start();
                    let hollow = [
                        DrawingSegment::Arc { center: add(*center, by), radius: *radius, a: add(*a, by), b: add(*b, by) },
                        DrawingSegment::Line { a: add(*b, by), b: add(*t, by) },
                        DrawingSegment::Line { a: add(*t, by), b: add(*a, by) },
                    ];
                    sums.push(lone(Curve2::Path(hollow.to_vec())));
                    for side in other {
                        swept_arc(*center, *radius, *a, *b, side.start(), side.end(), &mut sums);
                    }
                }
                _ => return Err("two arcs that both bend inward have no exact sum yet".into()),
            }
            if sums.len() > MOST_SUMS {
                return Err(format!("it takes more than {MOST_SUMS} convex pieces"));
            }
        }
    }
    joined(sums).ok_or_else(|| "one of its shapes has no area".into())
}

/// What the arc from `a` to `b` (counter-clockwise) passes over moved from `s`
/// to `e`: cut where it runs along the move, each part a loop of the two
/// places of the arc and two straight sides.
fn swept_arc(center: P, radius: f64, a: P, b: P, s: P, e: P, out: &mut Vec<Shape2>) {
    let along = sub(e, s);
    let (from, sweep) = arc_angles(center, a, b);
    let across = along[1].atan2(along[0]) + FRAC_PI_2;
    let mut cuts: Vec<f64> = [across, across + PI].iter().map(|t| (t - from).rem_euclid(TAU)).filter(|&t| t > 1e-9 && t < sweep - 1e-9).collect();
    cuts.sort_by(f64::total_cmp);
    let mut ends = vec![a];
    ends.extend(cuts.iter().map(|t| [center[0] + radius * (from + t).cos(), center[1] + radius * (from + t).sin()]));
    ends.push(b);
    for w in ends.windows(2) {
        let (p, q) = (w[0], w[1]);
        out.push(lone(Curve2::Path(vec![
            DrawingSegment::Arc { center: add(center, s), radius, a: add(p, s), b: add(q, s) },
            DrawingSegment::Line { a: add(q, s), b: add(q, e) },
            DrawingSegment::Arc { center: add(center, e), radius, a: add(p, e), b: add(q, e) },
            DrawingSegment::Line { a: add(p, e), b: add(p, s) },
        ])));
    }
}

/// An outline less `holes`, cut into convex pieces and the hollows beside
/// arcs that bend inward. An arc is taken by its chord where it bends outward
/// (the part beyond is convex) and by its end tangents where it bends inward,
/// in parts short enough that these lines meet nothing else.
fn parts_of(outline: &[Travel], holes: &[Loop2]) -> Result<Vec<Part>, String> {
    if holes.is_empty() && is_convex(outline) {
        return Ok(vec![Part::Convex(outline.to_vec())]);
    }
    let mut rings = vec![outline.to_vec()];
    for hole in holes {
        rings.push(reversed(travels_of(hole)?));
    }
    let size = rings.iter().map(|r| size_of(r)).fold(0.0, f64::max);
    for halvings in 0..4 {
        let step = FRAC_PI_2 / f64::from(1 << halvings);
        let mut parts = Vec::new();
        let mut straight: Vec<Vec<P>> = Vec::new();
        // The outlines themselves, and the lines drawn in place of arcs, each
        // with the arc it stands for.
        let (mut drawn, mut lines) = (Vec::new(), Vec::new());
        for ring in &rings {
            let mut corners = Vec::new();
            for t in ring {
                for t in in_steps(t, step) {
                    corners.push(t.start());
                    if let Travel::Arc { center, radius, a, b, ccw } = t {
                        if ccw {
                            lines.push((drawn.len(), a, b));
                            parts.push(Part::Convex(vec![t, Travel::Line { a: b, b: a }]));
                        } else {
                            let (u, w) = (tangent_at(&t, false), tangent_at(&t, true));
                            let k = cross(sub(b, a), w) / cross(u, w);
                            let apex = [a[0] + k * u[0], a[1] + k * u[1]];
                            corners.push(apex);
                            lines.push((drawn.len(), a, apex));
                            lines.push((drawn.len(), apex, b));
                            parts.push(Part::Hollow { center, radius, a: b, b: a, t: apex });
                        }
                    }
                    drawn.push(t.segment());
                }
            }
            straight.push(corners);
        }
        let inner = |&(_, a, b): &(usize, P, P)| {
            let at = |s: f64| [a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])];
            DrawingSegment::Line { a: at(1e-3), b: at(1.0 - 1e-3) }
        };
        let eps = 1e-10 * size;
        let clear = lines.iter().enumerate().all(|(i, line)| {
            let g = inner(line);
            drawn.iter().enumerate().all(|(k, h)| k == line.0 || !pieces_meet(&g, h, eps)) && lines[..i].iter().all(|other| !pieces_meet(&g, &inner(other), eps))
        });
        if !clear {
            continue;
        }
        parts.extend(convex_pieces(&straight, MOST_SUMS)?.into_iter().map(|ring| Part::Convex(edges(&ring).map(|(a, b)| Travel::Line { a, b }).collect())));
        return Ok(parts);
    }
    Err("two of its arcs lie too near one another to be cut apart".into())
}

/// A travel in equal parts that turn by `step` at most.
fn in_steps(t: &Travel, step: f64) -> Vec<Travel> {
    let Travel::Arc { center, radius, a, b, ccw } = *t else { return vec![*t] };
    let (from, sweep) = if ccw { arc_angles(center, a, b) } else { arc_angles(center, b, a) };
    let count = ((sweep / step) - 1e-9).ceil().max(1.0) as usize;
    let on = |k: usize| {
        let t = if ccw { from + sweep * k as f64 / count as f64 } else { from + sweep * (count - k) as f64 / count as f64 };
        if k == 0 { a } else if k == count { b } else { [center[0] + radius * t.cos(), center[1] + radius * t.sin()] }
    };
    (0..count).map(|k| Travel::Arc { center, radius, a: on(k), b: on(k + 1), ccw }).collect()
}

/// Convex rings, counter-clockwise, that make up the first ring less the
/// others: its triangles, joined two by two while they stay convex.
fn convex_pieces(rings: &[Vec<P>], most: usize) -> Result<Vec<Vec<P>>, String> {
    let lifted = |ring: &Vec<P>| ring.iter().map(|&p| (p, crate::Vec3::new(p[0], p[1], 0.0))).collect::<Vec<_>>();
    let holes: Vec<_> = rings[1..].iter().map(lifted).collect();
    let mut pieces: Vec<Vec<P>> = brep_topology::watertight_tessellation::triangulate_planar_region(&lifted(&rings[0]), &holes)
        .iter()
        .map(|t| t.iter().map(|p| [p.x, p.y]).collect::<Vec<P>>())
        .filter(|t| area2(t) != 0.0)
        .map(|t| if area2(&t) < 0.0 { t.into_iter().rev().collect() } else { t })
        .collect();
    let whole = rings.iter().map(|r| area2(r)).sum::<f64>();
    let covered = pieces.iter().map(|t| area2(t)).sum::<f64>();
    if (whole - covered).abs() > 1e-9 * area2(&rings[0]).abs() {
        return Err("an outline could not be cut into convex pieces".into());
    }
    if pieces.len() > 20 * most {
        return Err(format!("it takes more than {most} convex pieces"));
    }
    let mut i = 0;
    while i < pieces.len() {
        match (i + 1..pieces.len()).find_map(|j| Some((j, convex_union(&pieces[i], &pieces[j])?))) {
            Some((j, both)) => {
                pieces[i] = both;
                pieces.swap_remove(j);
            }
            None => i += 1,
        }
    }
    Ok(pieces)
}

/// Two convex rings that share a side as one ring, when that is convex.
fn convex_union(a: &[P], b: &[P]) -> Option<Vec<P>> {
    let (n, m) = (a.len(), b.len());
    let (i, j) = (0..n).find_map(|i| (0..m).find(|&j| b[j] == a[(i + 1) % n] && b[(j + 1) % m] == a[i]).map(|j| (i, j)))?;
    let ring: Vec<P> = (1..=n).map(|k| a[(i + k) % n]).chain((2..m).map(|k| b[(j + k) % m])).collect();
    let count = ring.len();
    (0..count)
        .all(|k| {
            let (p, q) = (sub(ring[(k + 1) % count], ring[k]), sub(ring[(k + 2) % count], ring[(k + 1) % count]));
            cross(p, q) >= -1e-12 * (dot2(p, p) * dot2(q, q)).sqrt()
        })
        .then_some(ring)
}
