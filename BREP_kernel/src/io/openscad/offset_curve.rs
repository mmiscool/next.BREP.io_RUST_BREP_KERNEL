//! Curves at a distance from lines and circular arcs, exactly (lines stay
//! lines, an arc's offset is an arc about its centre): the stroke of an SVG
//! line, polyline or open subpath, and the outline `offset()` draws round a
//! closed loop, each as OpenSCAD draws it. The rules come from OpenSCAD's
//! results for drawings and programs of our own (never its source).
//!
//! An offset's corners are round for `r`, a miter however far it reaches for
//! `delta`, and cut square across the bisector at the distance for `delta`
//! with `chamfer`; inside a turn the offset curves are trimmed where they
//! cross. Strokes:
//!
//! - The stroke is drawn in the element's own user units, then mapped as the
//!   element is (an uneven scale stretches it).
//! - Half the width either side of the path. A join is a miter while the
//!   miter reaches at most the half-width from the vertex twice over
//!   (`stroke-miterlimit` changes nothing); past that, and for `bevel`, it is
//!   cut square across the bisector at the half-width; `round` is an arc
//!   about the vertex. Ends are `butt`, `square` (half the width on) or
//!   `round`.
//! - Where the stroke runs over itself the parts unite.
//!
//! One stroke is one outline when its sides, trimmed where they cross on the
//! inside of each turn, meet nowhere else; otherwise it is drawn as the
//! longest runs that are each one outline, cut straight across where they
//! meet, uniting with the corner wedges between them.

use super::drawing::{DrawingLoop, DrawingSegment};
use crate::feature_pipeline::openscad_history::path_crosses_itself;

type P = [f64; 2];

/// How a stroke or an offset turns its corners.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Join {
    /// A miter while it reaches at most twice the half-width, else `Square`.
    Miter,
    /// A miter however far it reaches.
    Sharp,
    /// Cut square across the bisector at the half-width.
    Square,
    Round,
}

/// How a stroke ends.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Cap {
    Butt,
    Square,
    Round,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Pen {
    pub half: f64,
    pub join: Join,
    pub cap: Cap,
}

/// A stretch of a path as the pen travels it.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Travel {
    Line { a: P, b: P },
    /// A circular arc from `a` to `b`, counter-clockwise in user units when
    /// `ccw`.
    Arc { center: P, radius: f64, a: P, b: P, ccw: bool },
}

fn add(a: P, b: P) -> P {
    [a[0] + b[0], a[1] + b[1]]
}
fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1]]
}
fn mul(a: P, s: f64) -> P {
    [a[0] * s, a[1] * s]
}
fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn cross(a: P, b: P) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn length(a: P) -> f64 {
    a[0].hypot(a[1])
}
fn unit(a: P) -> P {
    mul(a, 1.0 / length(a))
}
/// The normal to the right of direction `t`.
fn right_of(t: P) -> P {
    [t[1], -t[0]]
}

impl Travel {
    pub(crate) fn start(&self) -> P {
        match *self {
            Travel::Line { a, .. } | Travel::Arc { a, .. } => a,
        }
    }

    pub(crate) fn end(&self) -> P {
        match *self {
            Travel::Line { b, .. } | Travel::Arc { b, .. } => b,
        }
    }

    pub(crate) fn reversed(self) -> Travel {
        match self {
            Travel::Line { a, b } => Travel::Line { a: b, b: a },
            Travel::Arc { center, radius, a, b, ccw } => Travel::Arc { center, radius, a: b, b: a, ccw: !ccw },
        }
    }

    fn with_ends(self, a: P, b: P) -> Travel {
        match self {
            Travel::Line { .. } => Travel::Line { a, b },
            Travel::Arc { center, radius, ccw, .. } => Travel::Arc { center, radius, a, b, ccw },
        }
    }

    /// The direction of travel at the start, or at the end.
    fn tangent(&self, at_end: bool) -> P {
        match *self {
            Travel::Line { a, b } => unit(sub(b, a)),
            Travel::Arc { center, a, b, ccw, .. } => {
                let u = unit(sub(if at_end { b } else { a }, center));
                let t = [-u[1], u[0]];
                if ccw { t } else { mul(t, -1.0) }
            }
        }
    }

    /// The curve `d` to the right of it, or `None` when an arc is too tight
    /// for one there.
    fn right(self, d: f64) -> Option<Travel> {
        match self {
            Travel::Line { a, b } => {
                let n = mul(right_of(unit(sub(b, a))), d);
                Some(Travel::Line { a: add(a, n), b: add(b, n) })
            }
            Travel::Arc { center, radius, a, b, ccw } => {
                // Right of a counter-clockwise arc is away from its centre.
                let r = if ccw { radius + d } else { radius - d };
                let on = |p: P| add(center, mul(unit(sub(p, center)), r));
                (r > 0.0).then(|| Travel::Arc { center, radius: r, a: on(a), b: on(b), ccw })
            }
        }
    }

    /// Where `x` lies along it from its start: a length along a line, a
    /// turn in its direction about an arc's centre (a little before the
    /// start counts as before it, not as nearly a whole turn on).
    fn position(&self, x: P) -> f64 {
        match *self {
            Travel::Line { a, b } => dot(sub(x, a), unit(sub(b, a))),
            Travel::Arc { center, a, ccw, .. } => {
                let (u, w) = (sub(a, center), sub(x, center));
                let mut turn = cross(u, w).atan2(dot(u, w));
                if !ccw {
                    turn = -turn;
                }
                if turn < -1e-9 { turn + std::f64::consts::TAU } else { turn }
            }
        }
    }

    fn extent(&self) -> f64 {
        self.position(self.end())
    }

    /// `tol`, a length, measured as positions along it.
    fn slack(&self, tol: f64) -> f64 {
        match *self {
            Travel::Line { .. } => tol,
            Travel::Arc { radius, .. } => tol / radius,
        }
    }

    /// Whether `x` lies on it, its ends included.
    fn holds(&self, x: P, tol: f64) -> bool {
        let on = match *self {
            Travel::Line { a, b } => cross(unit(sub(b, a)), sub(x, a)).abs() <= tol,
            Travel::Arc { center, radius, .. } => (length(sub(x, center)) - radius).abs() <= tol,
        };
        let (at, near) = (self.position(x), |p: P| length(sub(x, p)) <= tol);
        on && (near(self.start()) || near(self.end()) || (at > 0.0 && at < self.extent()))
    }

    /// How deep the stretch from `joint`, one of its ends, to `x` bows out
    /// from the straight line between them: nothing for a line.
    fn depth(&self, joint: P, x: P, tol: f64) -> f64 {
        match *self {
            Travel::Line { .. } => 0.0,
            Travel::Arc { radius, .. } => {
                let from = if length(sub(joint, self.start())) <= tol { 0.0 } else { self.extent() };
                radius * (1.0 - ((self.position(x) - from).abs() / 2.0).cos())
            }
        }
    }

    pub(crate) fn segment(&self) -> DrawingSegment {
        match *self {
            Travel::Line { a, b } => DrawingSegment::Line { a, b },
            Travel::Arc { center, radius, a, b, ccw: true } => DrawingSegment::Arc { center, radius, a, b },
            Travel::Arc { center, radius, a, b, ccw: false } => DrawingSegment::Arc { center, radius, a: b, b: a },
        }
    }
}

/// Where the whole line or circle of `g` meets that of `h`.
fn crossings(g: &Travel, h: &Travel) -> Vec<P> {
    match (*g, *h) {
        (Travel::Line { a, b }, Travel::Line { a: c, b: d }) => {
            let (u, w) = (sub(b, a), sub(d, c));
            let den = cross(u, w);
            if den.abs() <= 1e-15 * length(u) * length(w) {
                return Vec::new();
            }
            vec![add(a, mul(u, cross(sub(c, a), w) / den))]
        }
        (Travel::Line { a, b }, Travel::Arc { center, radius, .. }) | (Travel::Arc { center, radius, .. }, Travel::Line { a, b }) => {
            let u = unit(sub(b, a));
            let foot = add(a, mul(u, dot(sub(center, a), u)));
            let off = length(sub(foot, center));
            if off > radius {
                return Vec::new();
            }
            let half = (radius * radius - off * off).max(0.0).sqrt();
            vec![add(foot, mul(u, half)), sub(foot, mul(u, half))]
        }
        (Travel::Arc { center: c1, radius: r1, .. }, Travel::Arc { center: c2, radius: r2, .. }) => {
            let d = length(sub(c2, c1));
            if d == 0.0 || d > r1 + r2 || d < (r1 - r2).abs() {
                return Vec::new();
            }
            let along = (d * d + r1 * r1 - r2 * r2) / (2.0 * d);
            let u = unit(sub(c2, c1));
            let foot = add(c1, mul(u, along));
            let half = (r1 * r1 - along * along).max(0.0).sqrt();
            let n = [-u[1], u[0]];
            vec![add(foot, mul(n, half)), sub(foot, mul(n, half))]
        }
    }
}

/// Whether two segments that follow one another, one of them an arc and
/// neither more than a line or arc, meet again away from their joint: deeper
/// than a thousandth of the arc's radius, which no rounding of the ends of a
/// line tangent to it leaves.
pub(crate) fn neighbours_cross(g: &DrawingSegment, h: &DrawingSegment) -> bool {
    let travel = |g: &DrawingSegment| match *g {
        DrawingSegment::Line { a, b } => Some((Travel::Line { a, b }, f64::INFINITY)),
        DrawingSegment::Arc { center, radius, a, b } => Some((Travel::Arc { center, radius, a, b, ccw: true }, radius)),
        _ => None,
    };
    let (Some((g, r)), Some((h, q))) = (travel(g), travel(h)) else { return false };
    let radius = r.min(q);
    if !radius.is_finite() {
        return false;
    }
    let tol = 1e-9 * radius;
    let joints: Vec<P> = [g.start(), g.end()].into_iter().filter(|&p| near_both(p, h.start(), tol) || near_both(p, h.end(), tol)).collect();
    !joints.is_empty() && crossings(&g, &h).into_iter().any(|x| {
        g.holds(x, tol) && h.holds(x, tol) && joints.iter().all(|&p| length(sub(p, x)) > tol && g.depth(p, x, tol).max(h.depth(p, x, tol)) > 1e-3 * radius)
    })
}

/// A closed outline of lines and arcs that crosses or touches itself, as
/// outlines that do not: cut wherever it meets itself, each run from such a
/// point round to it again is an outline of its own. A point's crossings of
/// the runs add up to its crossings of the whole, so the runs' even-odd fill,
/// taken together, is the whole's; a stretch run there and back encloses
/// nothing and is left out. `None` when it does not meet itself, or holds a
/// curve that is neither line nor arc.
///
/// `tol` is the length within which two points are one. Neighbours that cross
/// again close to their joint, less than `least` deep, are left as they are:
/// a line tangent to an arc does so once its file has rounded their ends.
pub(super) fn uncrossed(outline: &[DrawingSegment], tol: f64, least: f64) -> Option<Vec<Vec<DrawingSegment>>> {
    let n = outline.len();
    // The outline as it is travelled, from the end of the first segment that
    // the second does not share.
    let mut travels = Vec::with_capacity(n);
    let shared = |p: P| n > 1 && (outline[1].start() == p || outline[1].end() == p);
    let first = outline.first()?;
    let mut here = if shared(first.end()) { first.start() } else { first.end() };
    for g in outline {
        let t = match *g {
            DrawingSegment::Line { a, b } => Travel::Line { a, b },
            DrawingSegment::Arc { center, radius, a, b } => Travel::Arc { center, radius, a, b, ccw: true },
            _ => return None,
        };
        travels.push(if t.start() == here { t } else { t.reversed() });
        here = travels[travels.len() - 1].end();
    }
    let near = |p: P, q: P| length(sub(p, q)) <= tol;
    // Pieces that do not follow one another count only where the outline is
    // not one as it stands: short pieces lie near each other in any outline.
    let size = travels.iter().flat_map(|t| t.start()).fold(1.0f64, |m, v| m.max(v.abs()));
    let meets_itself = path_crosses_itself(outline, 1e-12 * size);
    // The points where it is cut, and where along each travel.
    let mut points: Vec<P> = Vec::new();
    let mut cuts: Vec<Vec<(f64, P)>> = vec![Vec::new(); n];
    for i in 0..n {
        for j in i + 1..n {
            let joints: Vec<P> = [(j == i + 1).then_some(travels[i].end()), (i == 0 && j == n - 1).then_some(travels[i].start())].into_iter().flatten().collect();
            if joints.is_empty() && !meets_itself {
                continue;
            }
            let (g, h) = (travels[i], travels[j]);
            let mut met: Vec<P> = Vec::new();
            for x in [g.start(), g.end(), h.start(), h.end()].into_iter().chain(crossings(&g, &h)) {
                if g.holds(x, tol) && h.holds(x, tol) && !met.iter().any(|&y| near(x, y)) {
                    met.push(x);
                }
            }
            for x in met {
                let straight = matches!((g, h), (Travel::Line { .. }, Travel::Line { .. }));
                if joints.iter().any(|&p| near(p, x) || (!straight && g.depth(p, x, tol).max(h.depth(p, x, tol)) <= least)) {
                    continue;
                }
                let x = points.iter().copied().find(|&p| near(p, x)).unwrap_or(x);
                points.push(x);
                for (k, t) in [(i, g), (j, h)] {
                    cuts[k].push((t.position(x), x));
                }
            }
        }
    }
    if points.is_empty() {
        return None;
    }
    // There and back again: two lines, or one arc both ways.
    let back = |run: &[Travel]| match run {
        [Travel::Line { .. }, Travel::Line { .. }] => true,
        [Travel::Arc { center: c, radius: r, ccw, .. }, Travel::Arc { center: d, radius: q, ccw: other, .. }] => ccw != other && near(*c, *d) && (r - q).abs() <= tol,
        _ => false,
    };
    // Round the outline once more: back at a point it was cut at, what was
    // travelled since is an outline of its own.
    let at_cut = |p: P| points.iter().copied().find(|&q| near(p, q)).unwrap_or(p);
    let mut out = Vec::new();
    let mut run: Vec<Travel> = Vec::new();
    for (t, mut cuts) in travels.into_iter().zip(cuts) {
        cuts.retain(|&(_, x)| !near(x, t.start()) && !near(x, t.end()));
        cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut from = at_cut(t.start());
        for to in cuts.into_iter().map(|(_, x)| x).chain([at_cut(t.end())]) {
            if to == from {
                continue;
            }
            run.push(t.with_ends(from, to));
            from = to;
            if let Some(k) = run.iter().position(|g| g.start() == to) {
                let round = run.split_off(k);
                if !back(&round) {
                    out.push(round.iter().map(Travel::segment).collect());
                }
            }
        }
    }
    Some(out)
}

/// Segments end to end from a start point, in user units; a segment shorter
/// than `tol` is left out, its neighbours meeting at one point.
struct Chain {
    segments: Vec<DrawingSegment>,
    start: P,
    here: P,
    tol: f64,
}

impl Chain {
    fn new(start: P, tol: f64) -> Self {
        Chain { segments: Vec::new(), start, here: start, tol }
    }

    fn near(&self, p: P, q: P) -> bool {
        (p[0] - q[0]).abs() <= self.tol && (p[1] - q[1]).abs() <= self.tol
    }

    fn line_to(&mut self, p: P) {
        if !self.near(self.here, p) {
            self.segments.push(DrawingSegment::Line { a: self.here, b: p });
            self.here = p;
        }
    }

    fn arc_to(&mut self, center: P, radius: f64, p: P, ccw: bool) {
        if !self.near(self.here, p) {
            self.segments.push(Travel::Arc { center, radius, a: self.here, b: p, ccw }.segment());
            self.here = p;
        }
    }

    fn curve(&mut self, t: Travel) {
        let short = self.near(self.here, t.end()) && match t {
            Travel::Line { .. } => true,
            Travel::Arc { .. } => t.extent() < std::f64::consts::PI,
        };
        if !short {
            self.segments.push(t.with_ends(self.here, t.end()).segment());
            self.here = t.end();
        }
    }

    /// The closed loop: the last segment brought onto the start.
    fn close(mut self) -> Vec<DrawingSegment> {
        if self.near(self.here, self.start) {
            if let Some(g) = self.segments.pop() {
                self.segments.push(if g.end() == self.here { g.with_ends(g.start(), self.start) } else { g.with_ends(self.start, g.end()) });
            }
        } else {
            self.segments.push(DrawingSegment::Line { a: self.here, b: self.start });
        }
        self.segments
    }
}

/// The outer side of a corner at `v`, from `p` (reached travelling along
/// `a1`) round to `q` (left along `a2`), both the half-width from `v`.
fn outer_join(chain: &mut Chain, v: P, q: P, a1: P, a2: P, pen: &Pen) {
    let h = pen.half;
    let p = chain.here;
    let (o1, o2) = (mul(sub(p, v), 1.0 / h), mul(sub(q, v), 1.0 / h));
    let c = 1.0 + dot(o1, o2);
    match pen.join {
        Join::Miter if c >= 0.5 => {
            chain.line_to(add(v, mul(add(o1, o2), h / c)));
            chain.line_to(q);
        }
        Join::Sharp if c > 1e-9 => {
            chain.line_to(add(v, mul(add(o1, o2), h / c)));
            chain.line_to(q);
        }
        Join::Round => chain.arc_to(v, h, q, cross(o1, a1) > 0.0),
        _ => {
            let s = add(o1, o2);
            let m = if length(s) > 1e-12 { unit(s) } else { a1 };
            let k = h * (1.0 - dot(o1, m)) / dot(a1, m);
            chain.line_to(add(p, mul(a1, k)));
            chain.line_to(sub(q, mul(a2, k)));
            chain.line_to(q);
        }
    }
}

/// An end at `v`, leaving along `t`: from the chain's point the half-width
/// to one side round to `to` on the other.
fn end_cap(chain: &mut Chain, v: P, to: P, t: P, pen: &Pen) {
    let h = pen.half;
    match pen.cap {
        Cap::Butt => chain.line_to(to),
        Cap::Square => {
            chain.line_to(add(chain.here, mul(t, h)));
            chain.line_to(add(to, mul(t, h)));
            chain.line_to(to);
        }
        Cap::Round => {
            let o = sub(chain.here, v);
            chain.arc_to(v, h, to, cross(o, t) > 0.0);
        }
    }
}

fn tight() -> String {
    "a stroked arc is tighter than half the stroke's width, which has no exact outline yet".into()
}

/// One side of a path, the half-width to the right of `travels`, its curves
/// trimmed where they cross inside each turn and joined round the outside of
/// each; `None` when a turn's sides cannot be trimmed so. When `closed` the
/// path's end meets its start and that corner turns too, and an arc on the
/// inside tighter than the half-width collapses into a corner at its centre
/// (as an offset does); an open path's such arc is refused.
fn side(travels: &[Travel], pen: &Pen, tol: f64, closed: bool) -> Result<Option<Chain>, String> {
    // The stretches kept, their offsets, and the corner after each.
    let (mut kept, mut originals, mut corners): (Vec<Travel>, Vec<Travel>, Vec<P>) = (Vec::new(), Vec::new(), Vec::new());
    let mut collapsed_first = None;
    for t in travels {
        match (t.right(pen.half), *t) {
            (Some(o), _) => {
                kept.push(*t);
                originals.push(o);
                corners.push(t.end());
            }
            (None, Travel::Arc { center, .. }) if closed => match corners.last_mut() {
                Some(c) => *c = center,
                None => collapsed_first = Some(center),
            },
            (None, _) => return Err(tight()),
        }
    }
    let n = kept.len();
    if n == 0 || (closed && n < 2) {
        return Ok(None);
    }
    if let Some(center) = collapsed_first {
        corners[n - 1] = center;
    }
    let mut curves = originals.clone();
    let mut outer = vec![false; n];
    let near = |p: P, q: P| (p[0] - q[0]).abs() <= tol && (p[1] - q[1]).abs() <= tol;
    for i in 0..if closed { n } else { n - 1 } {
        let j = (i + 1) % n;
        let (p, q) = (curves[i].end(), curves[j].start());
        if near(p, q) {
            curves[j] = curves[j].with_ends(p, curves[j].end());
            continue;
        }
        let turn = cross(kept[i].tangent(true), kept[j].tangent(false));
        if turn.abs() <= 1e-12 {
            return Ok(None);
        }
        if turn > 0.0 {
            outer[i] = true;
            continue;
        }
        let v = corners[i];
        let (g, h) = (&originals[i], &originals[j]);
        let within = |t: &Travel, x: P| {
            let (at, e) = (t.position(x), t.slack(tol));
            at >= -e && at <= t.extent() + e
        };
        let Some(x) = crossings(g, h)
            .into_iter()
            .filter(|&x| within(g, x) && within(h, x))
            .min_by(|x, y| length(sub(*x, v)).total_cmp(&length(sub(*y, v))))
        else {
            return Ok(None);
        };
        curves[i] = curves[i].with_ends(curves[i].start(), x);
        curves[j] = curves[j].with_ends(x, curves[j].end());
    }
    // A curve trimmed at both ends must still run forward.
    for (c, o) in curves.iter().zip(&originals) {
        let (s, e, slack) = (o.position(c.start()), o.position(c.end()), o.slack(tol));
        if s < -slack || e > o.extent() + slack || s >= e {
            return Ok(None);
        }
    }
    let mut chain = Chain::new(curves[0].start(), tol);
    for i in 0..n {
        chain.curve(curves[i]);
        let j = (i + 1) % n;
        if outer[i] {
            outer_join(&mut chain, corners[i], curves[j].start(), kept[i].tangent(true), kept[j].tangent(false), pen);
        }
    }
    Ok(Some(chain))
}

/// The outline `grow` outside the closed counter-clockwise loop `travels`
/// (inside when negative), its outer corners turned by `join`, in the
/// loop's units; `None` when it would cross itself or vanish.
pub(crate) fn offset_closed(travels: &[Travel], grow: f64, join: Join, tol: f64) -> Result<Option<Vec<DrawingSegment>>, String> {
    let pen = Pen { half: grow.abs(), join, cap: Cap::Butt };
    let travels: Vec<Travel> = if grow > 0.0 { travels.to_vec() } else { travels.iter().rev().map(|t| t.reversed()).collect() };
    let Some(chain) = side(&travels, &pen, tol, true)? else { return Ok(None) };
    let ring = chain.close();
    let size = ring.iter().flat_map(|g| [g.start(), g.end()]).flatten().fold(1.0f64, |m, v| m.max(v.abs()));
    Ok((ring.len() >= 2 && !path_crosses_itself(&ring, 1e-12 * size)).then_some(ring))
}

/// Everything within `grow` outside the closed counter-clockwise loop
/// `travels` (inside when negative), as outlines whose union it is: a band
/// beside each travel, and at each corner turning away from that side the
/// sector between the bands, joined to the band before it. Where two lines
/// turn towards that side by less than a right angle their bands are cut
/// back to the point where their far sides cross, so that neighbours never
/// overlap in a sliver; each band shares its straight ends with its
/// neighbours exactly.
pub(crate) fn swept_side(travels: &[Travel], grow: f64) -> Result<Vec<DrawingLoop>, String> {
    #[derive(Clone, Copy)]
    enum Corner {
        Plain,
        Sector,
        Clip(P),
    }
    let half = grow.abs();
    let travels: Vec<Travel> = if grow > 0.0 { travels.to_vec() } else { travels.iter().rev().map(|t| t.reversed()).collect() };
    let n = travels.len();
    let tight = || "an arc on the side the offset moves to is tighter than the offset, which has no exact outline yet".to_string();
    let beside: Vec<Travel> = travels.iter().map(|t| t.right(half).ok_or_else(tight)).collect::<Result<_, _>>()?;
    // Where along a line band's far side a point lies, from its start.
    let along = |i: usize, x: P| dot(sub(x, beside[i].start()), unit(sub(beside[i].end(), beside[i].start())));
    let reach = |i: usize| length(sub(beside[i].end(), beside[i].start()));
    let mut corners: Vec<Corner> = (0..n)
        .map(|i| {
            let (t, next) = (&travels[i], &travels[(i + 1) % n]);
            let (t1, t2) = (t.tangent(true), next.tangent(false));
            // A turn to the left opens a gap on the right, about the corner.
            if cross(t1, t2) > 1e-12 || (dot(t1, t2) < 0.0 && cross(t1, t2) >= 0.0) {
                return Corner::Sector;
            }
            if let (Travel::Line { .. }, Travel::Line { .. }) = (t, next) {
                if dot(t1, t2) > 0.0 {
                    let (n1, n2) = (right_of(t1), right_of(t2));
                    let x = add(t.end(), mul(add(n1, n2), half / (1.0 + dot(n1, n2))));
                    return Corner::Clip(x);
                }
            }
            Corner::Plain
        })
        .collect();
    // A band too short for both its cuts keeps its ends whole.
    for i in 0..n {
        let line = matches!(travels[i], Travel::Line { .. });
        let from = match corners[(i + n - 1) % n] {
            Corner::Clip(x) => along(i, x),
            _ => 0.0,
        };
        let to = match corners[i] {
            Corner::Clip(x) => along(i, x),
            _ => reach(i),
        };
        if line && !(0.0 < to && from < to && from < reach(i) && to <= reach(i)) {
            for k in [(i + n - 1) % n, i] {
                if let Corner::Clip(_) = corners[k] {
                    corners[k] = Corner::Plain;
                }
            }
        }
    }
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let (t, r) = (travels[i], beside[i]);
        let r_next = beside[(i + 1) % n];
        let v = t.end();
        let mut ring = vec![t.segment()];
        let far_end = match corners[i] {
            Corner::Plain => {
                ring.push(DrawingSegment::Line { a: v, b: r.end() });
                r.end()
            }
            Corner::Sector => {
                ring.push(DrawingSegment::Line { a: v, b: r_next.start() });
                ring.push(DrawingSegment::Arc { center: v, radius: half, a: r.end(), b: r_next.start() });
                r.end()
            }
            Corner::Clip(x) => {
                ring.push(DrawingSegment::Line { a: v, b: x });
                x
            }
        };
        let far_start = match corners[(i + n - 1) % n] {
            Corner::Clip(x) => x,
            _ => r.start(),
        };
        ring.push(match r {
            Travel::Line { .. } => DrawingSegment::Line { a: far_end, b: far_start },
            Travel::Arc { .. } => r.segment(),
        });
        ring.push(DrawingSegment::Line { a: far_start, b: t.start() });
        out.push(DrawingLoop::Path(ring));
    }
    Ok(out)
}

/// The stroke as one outline, or `None` when it must be drawn in pieces;
/// an end not `capped` is cut straight across (where pieces meet).
fn outline(travels: &[Travel], pen: &Pen, tol: f64, capped: [bool; 2]) -> Result<Option<Vec<DrawingSegment>>, String> {
    let cut = Pen { cap: Cap::Butt, ..*pen };
    let ends = capped.map(|c| if c { *pen } else { cut });
    let back: Vec<Travel> = travels.iter().rev().map(|t| t.reversed()).collect();
    let (Some(forward), Some(backward)) = (side(travels, pen, tol, false)?, side(&back, pen, tol, false)?) else { return Ok(None) };
    let (first, last) = (travels[0], travels[travels.len() - 1]);
    let mut chain = forward;
    end_cap(&mut chain, last.end(), backward.start, last.tangent(true), &ends[1]);
    // The other side runs on from where the end left off.
    let mut along = backward.start;
    for (k, g) in backward.segments.into_iter().enumerate() {
        let forward = near_both(g.start(), along, tol);
        along = if forward { g.end() } else { g.start() };
        let g = match (k, forward) {
            (0, true) => g.with_ends(chain.here, g.end()),
            (0, false) => g.with_ends(g.start(), chain.here),
            _ => g,
        };
        chain.segments.push(g);
        chain.here = along;
    }
    let start = chain.start;
    end_cap(&mut chain, first.start(), start, mul(first.tangent(false), -1.0), &ends[0]);
    let ring = chain.close();
    let size = ring.iter().flat_map(|g| [g.start(), g.end()]).flatten().fold(1.0f64, |m, v| m.max(v.abs()));
    Ok((!path_crosses_itself(&ring, 1e-12 * size)).then_some(ring))
}

fn near_both(p: P, q: P, tol: f64) -> bool {
    (p[0] - q[0]).abs() <= tol && (p[1] - q[1]).abs() <= tol
}

/// The outer wedge of the corner between `g` and `h`, where two pieces of a
/// stroke meet cut straight across; `None` where the stroke runs on smooth.
fn wedge(g: &Travel, h: &Travel, pen: &Pen, tol: f64) -> Result<Option<Vec<DrawingSegment>>, String> {
    let half = pen.half;
    let (gr, hr) = (g.right(half).ok_or_else(tight)?, h.right(half).ok_or_else(tight)?);
    let (gl, hl) = (g.reversed().right(half).ok_or_else(tight)?, h.reversed().right(half).ok_or_else(tight)?);
    let (rp, rq, lp, lq) = (gr.end(), hr.start(), gl.start(), hl.end());
    if near_both(rp, rq, tol) && near_both(lp, lq, tol) {
        return Ok(None);
    }
    let (t1, t2) = (g.tangent(true), h.tangent(false));
    let v = g.end();
    let (p, q) = if cross(t1, t2) >= 0.0 { (rp, rq) } else { (lp, lq) };
    let mut chain = Chain::new(p, tol);
    outer_join(&mut chain, v, q, t1, t2, pen);
    if cross(sub(p, v), sub(q, v)).abs() > 1e-12 * half * half {
        chain.line_to(v);
    }
    Ok(Some(chain.close()))
}

/// The most pieces one stroke is drawn in: each is a solid united with the
/// rest (39 pieces build in about 26 s, 64 in about 5 minutes).
const MAX_STROKE_PIECES: usize = 40;

/// Each arc turning more than half a turn split in two, so that no one
/// stretch's outline meets itself.
fn halved(travels: &[Travel]) -> Vec<Travel> {
    let mut out = Vec::with_capacity(travels.len());
    for t in travels {
        match *t {
            Travel::Arc { center, radius, a, ccw, .. } if t.extent() > std::f64::consts::PI => {
                let turn = 0.5 * t.extent() * if ccw { 1.0 } else { -1.0 };
                let (sin, cos) = turn.sin_cos();
                let u = sub(a, center);
                let mid = add(center, [u[0] * cos - u[1] * sin, u[0] * sin + u[1] * cos]);
                out.push(Travel::Arc { center, radius, a, b: mid, ccw });
                out.push(t.with_ends(mid, t.end()));
            }
            _ => out.push(*t),
        }
    }
    out
}

/// The loops of the stroke of `travels` (one after another, end to end),
/// in user units, uniting: one outline, or where that would meet itself,
/// the longest runs that are each one outline, with the corner wedges
/// between them.
pub(super) fn stroke(travels: &[Travel], pen: &Pen, tol: f64) -> Result<Vec<Vec<DrawingSegment>>, String> {
    if let Some(ring) = outline(travels, pen, tol, [true, true])? {
        return Ok(vec![ring]);
    }
    let travels = halved(travels);
    let n = travels.len();
    let mut loops = Vec::new();
    let mut begin = 0;
    while begin < n {
        let capped = |end: usize| [begin == 0, end == n];
        let mut end = begin + 1;
        let Some(mut run) = outline(&travels[begin..end], pen, tol, capped(end))? else {
            return Err("a stroke whose one stretch runs over itself has no exact outline yet".into());
        };
        while end < n {
            match outline(&travels[begin..end + 1], pen, tol, capped(end + 1))? {
                Some(longer) => {
                    run = longer;
                    end += 1;
                }
                None => break,
            }
        }
        loops.push(run);
        if end < n {
            loops.extend(wedge(&travels[end - 1], &travels[end], pen, tol)?);
        }
        if loops.len() > MAX_STROKE_PIECES {
            return Err(format!("a stroke that runs over itself needs more than {MAX_STROKE_PIECES} pieces, which is not built yet"));
        }
        begin = end;
    }
    Ok(loops)
}

/// `travels` with every stretch shorter than `tol` left out, its neighbours
/// meeting where it began.
pub(super) fn weld(travels: Vec<Travel>, tol: f64) -> Vec<Travel> {
    let mut out: Vec<Travel> = Vec::with_capacity(travels.len());
    let Some(first) = travels.first() else { return out };
    let mut here = first.start();
    for t in travels {
        let t = t.with_ends(here, t.end());
        let short = near_both(t.start(), t.end(), tol) && match t {
            Travel::Line { .. } => true,
            Travel::Arc { .. } => t.extent() < std::f64::consts::PI,
        };
        if !short {
            here = t.end();
            out.push(t);
        }
    }
    out
}

/// The stroke of a line or polyline with no length: a square of the
/// stroke's width about the point, whatever its ends.
pub(super) fn dot_stroke(p: P, pen: &Pen) -> Vec<DrawingSegment> {
    let h = pen.half;
    let c = [[p[0] - h, p[1] - h], [p[0] + h, p[1] - h], [p[0] + h, p[1] + h], [p[0] - h, p[1] + h]];
    (0..4).map(|k| DrawingSegment::Line { a: c[k], b: c[(k + 1) % 4] }).collect()
}
