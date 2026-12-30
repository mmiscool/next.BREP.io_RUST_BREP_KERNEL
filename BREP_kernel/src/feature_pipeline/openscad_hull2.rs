//! The convex hull of 2D outlines, exactly: for OpenSCAD's 2D `hull()`.
//!
//! The outlines are points (every segment's ends), circular arcs, elliptic
//! arcs and cubic Béziers. The hull's outline is pieces of those curves and
//! straight segments tangent to two of them. It is found from the support
//! function over the direction angle `φ` (how far each piece reaches along
//! `(cos φ, sin φ)`): the angles where two pieces reach equally far along a
//! common tangent are the events (in closed form for points and circles,
//! found as roots otherwise), and between two events the piece that reaches
//! furthest at the middle angle is on the hull. Each winning curve gives its
//! part between the angles it wins over (a sub-arc, an elliptic sub-arc, a
//! cubic's sub-curve), joined by straight segments.

use std::f64::consts::TAU;

use crate::openscad::DrawingSegment;

/// A piece whose support is not a fixed point.
#[derive(Clone, Debug)]
enum Curve {
    /// Counter-clockwise from angle `from` through `span`.
    Arc { center: [f64; 2], radius: f64, from: f64, span: f64 },
    /// `center + u cos t + v sin t`, `v` counter-clockwise of `u`, for `t`
    /// from `from` through `span`.
    Ellipse { center: [f64; 2], u: [f64; 2], v: [f64; 2], from: f64, span: f64 },
    /// A cubic whose tangent turns one way only (its convex side out).
    Cubic { p: [[f64; 2]; 4] },
}

#[derive(Clone, Debug)]
enum Piece {
    Point([f64; 2]),
    Curve(Curve),
}

fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn sub(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}
fn cross(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn dir(phi: f64) -> [f64; 2] {
    [phi.cos(), phi.sin()]
}
fn wrap(a: f64) -> f64 {
    a.rem_euclid(TAU)
}
/// Whether angle `a` lies within `span` counter-clockwise of `from`.
fn within(a: f64, from: f64, span: f64) -> bool {
    span >= TAU - 1e-12 || wrap(a - from) <= span
}

fn bezier(p: &[[f64; 2]; 4], t: f64) -> [f64; 2] {
    let m = 1.0 - t;
    let (a, b, c, d) = (m * m * m, 3.0 * m * m * t, 3.0 * m * t * t, t * t * t);
    [a * p[0][0] + b * p[1][0] + c * p[2][0] + d * p[3][0], a * p[0][1] + b * p[1][1] + c * p[2][1] + d * p[3][1]]
}
/// The derivative's coefficients, `B'(t) = a t^2 + b t + c`.
fn bezier_derivative(p: &[[f64; 2]; 4]) -> [[f64; 2]; 3] {
    let k = |i: usize| [3.0 * (p[i + 1][0] - p[i][0]), 3.0 * (p[i + 1][1] - p[i][1])];
    let (d0, d1, d2) = (k(0), k(1), k(2));
    let a = [d0[0] - 2.0 * d1[0] + d2[0], d0[1] - 2.0 * d1[1] + d2[1]];
    let b = [2.0 * (d1[0] - d0[0]), 2.0 * (d1[1] - d0[1])];
    [a, b, d0]
}
/// The part of a cubic from `t0` to `t1` (either way round).
fn bezier_part(p: &[[f64; 2]; 4], t0: f64, t1: f64) -> [[f64; 2]; 4] {
    let split = |p: [[f64; 2]; 4], t: f64| -> ([[f64; 2]; 4], [[f64; 2]; 4]) {
        let l = |a: [f64; 2], b: [f64; 2]| [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
        let (p01, p12, p23) = (l(p[0], p[1]), l(p[1], p[2]), l(p[2], p[3]));
        let (p012, p123) = (l(p01, p12), l(p12, p23));
        let m = l(p012, p123);
        ([p[0], p01, p012, m], [m, p123, p23, p[3]])
    };
    let (lo, hi) = (t0.min(t1), t0.max(t1));
    let right = if lo > 0.0 { split(*p, lo).1 } else { *p };
    let part = if hi < 1.0 { split(right, ((hi - lo) / (1.0 - lo)).clamp(0.0, 1.0)).0 } else { right };
    let mut part = part;
    // Its ends exactly where the curve is at those parameters.
    part[0] = if lo == 0.0 { p[0] } else { part[0] };
    part[3] = if hi == 1.0 { p[3] } else { part[3] };
    if t0 > t1 {
        part.reverse();
    }
    part
}

impl Curve {
    /// The parameter of the point reaching furthest along `phi` (an angle,
    /// a `t`, a cubic's parameter), when it is inside the curve.
    fn reach(&self, phi: f64) -> Option<f64> {
        let d = dir(phi);
        match self {
            Curve::Arc { from, span, .. } => within(phi, *from, *span).then_some(phi),
            Curve::Ellipse { u, v, from, span, .. } => {
                let t = dot(d, *v).atan2(dot(d, *u));
                within(t, *from, *span).then_some(t)
            }
            Curve::Cubic { p } => {
                let [a, b, c] = bezier_derivative(p);
                let (qa, qb, qc) = (dot(d, a), dot(d, b), dot(d, c));
                let mut roots = Vec::new();
                if qa.abs() <= 1e-14 * (qb.abs() + qc.abs()) {
                    if qb != 0.0 {
                        roots.push(-qc / qb);
                    }
                } else {
                    let disc = qb * qb - 4.0 * qa * qc;
                    if disc >= 0.0 {
                        let s = disc.sqrt();
                        let q = -0.5 * (qb + qb.signum() * s);
                        roots.push(q / qa);
                        if q != 0.0 {
                            roots.push(qc / q);
                        }
                    }
                }
                // A maximum strictly inside: the derivative turns from + to -.
                roots.into_iter().filter(|t| *t > 0.0 && *t < 1.0).find(|&t| 2.0 * qa * t + qb < 0.0)
            }
        }
    }
    fn at(&self, s: f64) -> [f64; 2] {
        match self {
            Curve::Arc { center, radius, .. } => [center[0] + radius * s.cos(), center[1] + radius * s.sin()],
            Curve::Ellipse { center, u, v, .. } => [center[0] + u[0] * s.cos() + v[0] * s.sin(), center[1] + u[1] * s.cos() + v[1] * s.sin()],
            Curve::Cubic { p } => bezier(p, s),
        }
    }
    /// Angles about which it starts or stops reaching furthest: the normals
    /// at its ends, both ways (an extra event changes nothing).
    fn span_ends(&self) -> Vec<f64> {
        let tangents: [[f64; 2]; 2] = match self {
            Curve::Arc { from, span, .. } => return if *span < TAU - 1e-12 { vec![*from, from + span] } else { Vec::new() },
            Curve::Ellipse { u, v, from, span, .. } => {
                if *span >= TAU - 1e-12 {
                    return Vec::new();
                }
                let tangent = |t: f64| [-u[0] * t.sin() + v[0] * t.cos(), -u[1] * t.sin() + v[1] * t.cos()];
                [tangent(*from), tangent(from + span)]
            }
            // The tangent at an end runs to the next control point apart from it.
            Curve::Cubic { p } => {
                let apart = |from: [f64; 2], rest: [[f64; 2]; 3]| rest.into_iter().map(|q| sub(q, from)).find(|d| *d != [0.0, 0.0]).unwrap_or([0.0, 0.0]);
                let back = apart(p[3], [p[2], p[1], p[0]]);
                [apart(p[0], [p[1], p[2], p[3]]), [-back[0], -back[1]]]
            }
        };
        tangents.iter().flat_map(|g| [g[0].atan2(-g[1]), (-g[0]).atan2(g[1])]).collect()
    }
}

impl Piece {
    /// How far it reaches along `phi`, and the point that does; `None` for a
    /// curve whose furthest point there is one of its ends.
    fn support(&self, phi: f64) -> Option<(f64, [f64; 2], f64)> {
        match self {
            Piece::Point(p) => Some((dot(dir(phi), *p), *p, 0.0)),
            Piece::Curve(c) => c.reach(phi).map(|s| {
                let q = c.at(s);
                (dot(dir(phi), q), q, s)
            }),
        }
    }
}

/// The outline's segments as hull pieces: every segment's ends as points, its
/// curved part as curves (cubics cut where they turn the other way).
fn pieces(segments: &[DrawingSegment]) -> Vec<Piece> {
    let mut points = Vec::new();
    let mut curves = Vec::new();
    for s in segments {
        points.push(s.start());
        points.push(s.end());
        match *s {
            DrawingSegment::Line { .. } => {}
            DrawingSegment::Arc { center, radius, a, b } => {
                let from = wrap((a[1] - center[1]).atan2(a[0] - center[0]));
                let to = wrap((b[1] - center[1]).atan2(b[0] - center[0]));
                let span = if a == b { TAU } else { wrap(to - from) };
                curves.push(Curve::Arc { center, radius, from, span });
            }
            DrawingSegment::EllipseArc { center, u, v, a, b } => {
                // Written with v counter-clockwise of u, so that t runs with
                // the angle: a clockwise arc from a to b is the
                // counter-clockwise one from b to a.
                let clockwise = cross(u, v) < 0.0;
                let v = if clockwise { [-v[0], -v[1]] } else { v };
                let (a, b) = if clockwise { (b, a) } else { (a, b) };
                let t_of = |p: [f64; 2]| {
                    let q = sub(p, center);
                    let det = cross(u, v);
                    (cross(u, q) / det).atan2(cross(q, v) / det)
                };
                let from = wrap(t_of(a));
                let span = if a == b { TAU } else { wrap(t_of(b) - from) };
                curves.push(Curve::Ellipse { center, u, v, from, span });
            }
            DrawingSegment::Cubic { p } => {
                // Cut at its inflections, where B'(t) x B''(t) is zero:
                // (a t^2 + b t + c) x (2 a t + b) = -(a x b) t^2 + 2 (c x a) t + c x b.
                let [a, b, c] = bezier_derivative(&p);
                let (k2, k1, k0) = (-cross(a, b), 2.0 * cross(c, a), cross(c, b));
                let mut cuts: Vec<f64> = Vec::new();
                if k2.abs() > 1e-14 * (k1.abs() + k0.abs()) {
                    let disc = k1 * k1 - 4.0 * k2 * k0;
                    if disc > 0.0 {
                        let s = disc.sqrt();
                        cuts.extend([(-k1 - s) / (2.0 * k2), (-k1 + s) / (2.0 * k2)]);
                    }
                } else if k1 != 0.0 {
                    cuts.push(-k0 / k1);
                }
                cuts.retain(|t| *t > 1e-9 && *t < 1.0 - 1e-9);
                cuts.sort_by(f64::total_cmp);
                let mut at = 0.0;
                for t in cuts.into_iter().chain([1.0]) {
                    let part = bezier_part(&p, at, t);
                    points.push(part[3]);
                    curves.push(Curve::Cubic { p: part });
                    at = t;
                }
            }
        }
    }
    let mut out: Vec<Piece> = convex_points(points).into_iter().map(Piece::Point).collect();
    out.extend(curves.into_iter().map(Piece::Curve));
    out
}

/// The corners of the points' convex hull (Andrew's monotone chain).
fn convex_points(mut points: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    points.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    points.dedup();
    if points.len() < 3 {
        return points;
    }
    let mut hull: Vec<[f64; 2]> = Vec::new();
    for pass in 0..2 {
        let start = hull.len();
        let iter: Box<dyn Iterator<Item = &[f64; 2]>> = if pass == 0 { Box::new(points.iter()) } else { Box::new(points.iter().rev()) };
        for &p in iter {
            while hull.len() >= start + 2 && cross(sub(hull[hull.len() - 1], hull[hull.len() - 2]), sub(p, hull[hull.len() - 2])) <= 0.0 {
                hull.pop();
            }
            hull.push(p);
        }
        hull.pop();
    }
    hull
}

/// The angles where two pieces reach equally far along a line tangent to
/// both: in closed form for points and circles, as roots of the difference
/// of their reaches otherwise.
fn events(a: &Piece, b: &Piece) -> Vec<f64> {
    // e . k = r, k = (k0, k1): phi = atan2(k1, k0) ± acos(r / |k|).
    let solve = |k: [f64; 2], r: f64| -> Vec<f64> {
        let n = dot(k, k).sqrt();
        if !(n > 0.0) || r.abs() > n {
            return Vec::new();
        }
        let base = k[1].atan2(k[0]);
        let off = (r / n).clamp(-1.0, 1.0).acos();
        vec![wrap(base + off), wrap(base - off)]
    };
    match (a, b) {
        (Piece::Point(p), Piece::Point(q)) => solve(sub(*p, *q), 0.0),
        (Piece::Point(p), Piece::Curve(Curve::Arc { center, radius, .. })) | (Piece::Curve(Curve::Arc { center, radius, .. }), Piece::Point(p)) => {
            solve(sub(*p, *center), *radius)
        }
        (Piece::Curve(Curve::Arc { center: c1, radius: r1, .. }), Piece::Curve(Curve::Arc { center: c2, radius: r2, .. })) => solve(sub(*c1, *c2), r2 - r1),
        _ => {
            // Where both reach along a curve of their own, the difference
            // changes sign at a common tangent.
            // Sampled every half degree, and just inside where either stops
            // reaching along its curve, so a tangent near there is not missed.
            let n = 720;
            let f = |phi: f64| match (a.support(phi), b.support(phi)) {
                (Some(x), Some(y)) => Some(x.0 - y.0),
                _ => None,
            };
            let ends = |p: &Piece| match p {
                Piece::Curve(c) => c.span_ends(),
                Piece::Point(_) => Vec::new(),
            };
            let mut samples: Vec<f64> = (0..=n).map(|k| TAU * k as f64 / n as f64).collect();
            samples.extend(ends(a).into_iter().chain(ends(b)).flat_map(|e| [wrap(e - 1e-10), wrap(e + 1e-10)]));
            samples.sort_by(f64::total_cmp);
            let mut found = Vec::new();
            for k in 0..samples.len() - 1 {
                let (lo, hi) = (samples[k], samples[k + 1]);
                let (Some(flo), Some(fhi)) = (f(lo), f(hi)) else { continue };
                if flo == 0.0 {
                    found.push(lo);
                    continue;
                }
                if flo * fhi > 0.0 {
                    continue;
                }
                let (mut l, mut h, mut fl) = (lo, hi, flo);
                for _ in 0..80 {
                    let m = 0.5 * (l + h);
                    let Some(fm) = f(m) else { break };
                    if (fm > 0.0) == (fl > 0.0) {
                        l = m;
                        fl = fm;
                    } else {
                        h = m;
                    }
                }
                found.push(0.5 * (l + h));
            }
            found
        }
    }
}

/// How far the segments reach along `d` (a unit direction).
pub(super) fn reach(segments: &[DrawingSegment], d: [f64; 2]) -> f64 {
    let phi = d[1].atan2(d[0]);
    pieces(segments).iter().filter_map(|p| p.support(phi)).map(|(h, _, _)| h).fold(f64::NEG_INFINITY, f64::max)
}

/// The hull's outline counter-clockwise, or `None` when it encloses nothing.
pub(super) fn hull_outline(segments: &[DrawingSegment]) -> Result<Option<Vec<DrawingSegment>>, String> {
    let pieces = pieces(segments);
    let scale = segments.iter().flat_map(|s| [s.start(), s.end()]).fold(0.0f64, |m, p| m.max(p[0].abs()).max(p[1].abs())).max(
        pieces.iter().fold(0.0f64, |m, p| match p {
            Piece::Curve(Curve::Arc { center, radius, .. }) => m.max(center[0].abs() + radius).max(center[1].abs() + radius),
            Piece::Curve(Curve::Ellipse { center, u, v, .. }) => m.max(center[0].abs().max(center[1].abs()) + dot(*u, *u).sqrt() + dot(*v, *v).sqrt()),
            _ => m,
        }),
    );
    let mut angles: Vec<f64> = vec![0.0];
    for (i, a) in pieces.iter().enumerate() {
        if let Piece::Curve(c) = a {
            angles.extend(c.span_ends().into_iter().map(wrap));
        }
        for b in &pieces[i + 1..] {
            angles.extend(events(a, b));
        }
    }
    angles.sort_by(f64::total_cmp);
    angles.dedup_by(|a, b| (*a - *b).abs() <= 1e-13);
    // The furthest-reaching piece over each stretch between events.
    let winner = |phi: f64| -> Option<usize> {
        let mut best: Option<(usize, f64)> = None;
        for (i, p) in pieces.iter().enumerate() {
            if let Some((h, _, _)) = p.support(phi) {
                // A curve is preferred to a point it passes through.
                let better = match best {
                    None => true,
                    Some((j, hb)) => h > hb + 1e-12 * scale.max(1.0) || (h >= hb - 1e-12 * scale.max(1.0) && matches!(p, Piece::Curve(_)) && matches!(pieces[j], Piece::Point(_))),
                };
                if better {
                    best = Some((i, h));
                }
            }
        }
        best.map(|(i, _)| i)
    };
    let mut runs: Vec<(usize, f64, f64)> = Vec::new();
    for k in 0..angles.len() {
        let (lo, hi) = (angles[k], if k + 1 < angles.len() { angles[k + 1] } else { angles[0] + TAU });
        if hi - lo <= 1e-13 {
            continue;
        }
        let Some(w) = winner(0.5 * (lo + hi)) else { continue };
        match runs.last_mut() {
            Some(last) if last.0 == w => last.2 = hi,
            _ => runs.push((w, lo, hi)),
        }
    }
    if runs.len() > 1 && runs[0].0 == runs[runs.len() - 1].0 {
        let last = runs.pop().expect("a run");
        runs[0].1 = last.1 - TAU;
    }
    // Each run's part, and the straight segments between.
    let mut out: Vec<DrawingSegment> = Vec::new();
    let mut first: Option<[f64; 2]> = None;
    let mut at: Option<[f64; 2]> = None;
    // Ends closer than this are one point (outlines computed during the
    // import meet to about 1e-11 of their size).
    let near = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).abs().max((p[1] - q[1]).abs()) <= 1e-9 * scale.max(1.0);
    let join = |out: &mut Vec<DrawingSegment>, at: &mut Option<[f64; 2]>, first: &mut Option<[f64; 2]>, p: [f64; 2]| {
        match *at {
            Some(q) if !near(p, q) => out.push(DrawingSegment::Line { a: q, b: p }),
            None => *first = Some(p),
            _ => {}
        }
    };
    for &(w, lo, hi) in &runs {
        match &pieces[w] {
            Piece::Point(p) => {
                join(&mut out, &mut at, &mut first, *p);
                at = Some(*p);
            }
            Piece::Curve(c) => {
                // Its reach at the run's ends, from within the run.
                let inner = 1e-12 * (hi - lo).max(1.0);
                let s0 = c.reach(lo).or_else(|| c.reach(lo + inner));
                let s1 = c.reach(hi).or_else(|| c.reach(hi - inner));
                let (Some(s0), Some(s1)) = (s0, s1) else {
                    return Err("a curve on the hull could not be followed from one tangent to the next".into());
                };
                let (a, b) = (c.at(s0), c.at(s1));
                join(&mut out, &mut at, &mut first, a);
                let seg = match c {
                    Curve::Arc { center, radius, .. } => DrawingSegment::Arc { center: *center, radius: *radius, a, b: if hi - lo >= TAU - 1e-12 { a } else { b } },
                    Curve::Ellipse { center, u, v, .. } => DrawingSegment::EllipseArc { center: *center, u: *u, v: *v, a, b: if hi - lo >= TAU - 1e-12 { a } else { b } },
                    Curve::Cubic { p } => DrawingSegment::Cubic { p: bezier_part(p, s0, s1) },
                };
                out.push(seg);
                at = Some(if hi - lo >= TAU - 1e-12 { a } else { b });
            }
        }
    }
    if let (Some(q), Some(p)) = (at, first) {
        if !near(p, q) {
            out.push(DrawingSegment::Line { a: q, b: p });
        }
    }
    // Each segment starts exactly where the one before it ends.
    out.retain(|s| !matches!(s, DrawingSegment::Line { a, b } if near(*a, *b)));
    for i in 0..out.len() {
        let end = out[(i + out.len() - 1) % out.len()].end();
        match &mut out[i] {
            DrawingSegment::Line { a, .. } | DrawingSegment::Arc { a, .. } | DrawingSegment::EllipseArc { a, .. } => *a = end,
            DrawingSegment::Cubic { p } => p[0] = end,
        }
    }
    // A hull that encloses nothing makes nothing (a curve always encloses
    // something; straight sides alone may not).
    let straight = out.iter().all(|s| matches!(s, DrawingSegment::Line { .. }));
    let area: f64 = out.iter().map(|s| cross(s.start(), s.end()) / 2.0).sum();
    if out.is_empty() || (straight && !(area > 1e-12 * scale * scale)) {
        return Ok(None);
    }
    Ok(Some(out))
}

