//! A round of a prism's straight lateral edge whose ball rolls over a tangent chain
//! (`BREP_FILLET_SECTION_ROLLOVER`, default on; `0` restores the refusal), built on the solid directly.
//!
//! Where every face the ball can reach is invariant along the edge (planes along it,
//! and cylinders about axes along it, each running between two planar caps square to
//! the edge), the blend is solved in the section: the ball's centre lies at the
//! radius from one element of each side's tangent chain (a line, or a circle about
//! the cylinder's axis), its feet inside those elements, and the ball clear of every
//! other element of both chains. Where its contact passes the edge's own face onto a
//! tangent round that curves the other way (a convex corner rounded after the concave
//! one beside it on a short step, or the reverse), the reach gate refuses the
//! selection as a rollover the cutter cannot build: a cutter would touch the round
//! along a line, a curved/curved tangent contact the boolean does not take. Here the
//! faces the ball consumes are removed, the two it lands on are cut at its contacts,
//! and its cylinder is put in between them, its arcs spliced into both caps.
//!
//! Anything that is not of this kind returns `None`, and the selection answers as
//! before.
use super::*;
use crate::topology::{CoedgeRecord, LoopRecord, VertexRecord};

pub(super) fn section_rollover_on() -> bool {
    switch!("BREP_FILLET_SECTION_ROLLOVER", true)
}

/// One face of a side's tangent chain, read in the section at the first cap.
#[derive(Clone, Debug)]
struct Element {
    face: usize,
    /// The lateral edge toward the selected edge, and the one away from it.
    near: u64,
    far: u64,
    /// Its cap edges on the first and the second cap.
    caps: [u64; 2],
    /// From the near lateral edge to the far one, in section coordinates.
    a: [f64; 2],
    b: [f64; 2],
    /// `None` for a line; for an arc its centre, radius and a point inside it.
    circle: Option<([f64; 2], f64, [f64; 2])>,
    /// The outward normal (a line's), or +1 / -1 for an arc whose outward normal
    /// points away from / toward its centre.
    normal: [f64; 2],
    bulge: f64,
}

fn sub2(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}
fn dot2(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn cross2(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn len2(a: [f64; 2]) -> f64 {
    dot2(a, a).sqrt()
}
fn add2(a: [f64; 2], b: [f64; 2], s: f64) -> [f64; 2] {
    [a[0] + b[0] * s, a[1] + b[1] * s]
}

/// The circle through three points, or `None` where they are (nearly) in line.
fn circle_through(p: [f64; 2], q: [f64; 2], r: [f64; 2]) -> Option<([f64; 2], f64)> {
    let d = 2.0 * (p[0] * (q[1] - r[1]) + q[0] * (r[1] - p[1]) + r[0] * (p[1] - q[1]));
    let scale = len2(sub2(q, p)).max(len2(sub2(r, p)));
    if d.abs() <= 1e-12 * scale * scale {
        return None;
    }
    let (p2, q2, r2) = (dot2(p, p), dot2(q, q), dot2(r, r));
    let c = [(p2 * (q[1] - r[1]) + q2 * (r[1] - p[1]) + r2 * (p[1] - q[1])) / d, (p2 * (r[0] - q[0]) + q2 * (p[0] - r[0]) + r2 * (q[0] - p[0])) / d];
    Some((c, len2(sub2(p, c))))
}

/// Whether `x` (on the circle) lies on the arc from `a` to `b` through `m`.
fn on_arc(c: [f64; 2], a: [f64; 2], b: [f64; 2], m: [f64; 2], x: [f64; 2], slack: f64) -> bool {
    let angle = |p: [f64; 2]| {
        let d = sub2(p, c);
        d[1].atan2(d[0])
    };
    let tau = std::f64::consts::TAU;
    let wrap = |t: f64| t.rem_euclid(tau);
    let (ta, tm, tb, tx) = (angle(a), angle(m), angle(b), angle(x));
    // Sweep from a toward b, counter-clockwise if that passes m.
    let ccw = wrap(tm - ta) < wrap(tb - ta);
    let (span, at) = if ccw { (wrap(tb - ta), wrap(tx - ta)) } else { (wrap(ta - tb), wrap(ta - tx)) };
    at <= span + slack || at >= tau - slack
}

impl Element {
    /// The ball's foot on the element for centre `c` at distance `r` on side `s`,
    /// and whether it lies inside the element.
    fn foot(&self, c: [f64; 2], r: f64, s: f64, slack: f64) -> Option<[f64; 2]> {
        match self.circle {
            None => {
                let foot = add2(c, self.normal, -s * r);
                let run = sub2(self.b, self.a);
                let f = dot2(sub2(foot, self.a), run) / dot2(run, run);
                (f >= -slack && f <= 1.0 + slack).then_some(foot)
            }
            Some((centre, radius, mid)) => {
                let d = sub2(c, centre);
                let rho = len2(d);
                if rho <= 0.0 {
                    return None;
                }
                let foot = add2(centre, d, radius / rho);
                on_arc(centre, self.a, self.b, mid, foot, slack / radius.max(1e-12)).then_some(foot)
            }
        }
    }

    /// The distance from `x` to the element (its bounded extent).
    fn distance(&self, x: [f64; 2]) -> f64 {
        match self.circle {
            None => {
                let run = sub2(self.b, self.a);
                let f = (dot2(sub2(x, self.a), run) / dot2(run, run)).clamp(0.0, 1.0);
                len2(sub2(x, add2(self.a, run, f)))
            }
            Some((centre, radius, mid)) => {
                let d = sub2(x, centre);
                let rho = len2(d);
                if rho > 0.0 && on_arc(centre, self.a, self.b, mid, add2(centre, d, radius / rho), 0.0) {
                    (rho - radius).abs()
                } else {
                    len2(sub2(x, self.a)).min(len2(sub2(x, self.b)))
                }
            }
        }
    }
}

/// Candidate centres: the points at distance `r` on side `s` from both elements'
/// carriers (lines offset along their normals, circles grown or shrunk).
fn centres(p: &Element, q: &Element, r: f64, s: f64) -> Vec<[f64; 2]> {
    // A carrier as a line (point, unit normal, offset) or a circle (centre, radius).
    enum Locus {
        Line([f64; 2], [f64; 2]),
        Circle([f64; 2], f64),
    }
    let locus = |e: &Element| match e.circle {
        None => Some(Locus::Line(add2(e.a, e.normal, s * r), e.normal)),
        Some((centre, radius, _)) => {
            let grown = radius + s * r * e.bulge;
            (grown > 0.0).then_some(Locus::Circle(centre, grown))
        }
    };
    let (Some(lp), Some(lq)) = (locus(p), locus(q)) else {
        return Vec::new();
    };
    let line_circle = |at: [f64; 2], n: [f64; 2], c: [f64; 2], rho: f64| -> Vec<[f64; 2]> {
        let t = [-n[1], n[0]];
        let off = sub2(at, c);
        // |off + t·λ| = rho
        let (b, cc) = (dot2(off, t), dot2(off, off) - rho * rho);
        let disc = b * b - cc;
        if disc < 0.0 {
            return Vec::new();
        }
        let root = disc.sqrt();
        vec![add2(at, t, -b - root), add2(at, t, -b + root)]
    };
    match (lp, lq) {
        (Locus::Line(a1, n1), Locus::Line(a2, n2)) => {
            let det = cross2(n1, n2);
            if det.abs() < 1e-12 {
                return Vec::new();
            }
            let (d1, d2) = (dot2(a1, n1), dot2(a2, n2));
            vec![[(d1 * n2[1] - d2 * n1[1]) / det, (n1[0] * d2 - n2[0] * d1) / det]]
        }
        (Locus::Line(a, n), Locus::Circle(c, rho)) | (Locus::Circle(c, rho), Locus::Line(a, n)) => line_circle(a, n, c, rho),
        (Locus::Circle(c1, r1), Locus::Circle(c2, r2)) => {
            let d = sub2(c2, c1);
            let dist = len2(d);
            if dist <= 0.0 || dist > r1 + r2 || dist < (r1 - r2).abs() {
                return Vec::new();
            }
            let a = (r1 * r1 - r2 * r2 + dist * dist) / (2.0 * dist);
            let h = (r1 * r1 - a * a).max(0.0).sqrt();
            let base = add2(c1, d, a / dist);
            let perp = [-d[1] / dist, d[0] / dist];
            vec![add2(base, perp, h), add2(base, perp, -h)]
        }
    }
}

/// The face's index in the shell, its only loop's coedges, and the other face at an edge.
fn faces_of(solid: &BrepSolid, edge_id: u64) -> Vec<usize> {
    solid.shells[0]
        .faces
        .iter()
        .enumerate()
        .filter(|(_, f)| f.loops.iter().any(|l| l.coedges.iter().any(|c| c.edge_id == edge_id)))
        .map(|(i, _)| i)
        .collect()
}

/// The outward normal of a face at a point on it.
fn outward(face: &FaceRecord, x: Vec3) -> Option<Vec3> {
    let q = crate::project_point_to_surface(&face.surface, x).ok()?;
    let d = face.surface.derivatives(q.u, q.v, 1).ok()?;
    let n = d[1][0].cross(d[0][1]).normalized().ok()?;
    Some(if face.same_sense { n } else { n.scale(-1.0) })
}

/// The pcurve of `curve` on `face` at the curve's own parameter: mapped control by control
/// on a plane, read point by point and interpolated on any other face.
fn pcurve_on(face: &FaceRecord, curve: &NurbsCurve, forward: bool) -> Option<NurbsCurve> {
    let mapped = if super::g2_prism::planar_normal(face).is_some() {
        super::g2_prism::mapped_on_plane(face, curve)?
    } else {
        let [d0, d1] = curve.domain().ok()?;
        let samples = 32;
        let params: Vec<f64> = (0..=samples).map(|k| d0 + (d1 - d0) * k as f64 / samples as f64).collect();
        let mut points = Vec::with_capacity(params.len());
        for &t in &params {
            let q = crate::project_point_to_surface(&face.surface, curve.evaluate(t).ok()?).ok()?;
            points.push(Vec3::new(q.u, q.v, 0.0));
        }
        crate::interpolate_curve(&points, 3, &params).ok()?
    };
    if forward { Some(mapped) } else { mapped.reversed().ok() }
}

pub(super) fn build(solid: &BrepSolid, edge_id: u64, r: f64, name: Option<&str>) -> Option<BrepSolid> {
    build_section(solid, edge_id, r, name, Mode::Rollover)
}

#[path = "tangent_groove.rs"]
pub(super) mod tangent_groove;

enum Mode {
    Rollover,
    Groove,
}

fn build_section(solid: &BrepSolid, edge_id: u64, r: f64, name: Option<&str>, mode: Mode) -> Option<BrepSolid> {
    if solid.shells.len() != 1 || !(r > 0.0) {
        return None;
    }
    let edge = solid.edges.iter().find(|x| x.id == edge_id)?.clone();
    if edge.curve.degree != 1 || edge.curve.control_points.len() != 2 {
        return None;
    }
    let (p0, p1) = (edge.curve.evaluate(edge.t0).ok()?, edge.curve.evaluate(edge.t1).ok()?);
    let length = p1.sub(p0).length();
    let e = p1.sub(p0).normalized().ok()?;
    let tol = 1e-9 * (1.0 + length + p0.length());
    let bx = e.perpendicular().ok()?;
    let by = e.cross(bx);
    let to2 = |x: Vec3| [x.sub(p0).dot(bx), x.sub(p0).dot(by)];
    let level = |x: Vec3| x.sub(p0).dot(e);
    let at = |q: [f64; 2], h: f64| p0.add(bx.scale(q[0])).add(by.scale(q[1])).add(e.scale(h));
    let faces = &solid.shells[0].faces;
    let point = |id: u64| solid.vertices.iter().find(|v| v.id == id).map(|v| v.point);
    let edge_of = |id: u64| solid.edges.iter().find(|x| x.id == id);
    // A lateral edge: straight along e from the first cap's level to the second's.
    let lateral = |x: &EdgeRecord| -> bool {
        let (Some(a), Some(b)) = (point(x.start_vertex_id), point(x.end_vertex_id)) else {
            return false;
        };
        let along = b.sub(a);
        x.curve.degree == 1 && x.curve.control_points.len() == 2 && along.cross(e).length() <= tol * 10.0 && (along.length() - length).abs() <= tol * 10.0
    };
    // The cap a vertex lies on: 0 at the edge's start's level, 1 at its end's.
    let cap_of = |id: u64| -> Option<usize> {
        let h = level(point(id)?);
        if h.abs() <= tol * 10.0 {
            Some(0)
        } else if (h - length).abs() <= tol * 10.0 {
            Some(1)
        } else {
            None
        }
    };
    let at_cap0 = |x: &EdgeRecord| -> Option<Vec3> { [x.start_vertex_id, x.end_vertex_id].into_iter().find(|&v| cap_of(v) == Some(0)).and_then(point) };
    // Read one face of a chain, entered across its lateral edge `near`.
    let read = |fi: usize, near: u64| -> Option<Element> {
        let face = &faces[fi];
        if face.loops.len() != 1 || face.loops[0].coedges.len() != 4 {
            return None;
        }
        let ids: Vec<u64> = face.loops[0].coedges.iter().map(|c| c.edge_id).collect();
        let records: Vec<&EdgeRecord> = ids.iter().map(|&id| edge_of(id)).collect::<Option<_>>()?;
        let laterals: Vec<&EdgeRecord> = records.iter().copied().filter(|x| lateral(x)).collect();
        if laterals.len() != 2 || !laterals.iter().any(|x| x.id == near) {
            return None;
        }
        let far = laterals.iter().find(|x| x.id != near)?.id;
        let mut caps = [0u64; 2];
        for x in records.iter().filter(|x| !lateral(x)) {
            let (Some(ca), Some(cb)) = (cap_of(x.start_vertex_id), cap_of(x.end_vertex_id)) else {
                return None;
            };
            if ca != cb {
                return None;
            }
            caps[ca] = x.id;
        }
        if caps[0] == 0 || caps[1] == 0 {
            return None;
        }
        let (cap0, cap1) = (edge_of(caps[0])?, edge_of(caps[1])?);
        let a = to2(at_cap0(edge_of(near)?)?);
        let b = to2(at_cap0(edge_of(far)?)?);
        let [d0, d1] = [cap0.t0, cap0.t1];
        let mid3 = cap0.curve.evaluate(0.5 * (d0 + d1)).ok()?;
        // The second cap's edge is the first's carried along e (the face is an extrusion).
        for k in 0..=4 {
            let x = cap0.curve.evaluate(d0 + (d1 - d0) * k as f64 / 4.0).ok()?;
            let carried = x.add(e.scale(length));
            let q = crate::project_point_to_curve(&cap1.curve, carried).ok()?;
            if q.distance > tol * 100.0 {
                return None;
            }
            // and the face holds the segment between them
            let s = crate::project_point_to_surface(&face.surface, x.add(e.scale(0.5 * length))).ok()?;
            if s.distance > tol * 100.0 {
                return None;
            }
        }
        let n3 = outward(face, mid3.add(e.scale(0.5 * length)))?;
        let normal = [n3.dot(bx), n3.dot(by)];
        let m = to2(mid3);
        let circle = if cap0.curve.degree == 1 {
            None
        } else {
            let (c, radius) = circle_through(a, m, b)?;
            for k in 1..8 {
                let x = to2(cap0.curve.evaluate(d0 + (d1 - d0) * k as f64 / 8.0).ok()?);
                if (len2(sub2(x, c)) - radius).abs() > tol * 100.0 {
                    return None;
                }
            }
            Some((c, radius, m))
        };
        let bulge = match circle {
            Some((c, _, _)) => dot2(normal, sub2(m, c)).signum(),
            None => 0.0,
        };
        Some(Element { face: fi, near, far, caps, a, b, circle, normal, bulge })
    };
    let starts = faces_of(solid, edge_id);
    if starts.len() != 2 {
        return None;
    }
    // Each side's chain: across tangent lateral edges, at most a few faces.
    let mut chains: Vec<Vec<Element>> = Vec::new();
    for (k, &start) in starts.iter().enumerate() {
        let mut chain = vec![read(start, edge_id)?];
        while chain.len() < 6 {
            let last = chain.last()?.clone();
            let next: Vec<usize> = faces_of(solid, last.far).into_iter().filter(|&f| f != last.face).collect();
            let [next] = next[..] else { break };
            if next == starts[1 - k] || chain.iter().any(|x| x.face == next) {
                break;
            }
            let Some(element) = read(next, last.far) else { break };
            // Tangent across the lateral edge: the two normals agree there.
            let joint = at_cap0(edge_of(last.far)?)?.add(e.scale(0.5 * length));
            let (n1, n2) = (outward(&faces[last.face], joint)?, outward(&faces[next], joint)?);
            if n1.dot(n2) < 1.0 - 1e-9 {
                break;
            }
            chain.push(element);
        }
        chains.push(chain);
    }
    // The ball's side: inside the material at a convex edge, outside at a concave one.
    let corner = [0.0, 0.0];
    let (fa, fb) = (&chains[0][0], &chains[1][0]);
    let into_b = sub2(fb.b, corner);
    let groove = match mode {
        Mode::Rollover => None,
        Mode::Groove => Some(tangent_groove::centre(fa, fb, r)?),
    };
    let convex = groove.is_some() || dot2(into_b, fa.normal) < 0.0;
    let s = if convex { -1.0 } else { 1.0 };
    let slack = 1e-9;
    // A tangent groove has a proved centre on the two original faces.
    // For rollover seek every clear centre one face past the edge's own: on the
    // tangent neighbour of one side, the other side's own face. One such centre, or
    // the selection is not of this kind.
    let mut found: Vec<(usize, usize, [f64; 2], [f64; 2], [f64; 2])> = Vec::new();
    let pairs: &[(usize, usize)] = if groove.is_some() { &[(0, 0)] } else { &[(1, 0), (0, 1)] };
    for &(i, j) in pairs {
        if i >= chains[0].len() || j >= chains[1].len() {
            continue;
        }
        let candidates = match groove {
            Some(c) => vec![c],
            None => centres(&chains[0][i], &chains[1][j], r, s),
        };
        for c in candidates {
            let (Some(foot_a), Some(foot_b)) = (chains[0][i].foot(c, r, s, slack), chains[1][j].foot(c, r, s, slack)) else {
                continue;
            };
            if chains.iter().flatten().all(|x| x.distance(c) >= r * (1.0 - 1e-7)) && !found.iter().any(|f| len2(sub2(f.2, c)) <= 1e-9 * (1.0 + r)) {
                found.push((i, j, c, foot_a, foot_b));
            }
        }
    }
    let [(i, j, c, foot_a, foot_b)] = found[..] else {
        return None;
    };
    let (ea, eb) = (chains[0][i].clone(), chains[1][j].clone());
    let consumed: Vec<usize> = chains[0][..i].iter().chain(&chains[1][..j]).map(|x| x.face).collect();
    let removed_laterals: Vec<u64> = std::iter::once(edge_id).chain(chains[0][..i].iter().map(|x| x.far)).chain(chains[1][..j].iter().map(|x| x.far)).collect();
    let removed_caps: Vec<u64> = chains[0][..i].iter().chain(&chains[1][..j]).flat_map(|x| x.caps).collect();
    // The caps: the faces across the trimmed faces' cap edges, planes square to e.
    let mut cap_faces = [0usize; 2];
    for k in 0..2 {
        let holders: Vec<usize> = faces_of(solid, ea.caps[k]).into_iter().filter(|&f| f != ea.face).collect();
        let [holder] = holders[..] else { return None };
        if !faces_of(solid, eb.caps[k]).contains(&holder) {
            return None;
        }
        let n = super::g2_prism::planar_normal(&faces[holder])?;
        if n.cross(e).length() > 1e-9 || faces[holder].loops.len() != 1 {
            return None;
        }
        cap_faces[k] = holder;
    }
    if cap_faces[0] == cap_faces[1] || consumed.iter().any(|f| cap_faces.contains(f)) {
        return None;
    }
    // The ball clear of every edge of the cap's outline, not only the two chains: an
    // edge that crosses the blend's arc would be cut by it.
    for co in &faces[cap_faces[0]].loops[0].coedges {
        let x = edge_of(co.edge_id)?;
        for k in 0..=32 {
            let q = to2(x.curve.evaluate(x.t0 + (x.t1 - x.t0) * k as f64 / 32.0).ok()?);
            if len2(sub2(q, c)) < r * (1.0 - 1e-7) {
                return None;
            }
        }
    }
    // The blend's arc, from the foot on the first side to the one on the second,
    // bulging toward the corner it replaces.
    let (x_dir2, q_dir2) = (sub2(foot_a, c), sub2(foot_b, c));
    let x_axis = bx.scale(x_dir2[0]).add(by.scale(x_dir2[1])).normalized().ok()?;
    let toward_corner = sub2(corner, c);
    let mut y_axis = e.cross(x_axis);
    let mut sweep = 0.0;
    for flip in [false, true] {
        let y = if flip { y_axis.scale(-1.0) } else { y_axis };
        let y2 = [y.dot(bx), y.dot(by)];
        let x2 = [x_axis.dot(bx), x_axis.dot(by)];
        let theta = dot2(q_dir2, y2).atan2(dot2(q_dir2, x2)).rem_euclid(std::f64::consts::TAU);
        let mid = [x2[0] * (0.5 * theta).cos() + y2[0] * (0.5 * theta).sin(), x2[1] * (0.5 * theta).cos() + y2[1] * (0.5 * theta).sin()];
        if dot2(mid, toward_corner) > 0.0 && theta > 1e-6 && theta < std::f64::consts::PI {
            y_axis = y;
            sweep = theta;
            break;
        }
    }
    if sweep == 0.0 {
        return None;
    }
    let section = crate::make_arc(at(c, 0.0), x_axis, y_axis, r, 0.0, sweep).ok()?;
    let arc1 = crate::make_arc(at(c, length), x_axis, y_axis, r, 0.0, sweep).ok()?;
    let margin = 0.02 * length;
    let (lo, hi) = (-margin, length + margin);
    let net: Vec<Vec<crate::Vec4>> = section
        .control_points
        .iter()
        .map(|cp| {
            let x = cp.point().unwrap_or(p0);
            vec![crate::Vec4::from_point(x.add(e.scale(lo)), cp.w), crate::Vec4::from_point(x.add(e.scale(hi)), cp.w)]
        })
        .collect();
    let carrier = crate::NurbsSurface::new(section.degree, 1, section.knots.clone(), vec![0.0, 0.0, 1.0, 1.0], net).ok()?;
    let v_at = |h: f64| (h - lo) / (hi - lo);

    let mut result = solid.clone();
    let mut next = result
        .vertices
        .iter()
        .map(|v| v.id)
        .chain(result.edges.iter().map(|x| x.id))
        .chain(result.shells.iter().flat_map(|s| s.faces.iter()).flat_map(|f| std::iter::once(f.id).chain(f.loops.iter().flat_map(|l| std::iter::once(l.id).chain(l.coedges.iter().map(|c| c.id))))))
        .max()
        .unwrap_or(0)
        + 1;
    let mut id = || {
        next += 1;
        next
    };
    // The four contacts: [side][cap].
    let feet = [foot_a, foot_b];
    let mut contact = [[0u64; 2]; 2];
    for side in 0..2 {
        for k in 0..2 {
            let v = id();
            result.vertices.push(VertexRecord { id: v, point: at(feet[side], if k == 0 { 0.0 } else { length }) });
            contact[side][k] = v;
        }
    }
    // The two contact lines, first cap to second.
    let mut line = [0u64; 2];
    for side in 0..2 {
        let x = id();
        result.edges.push(EdgeRecord { id: x, curve: crate::make_line(at(feet[side], 0.0), at(feet[side], length)).ok()?, t0: 0.0, t1: 1.0, start_vertex_id: contact[side][0], end_vertex_id: contact[side][1], degenerate: false, name: None });
        line[side] = x;
    }
    // The arcs on the caps, first side to second.
    let mut arc = [0u64; 2];
    for (k, curve) in [section.clone(), arc1].into_iter().enumerate() {
        let x = id();
        result.edges.push(EdgeRecord { id: x, curve, t0: 0.0, t1: 1.0, start_vertex_id: contact[0][k], end_vertex_id: contact[1][k], degenerate: false, name: None });
        arc[k] = x;
    }
    // The landed faces' cap edges, cut back to the contacts at their near ends.
    for (side, element) in [&ea, &eb].into_iter().enumerate() {
        let near = edge_of(element.near)?;
        for k in 0..2 {
            let near_vertex = [near.start_vertex_id, near.end_vertex_id].into_iter().find(|&v| cap_of(v) == Some(k))?;
            let record = result.edges.iter_mut().find(|x| x.id == element.caps[k])?;
            let foot = at(feet[side], if k == 0 { 0.0 } else { length });
            let t = crate::project_point_to_curve(&record.curve, foot).ok()?;
            if t.distance > tol * 1e3 {
                return None;
            }
            if record.start_vertex_id == near_vertex {
                record.start_vertex_id = contact[side][k];
                record.t0 = t.u;
            } else if record.end_vertex_id == near_vertex {
                record.end_vertex_id = contact[side][k];
                record.t1 = t.u;
            } else {
                return None;
            }
            if !(record.t1 > record.t0) {
                return None;
            }
            let sub = crate::edge_subcurve::edge_subcurve(record).ok()?;
            let [d0, d1] = sub.domain().ok()?;
            record.curve = sub;
            record.t0 = d0;
            record.t1 = d1;
        }
    }
    let gone_vertices: Vec<u64> = removed_laterals.iter().filter_map(|&x| edge_of(x)).flat_map(|x| [x.start_vertex_id, x.end_vertex_id]).collect();
    result.edges.retain(|x| !removed_laterals.contains(&x.id) && !removed_caps.contains(&x.id) && ![ea.near, eb.near].contains(&x.id));
    result.vertices.retain(|v| !gone_vertices.contains(&v.id));
    let snapshot = result.clone();
    let record = |x: u64| snapshot.edges.iter().find(|r| r.id == x).cloned();
    let walked = |x: &EdgeRecord, forward: bool| if forward { (x.start_vertex_id, x.end_vertex_id) } else { (x.end_vertex_id, x.start_vertex_id) };
    let mut blend_uses: Vec<(u64, bool)> = Vec::new();
    // The landed faces: the near lateral edge becomes the contact line.
    for (side, element) in [&ea, &eb].into_iter().enumerate() {
        let face = faces[element.face].clone();
        let mut coedges = Vec::new();
        for co in &face.loops[0].coedges {
            if element.caps.contains(&co.edge_id) {
                let pcurve = pcurve_on(&face, &record(co.edge_id)?.curve, co.forward)?;
                coedges.push(CoedgeRecord { pcurve, ..co.clone() });
                continue;
            }
            if co.edge_id != element.near {
                coedges.push(co.clone());
                continue;
            }
            let old = edge_of(element.near)?;
            let from = walked(old, co.forward).0;
            let forward = cap_of(from)? == 0;
            let (a3, b3) = (at(feet[side], 0.0), at(feet[side], length));
            let (s3, t3) = if forward { (a3, b3) } else { (b3, a3) };
            let (ps, pt) = (crate::project_point_to_surface(&face.surface, s3).ok()?, crate::project_point_to_surface(&face.surface, t3).ok()?);
            if ps.distance > tol * 1e3 || pt.distance > tol * 1e3 {
                return None;
            }
            let pcurve = make_line(Vec3::new(ps.u, ps.v, 0.0), Vec3::new(pt.u, pt.v, 0.0)).ok()?;
            coedges.push(CoedgeRecord { id: id(), edge_id: line[side], forward, pcurve });
            blend_uses.push((line[side], forward));
        }
        let fi = element.face;
        let target = result.shells[0].faces.iter_mut().find(|f| f.id == faces[fi].id)?;
        target.loops[0].coedges = coedges;
    }
    // The caps: the consumed run of cap edges becomes the arc.
    for k in 0..2 {
        let face = faces[cap_faces[k]].clone();
        let ring = &face.loops[0].coedges;
        let mut kept = Vec::new();
        for co in ring.iter().filter(|co| !removed_caps.contains(&co.edge_id)) {
            if co.edge_id == ea.caps[k] || co.edge_id == eb.caps[k] {
                let pcurve = pcurve_on(&face, &record(co.edge_id)?.curve, co.forward)?;
                kept.push(CoedgeRecord { pcurve, ..co.clone() });
            } else {
                kept.push(co.clone());
            }
        }
        let n = kept.len();
        let mut coedges = Vec::with_capacity(n + 1);
        let mut placed = false;
        for (index, co) in kept.iter().enumerate() {
            coedges.push(co.clone());
            let following = &kept[(index + 1) % n];
            let pair = [co.edge_id, following.edge_id];
            if !placed && pair.contains(&ea.caps[k]) && pair.contains(&eb.caps[k]) {
                let here = walked(&record(co.edge_id)?, co.forward).1;
                let forward = here == contact[0][k];
                if !forward && here != contact[1][k] {
                    return None;
                }
                let curve = record(arc[k])?.curve;
                let mapped = super::g2_prism::mapped_on_plane(&face, &curve)?;
                let pcurve = if forward { mapped } else { mapped.reversed().ok()? };
                coedges.push(CoedgeRecord { id: id(), edge_id: arc[k], forward, pcurve });
                blend_uses.push((arc[k], forward));
                placed = true;
            }
        }
        if !placed {
            return None;
        }
        let target = result.shells[0].faces.iter_mut().find(|f| f.id == face.id)?;
        target.loops[0].coedges = coedges;
    }
    let consumed_ids: Vec<u64> = consumed.iter().map(|&f| faces[f].id).collect();
    result.shells[0].faces.retain(|f| !consumed_ids.contains(&f.id));
    if blend_uses.len() != 4 {
        return None;
    }
    // The blend face: each new edge walked against its neighbour, chained.
    let mut pieces: Vec<(u64, bool, NurbsCurve, u64, u64)> = Vec::new();
    for &(x, neighbour_forward) in &blend_uses {
        let forward = !neighbour_forward;
        let rec = record(x)?;
        let (from, to) = walked(&rec, forward);
        let (a, b) = if let Some(side) = line.iter().position(|&l| l == x) {
            let u = side as f64;
            ([u, v_at(0.0)], [u, v_at(length)])
        } else {
            let k = arc.iter().position(|&l| l == x)?;
            let v = v_at(if k == 0 { 0.0 } else { length });
            ([0.0, v], [1.0, v])
        };
        let (a, b) = if forward { (a, b) } else { (b, a) };
        pieces.push((x, forward, make_line(Vec3::new(a[0], a[1], 0.0), Vec3::new(b[0], b[1], 0.0)).ok()?, from, to));
    }
    let mut chain = vec![pieces.remove(0)];
    while !pieces.is_empty() {
        let last_to = chain.last()?.4;
        let at_next = pieces.iter().position(|p| p.3 == last_to)?;
        chain.push(pieces.remove(at_next));
    }
    if chain.last()?.4 != chain[0].3 {
        return None;
    }
    let mut winding = 0.0f64;
    for (_, _, pcurve, _, _) in &chain {
        let (a, b) = (pcurve.evaluate(0.0).ok()?, pcurve.evaluate(1.0).ok()?);
        winding += a.x * b.y - b.x * a.y;
    }
    let same_sense = winding > 0.0;
    // The carrier's normal must point out of the material: toward the corner for a
    // convex edge's ball (inside), away from the ball's centre in both cases where
    // the ball is inside, toward it where outside.
    let d = carrier.derivatives(0.5, v_at(0.5 * length), 1).ok()?;
    let normal = d[1][0].cross(d[0][1]);
    let mid = carrier.evaluate(0.5, v_at(0.5 * length)).ok()?;
    let from_centre = mid.sub(at(c, 0.5 * length));
    let out = if convex { from_centre } else { from_centre.scale(-1.0) };
    if (normal.dot(out) > 0.0) != same_sense {
        return None;
    }
    let coedges = chain.into_iter().map(|(x, forward, pcurve, _, _)| CoedgeRecord { id: id(), edge_id: x, forward, pcurve }).collect();
    let (face_id, loop_id) = (id(), id());
    result.shells[0].faces.push(FaceRecord { id: face_id, surface: carrier, same_sense, loops: vec![LoopRecord { id: loop_id, coedges }], name: name.map(str::to_string) });
    result.mass_properties_cache = Default::default();
    if result.validate().iter().any(|issue| issue.severity == "error") {
        return None;
    }
    if brep_geometry::env_read::var_os("BREP_DEBUG_SECTION_ROLLOVER").is_some() {
        eprintln!("section rollover: edge {edge_id} r {r} lands {i},{j} convex {convex} volume {:.9}", crate::solid_mass_properties(&result).map(|m| m.volume).unwrap_or(f64::NAN));
    }
    Some(result)
}
