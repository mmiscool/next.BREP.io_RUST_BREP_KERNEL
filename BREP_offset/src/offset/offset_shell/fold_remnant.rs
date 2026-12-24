//! Sewing can identify the ends of a short folded-back path without
//! contracting its lift. At a two-face junction the other wall already
//! has the complete section. Recover its two uses on the regular sheet.
use super::*;
use crate::{NurbsCurve, NurbsSurface, Vec4};

const N: usize = 256;

fn station(i: usize, n: usize) -> f64 {
    0.5 * (1. - (std::f64::consts::PI * i as f64 / n as f64).cos())
}

fn point(edge: &EdgeRecord, co: &CoedgeRecord, t: f64) -> Option<Vec3> {
    let x = if co.forward { t } else { 1. - t };
    edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * x).ok()
}

fn uv(c: &CoedgeRecord, t: f64) -> Option<Vec3> {
    let [lo, hi] = c.pcurve.domain().ok()?;
    c.pcurve.evaluate(lo + t * (hi - lo)).ok()
}

fn lift(s: &NurbsSurface, p: Vec3) -> Option<Vec3> {
    s.evaluate(p.x, p.y).ok()
}

// Interpolate by cubic Hermite spans. Limit each derivative to both
// adjoining secants so neither of the inner controls can overshoot or
// reverse an ordered coordinate.
fn interpolate(y: &[Vec3]) -> Option<NurbsCurve> {
    fn limited(x: f64, y: f64) -> f64 {
        if x.signum() == y.signum() {
            x.signum() * x.abs().min(y.abs())
        } else {
            0.
        }
    }
    let slopes: Vec<_> = (0..N)
        .map(|i| {
            y[i + 1]
                .sub(y[i])
                .scale(1. / (station(i + 1, N) - station(i, N)))
        })
        .collect();
    let derivative = |i: usize| {
        let a = slopes[i.saturating_sub(1)];
        let b = slopes[i.min(N - 1)];
        Vec3::new(limited(a.x, b.x), limited(a.y, b.y), 0.)
    };
    let mut knots = vec![0.; 4];
    let mut poles = vec![Vec4::from_point(y[0], 1.)];
    for i in 0..N {
        let t = station(i + 1, N);
        let h = (t - station(i, N)) / 3.;
        knots.extend([t; 3]);
        poles.push(Vec4::from_point(y[i].add(derivative(i).scale(h)), 1.));
        poles.push(Vec4::from_point(
            y[i + 1].sub(derivative(i + 1).scale(h)),
            1.,
        ));
        poles.push(Vec4::from_point(y[i + 1], 1.));
    }
    knots.push(1.);
    NurbsCurve::new(3, knots, poles).ok()
}

/// The unchanged part of this corner consists of two sides of the
/// parameter rectangle. Prove the replacement simple and disjoint from
/// those sides by the convex hull property and strict order in v.
fn simple(s: &NurbsSurface, rest: [&CoedgeRecord; 2], y: &[Vec3]) -> Option<()> {
    let [u0, u1] = s.domain_u().ok()?;
    let [v0, v1] = s.domain_v().ok()?;
    let left = |x: f64| x == u0 || x == u1;
    let top = |x: f64| x == v0 || x == v1;
    let a = *y.first()?;
    let b = *y.last()?;
    let corner = uv(rest[0], 1.)?;
    if !left(corner.x)
        || !top(corner.y)
        || !left(a.x)
        || !left(b.x)
        || a.x == b.x
        || !((a.y == corner.y && b.x == corner.x) || (b.y == corner.y && a.x == corner.x))
        || uv(rest[0], 0.)?.sub(b).length() != 0.
        || uv(rest[1], 0.)?.sub(corner).length() != 0.
        || uv(rest[1], 1.)?.sub(a).length() != 0.
        || rest.iter().any(|c| c.pcurve.control_points.len() != 2)
    {
        return None;
    }
    let advancing = b.y > a.y;
    for (i, p) in y.iter().enumerate() {
        if !(u0..=u1).contains(&p.x)
            || !(v0..=v1).contains(&p.y)
            || (i != 0 && i + 1 != y.len() && (p.x == corner.x || p.y == corner.y))
            || (i != 0
                && !(if advancing {
                    p.y > y[i - 1].y
                } else {
                    p.y < y[i - 1].y
                }))
        {
            return None;
        }
    }
    Some(())
}

fn recover(
    s: &NurbsSurface,
    c: [&CoedgeRecord; 5],
    edges: [&EdgeRecord; 2],
    mate: [&CoedgeRecord; 2],
    other: &NurbsSurface,
    band: f64,
    weld: f64,
) -> Option<[NurbsCurve; 2]> {
    let [before, fold, after, r0, r1] = c;
    let origin = point(edges[0], before, 1.)?;
    if point(edges[1], after, 0.)?.sub(origin).length() > band {
        return None;
    }
    let dir = point(edges[1], after, 1.)?
        .sub(point(edges[0], before, 0.)?)
        .normalized()
        .ok()?;
    let key = |p: Vec3| dir.dot(p.sub(origin));
    let mut radius = 0f64;
    let mut normals = Vec::new();
    for i in 0..=N {
        let p = uv(fold, station(i, N))?;
        radius = radius.max(lift(s, p)?.sub(origin).length());
        normals.push(s.normal(p.x, p.y).ok()?);
    }
    if !(radius > band && radius < weld) {
        return None;
    }
    // Discard the fold and its immediate neighbourhood. Three radii
    // clear the diameter with one radius in reserve. This is a proposal
    // only. Check the resulting trims against the actual edges below.
    let arm = |co: &CoedgeRecord, end: f64| -> Option<Vec<Vec3>> {
        let endpoint = lift(s, uv(co, end)?)?;
        let mut arm = Vec::new();
        for i in 0..=4 * N {
            let t = station(i, 4 * N);
            let p = uv(co, if end == 0. { 1. - t } else { t })?;
            if lift(s, p)?.sub(endpoint).length() <= 3. * radius {
                break;
            }
            arm.push(p);
        }
        if end == 0. {
            arm.reverse()
        }
        (arm.len() >= 2).then_some(arm)
    };
    let mut path = arm(before, 1.)?;
    let tail = arm(after, 0.)?;
    let p = *path.last()?;
    let q = *tail.first()?;
    let normal = s.normal(p.x, p.y).ok()?;
    if !normals.iter().any(|n| n.dot(normal) < 0.) {
        return None;
    }
    let between = |a: Vec3, b: Vec3, t: f64| a.add(b.sub(a).scale(t));
    for i in 1..N {
        path.push(between(p, q, i as f64 / N as f64));
    }
    path.extend(tail);
    simple(s, [r0, r1], &path)?;
    let keys: Vec<_> = path
        .iter()
        .map(|&x| Some(key(lift(s, x)?)))
        .collect::<Option<_>>()?;
    if !keys.windows(2).all(|w| w[0] < w[1]) {
        return None;
    }
    let mut y = Vec::new();
    for (j, co) in [before, after].into_iter().enumerate() {
        for i in j..=N {
            let x = key(point(edges[j], co, station(i, N))?);
            let k = keys.partition_point(|&v| v < x);
            y.push(if i == 0 {
                path[0]
            } else if i == N && j == 1 {
                *path.last()?
            } else {
                if k == 0 || k >= keys.len() {
                    return None;
                }
                between(
                    path[k - 1],
                    path[k],
                    (x - keys[k - 1]) / (keys[k] - keys[k - 1]),
                )
            });
        }
    }
    simple(s, [r0, r1], &y)?;
    let fit = [interpolate(&y[..=N])?, interpolate(&y[N..])?];
    for (j, co) in [before, after].into_iter().enumerate() {
        for k in 0..N {
            for l in 0..=16 {
                let t = station(k, N) + (station(k + 1, N) - station(k, N)) * l as f64 / 16.;
                let p = fit[j].evaluate(t).ok()?;
                let target = point(edges[j], co, t)?;
                let a = lift(s, p)?;
                let b = lift(other, uv(mate[j], 1. - t)?)?;
                if !(a.sub(target).length() <= band
                    && b.sub(target).length() <= band
                    && a.sub(b).length() <= band
                    && s.normal(p.x, p.y).ok()?.dot(normal) > 0.)
                {
                    return None;
                }
            }
        }
    }
    Some(fit)
}

/// A folded corner has two uncut sides and two sections joined by
/// a face-local placeholder. The neighbouring wall must already have
/// those same sections, with no intervening span.
fn candidate(
    solid: &BrepSolid,
    face: &FaceRecord,
    fold: &EdgeRecord,
    band: f64,
    weld: f64,
) -> Option<(usize, [NurbsCurve; 2])> {
    let [lp] = face.loops.as_slice() else {
        return None;
    };
    let cs = &lp.coedges;
    if cs.len() != 5 {
        return None;
    }
    let k = cs.iter().position(|c| c.edge_id == fold.id)?;
    let c: [_; 5] = std::array::from_fn(|i| &cs[(k + 4 + i) % 5]);
    let vertex = fold.start_vertex_id;
    let find = |co: &CoedgeRecord| {
        solid
            .edges
            .iter()
            .find(|e| e.id == co.edge_id && !e.degenerate)
    };
    let edges = [find(c[0])?, find(c[2])?];
    if edges[0].id == edges[1].id
        || solid
            .edges
            .iter()
            .filter(|e| e.start_vertex_id == vertex || e.end_vertex_id == vertex)
            .count()
            != 3
    {
        return None;
    }
    if (if c[0].forward {
        edges[0].end_vertex_id
    } else {
        edges[0].start_vertex_id
    }) != vertex
        || (if c[2].forward {
            edges[1].start_vertex_id
        } else {
            edges[1].end_vertex_id
        }) != vertex
    {
        return None;
    }
    let mut neighbour = None;
    let mut counts = [0; 3];
    for f in &solid.shells[0].faces {
        for lp in &f.loops {
            for (i, co) in lp.coedges.iter().enumerate() {
                for j in 0..3 {
                    if co.edge_id == c[j].edge_id {
                        counts[j] += 1;
                    }
                }
                if f.id == face.id || co.edge_id != edges[1].id || co.forward == c[2].forward {
                    continue;
                }
                let next = &lp.coedges[(i + 1) % lp.coedges.len()];
                if next.edge_id == edges[0].id && next.forward != c[0].forward {
                    neighbour = Some(([next, co], &f.surface));
                }
            }
        }
    }
    if counts != [2, 1, 2] {
        return None;
    }
    let (mate, other) = neighbour?;
    let fit = recover(&face.surface, c, edges, mate, other, band, weld)?;
    Some((k, fit))
}

pub(super) fn reconnect(
    solid: &mut BrepSolid,
    images: &[OffsetShellFaceImageRecord],
    carved: &HashMap<u64, FaceRecord>,
    band: f64,
    weld: f64,
) {
    if solid.shells.len() != 1 || carved.is_empty() {
        return;
    }
    let mut changes = Vec::new();
    for (i, f) in solid.shells[0].faces.iter().enumerate() {
        let Some(image) = images.get(f.id.saturating_sub(1) as usize) else {
            continue;
        };
        if image.role != OffsetFaceRole::Offset || !carved.contains_key(&image.source_face_id) {
            continue;
        }
        for edge in &solid.edges {
            if !edge.degenerate || edge.start_vertex_id != edge.end_vertex_id {
                continue;
            }
            if let Some((k, fit)) = candidate(solid, f, edge, band, weld) {
                changes.push((i, k, edge.id, fit));
                break;
            }
        }
    }

    for (i, k, id, [before, after]) in changes {
        let f = &mut solid.shells[0].faces[i];
        if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
            eprintln!("fold remnant: rejoined face {} at edge {}", f.id, id);
        }
        let cs = &mut f.loops[0].coedges;
        cs[(k + 4) % 5].pcurve = before;
        cs[(k + 1) % 5].pcurve = after;
        cs.remove(k);
        solid.edges.retain(|e| e.id != id);
    }
}
