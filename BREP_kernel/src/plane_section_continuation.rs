//! Reintegrate a closed cap on the adjoining side surfaces. The cap
//! supplies the order of the arcs and a local parameter, never the area.
use super::{BrepSolid, CoedgeRecord, FaceRecord, Vec3, GAUSS_W, GAUSS_X};

struct Arc<'a> {
    cap: &'a FaceRecord,
    edge: &'a CoedgeRecord,
    side: &'a FaceRecord,
    mate: &'a CoedgeRecord,
    origin: Vec3,
    unit: Vec3,
    eps: f64,
    ends: [Vec3; 2],
}

impl Arc<'_> {
    // An arc that reaches a side boundary ends on the boundary's plane
    // pierce. Move the seed onto that pierce before taking normal sections
    // so that the transverse solve stays in the surface domain.
    fn anchor(&self, first: bool, reach: f64) -> Option<Vec3> {
        let endpoint = |r: [f64; 2], at_start: bool| r[usize::from(!at_start)];
        let curve = &self.edge.pcurve;
        let q = curve.evaluate(endpoint(curve.domain().ok()?, first)).ok()?;
        let seed = self.cap.surface.evaluate(q.x, q.y).ok()?;
        let mate = &self.mate.pcurve;
        let uv = mate
            .evaluate(endpoint(
                mate.domain().ok()?,
                first == (self.mate.forward == self.edge.forward),
            ))
            .ok()?;
        let surface = &self.side.surface;
        let us = surface.domain_u().ok()?;
        let vs = surface.domain_v().ok()?;
        let mut shift: Option<Vec3> = None;
        for (lock_u, bound) in [(true, us[0]), (true, us[1]), (false, vs[0]), (false, vs[1])] {
            let (mut t, [low, high]) = if lock_u { (uv.y, vs) } else { (uv.x, us) };
            for _ in 0..8 {
                let (u, v) = if lock_u { (bound, t) } else { (t, bound) };
                let jet = surface.derivatives_small(u, v, 1).ok()?;
                let x = jet[0][0];
                if x.sub(seed).length() > reach {
                    break;
                }
                let f = x.sub(self.origin).dot(self.unit);
                if f.abs() <= self.eps {
                    // Both ends of a periodic domain may name one pierce.
                    if shift.is_some_and(|p| p.sub(x.sub(seed)).length() > self.eps) {
                        return None;
                    }
                    shift = Some(x.sub(seed));
                    break;
                }
                let slope = if lock_u { jet[0][1] } else { jet[1][0] };
                t -= f / slope.dot(self.unit);
                if !(low <= t && t <= high) {
                    break;
                }
            }
        }
        shift
    }

    // Take a normal section through the seed p(t). Solve the two planes
    // n.(x-o) = 0 and p'.(x-p) = 0 on the original side surface.
    fn point(&self, t: f64) -> Option<(Vec3, Vec3)> {
        let curve = &self.edge.pcurve;
        let [a, b] = curve.domain().ok()?;
        let [lo, hi] = self.mate.pcurve.domain().ok()?;
        let (l, h) = if self.edge.forward == self.mate.forward {
            (lo, hi)
        } else {
            (hi, lo)
        };
        let mut uv = self.mate.pcurve.evaluate(l + (h - l) * ((t - a) / (b - a))).ok()?;
        let [q, d, dd] = curve.derivatives_small(t, 2).ok()?;
        let j = self.cap.surface.derivatives_small(q.x, q.y, 2).ok()?;
        let lift = |s: Vec3| j[1][0].scale(s.x).add(j[0][1].scale(s.y));
        let correction = self.ends[1].sub(self.ends[0]).scale(1. / (b - a));
        let p = j[0][0].add(self.ends[0]).add(correction.scale(t - a));
        let v = lift(d).add(correction);
        let speed = v.length();
        let tangent = v.normalized().ok()?;
        let acc = lift(dd)
            .add(j[2][0].scale(d.x * d.x))
            .add(j[1][1].scale(2. * d.x * d.y))
            .add(j[0][2].scale(d.y * d.y));
        let surface = &self.side.surface;
        let [u0, u1] = surface.domain_u().ok()?;
        let [v0, v1] = surface.domain_v().ok()?;
        for _ in 0..8 {
            let jet = surface.derivatives_small(uv.x, uv.y, 1).ok()?;
            let (x, du, dv) = (jet[0][0], jet[1][0], jet[0][1]);
            let f = x.sub(self.origin).dot(self.unit);
            let g = x.sub(p).dot(tangent);
            let (fu, fv) = (du.dot(self.unit), dv.dot(self.unit));
            let (gu, gv) = (du.dot(tangent), dv.dot(tangent));
            let det = fu * gv - fv * gu;
            if !(det.abs() > f64::EPSILON.sqrt() * du.length() * dv.length()) {
                return None;
            }
            if f.hypot(g) <= self.eps {
                // Differentiate both constraints to obtain dx/dt.
                let slope = speed - x.sub(p).dot(acc) / speed;
                if !(slope > 0.) {
                    return None;
                }
                let dx = dv.scale(fu).sub(du.scale(fv)).scale(slope / det);
                return Some((x.sub(self.origin), dx));
            }
            uv.x = (uv.x + (fv * g - gv * f) / det).clamp(u0, u1);
            uv.y = (uv.y + (gu * f - fu * g) / det).clamp(v0, v1);
        }
        None
    }

    fn integral(&self, pieces: usize) -> Option<f64> {
        let mut sum = 0.;
        let curve = &self.edge.pcurve;
        let [a, b] = curve.domain().ok()?;
        for pair in curve.knots.windows(2) {
            let low = pair[0].max(a);
            let high = pair[1].min(b);
            if low >= high {
                continue;
            }
            let half = (high - low) / (2 * pieces) as f64;
            for k in 0..pieces {
                for (&z, w) in GAUSS_X.iter().zip(GAUSS_W) {
                    let (x, dx) = self.point(low + (2. * k as f64 + 1. + z) * half)?;
                    sum += w * half * x.cross(dx).dot(self.unit);
                }
            }
        }
        Some(if self.edge.forward { 0.5 * sum } else { -0.5 * sum })
    }
}

pub(super) fn area(
    source: &BrepSolid,
    piece: &BrepSolid,
    caps: &[usize],
    origin: Vec3,
    normal: Vec3,
    expected: f64,
) -> Option<f64> {
    let unit = normal.normalized().ok()?;
    let faces: Vec<_> = piece.shells.iter().flat_map(|s| &s.faces).collect();
    let mut sides = rustc_hash::FxHashMap::default();
    for (index, side) in faces.iter().enumerate() {
        if !caps.contains(&index) {
            for m in side.loops.iter().flat_map(|l| &l.coedges) {
                sides.insert(m.edge_id, (*side, m));
            }
        }
    }
    // Only resolve a side endpoint within the source resolution (A.1).
    // The two independently refined ends must meet to roundoff, not
    // merely to that resolution.
    let scale = brep_topology::Resolution::of(&[source])?;
    let eps = 512. * f64::EPSILON * (scale.magnitude + scale.diagonal);
    if !(expected > 0. && eps < scale.r) {
        return None;
    }
    let point = source.vertices.first()?.point;
    let origin = point.sub(unit.scale(point.sub(origin).dot(unit)));
    let mut coarse = 0.;
    let mut fine = 0.;
    for &i in caps {
        let cap = faces[i];
        for ring in &cap.loops {
            let mut first = None;
            let mut last: Option<Vec3> = None;
            for edge in &ring.coedges {
                let &(side, mate) = sides.get(&edge.edge_id)?;
                let mut arc = Arc {
                    cap,
                    edge,
                    side,
                    mate,
                    origin,
                    unit,
                    eps,
                    ends: [Vec3::default(); 2],
                };

                for k in 0..2 {
                    arc.ends[k] = arc.anchor(k == 0, scale.r)?;
                }
                let [a, b] = edge.pcurve.domain().ok()?;
                let (start, end) = if edge.forward { (a, b) } else { (b, a) };
                let x = arc.point(start)?.0;
                let y = arc.point(end)?.0;
                first.get_or_insert(x);
                if last.is_some_and(|z| x.sub(z).length() > eps) {
                    return None;
                }
                last = Some(y);
                coarse += arc.integral(1)?;
                fine += arc.integral(2)?;
            }
            if last?.sub(first?).length() > eps {
                return None;
            }
        }
    }
    // Integrate Green's formula again with each knot interval bisected.
    // Require convergence and agreement with the separate strip estimate.
    let value = fine.abs();
    ((fine - coarse).abs() <= 1e-9 * value && (value - expected).abs() <= 1e-7 * value).then_some(value)
}
