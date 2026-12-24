//! Restrict the artificial cutter plane to a translated chart around its
//! bounded cap. Preserve the UV metric, trim parameters and edge ownership.
//!
//! A cover can be millions of units across even for a small section. Keeping
//! that chart loses precision in later integrals and inflates the next cover.
//! Use a translation only, with one trim-hull diagonal of room on every side.
//! Keep both original halves on any doubt, including a stock face in the cut
//! plane, an ambiguous tool plane, non-unit carrier weights, non-positive
//! trim weights, a domain overrun, or failed metric, lift or validity checks.
use crate::{BrepSolid, FaceRecord, NurbsSurface, Vec3, Vec4};

fn corners(s: &NurbsSurface) -> Option<[Vec3; 4]> {
    if s.degree_u != 1
        || s.degree_v != 1
        || s.control_points.len() != 2
        || s.control_points
            .iter()
            .any(|row| row.len() != 2 || row.iter().any(|p| p.w != 1.))
    {
        return None;
    }
    let c = &s.control_points;
    Some([
        c[0][0].point().ok()?,
        c[1][0].point().ok()?,
        c[0][1].point().ok()?,
        c[1][1].point().ok()?,
    ])
}

fn faces(s: &BrepSolid) -> impl Iterator<Item = &FaceRecord> {
    s.shells.iter().flat_map(|sh| &sh.faces)
}

fn restrict(
    f: &mut FaceRecord,
    edges: &[crate::topology::EdgeRecord],
    eps: f64,
    r: f64,
) -> Option<()> {
    let mut low = [f64::INFINITY; 2];
    let mut high = [f64::NEG_INFINITY; 2];
    for p in f
        .loops
        .iter()
        .flat_map(|l| &l.coedges)
        .flat_map(|c| &c.pcurve.control_points)
    {
        if !(p.w > 0. && p.w.is_finite()) {
            return None;
        }
        let q = p.point().ok()?;
        for (i, x) in [q.x, q.y].into_iter().enumerate() {
            if !x.is_finite() {
                return None;
            }
            low[i] = low[i].min(x);
            high[i] = high[i].max(x);
        }
    }
    let span = (high[0] - low[0]).hypot(high[1] - low[1]);
    if !(span > r && span.is_finite()) {
        return None;
    }
    let [a, b] = low.map(|u| u - span);
    let [x, y] = high.map(|u| u + span);
    let [u0, u1] = f.surface.domain_u().ok()?;
    let [v0, v1] = f.surface.domain_v().ok()?;
    if !(a >= u0 && b >= v0 && x <= u1 && y <= v1) {
        return None;
    }
    let at = |u, v| f.surface.evaluate(u, v);
    let grid = [a, x]
        .into_iter()
        .map(|u| {
            [b, y]
                .into_iter()
                .map(|v| Ok(Vec4::from_point(at(u, v)?, 1.)))
                .collect::<Result<Vec<_>, String>>()
        })
        .collect::<Result<Vec<_>, _>>()
        .ok()?;
    let local = NurbsSurface::new(
        1,
        1,
        vec![0., 0., x - a, x - a],
        vec![0., 0., y - b, y - b],
        grid,
    )
    .ok()?;
    // Same bilinear basis on this subrectangle. Its four corner residuals
    // bound the carrier discrepancy over the entire hull.
    for u in [a, x] {
        for v in [b, y] {
            let (p, du, dv) = f.surface.deriv1(u, v).ok()?;
            let (q, su, sv) = local.deriv1(u - a, v - b).ok()?;
            // Compare directed derivatives over each span. This measures
            // both the speed and orientation errors in model units.
            if !(p.sub(q).length() <= eps
                && du.sub(su).length() * (x - a) <= eps
                && dv.sub(sv).length() * (y - b) <= eps)
            {
                return None;
            }
        }
    }
    // f belongs to a disposable clone. A failed check discards even
    // previously translated loops, and neither half is installed early.
    for c in f.loops.iter_mut().flat_map(|l| &mut l.coedges) {
        let e = edges.iter().find(|e| e.id == c.edge_id)?;
        let original = c.pcurve.clone();
        for p in c.pcurve.control_points_mut() {
            p.x = (-a).mul_add(p.w, p.x);
            p.y = (-b).mul_add(p.w, p.y);
            if !(p.x >= 0. && p.x <= (x - a) * p.w && p.y >= 0. && p.y <= (y - b) * p.w) {
                return None;
            }
        }
        let [s, t] = c.pcurve.domain().ok()?;
        for i in 0..=16 {
            let q = i as f64 / 16.;
            let param = s + (t - s) * q;
            let old = original.evaluate(param).ok()?;
            let before = at(old.x, old.y).ok()?;
            let uv = c.pcurve.evaluate(param).ok()?;
            let lift = local.evaluate(uv.x, uv.y).ok()?;
            let edge = e
                .curve
                .evaluate(e.t0 + (e.t1 - e.t0) * if c.forward { q } else { 1. - q })
                .ok()?;
            let miss = lift.sub(edge).length();
            if !(miss <= r
                && miss <= before.sub(edge).length() + 4. * eps
                && lift.sub(before).length() <= 4. * eps)
            {
                return None;
            }
        }
    }
    f.surface = local;
    Some(())
}

fn candidate(
    stock: &BrepSolid,
    tool: &BrepSolid,
    body: &BrepSolid,
    o: Vec3,
    n: Vec3,
    r: f64,
) -> Option<BrepSolid> {
    let size = tool
        .vertices
        .iter()
        .map(|v| v.point.length())
        .fold(o.length(), f64::max);
    let eps = 128. * f64::EPSILON * size;
    if !(eps > 0. && eps < r / 16.) {
        return None;
    }
    let mut cuts = faces(tool).filter(|f| {
        corners(&f.surface).is_some_and(|ps| ps.iter().all(|p| p.sub(o).dot(n).abs() <= eps))
    });
    let source = &cuts.next()?.surface;
    if cuts.next().is_some() {
        return None;
    }
    let original = corners(source)?;
    let carried = |f: &FaceRecord| {
        f.surface.knots_u == source.knots_u
            && f.surface.knots_v == source.knots_v
            && corners(&f.surface).is_some_and(|ps| {
                ps.into_iter()
                    .zip(original)
                    .all(|(p, q)| p.sub(q).length() <= eps)
            })
    };
    if faces(stock).any(|f| {
        f.surface
            .control_points
            .iter()
            .flatten()
            .all(|p| p.point().is_ok_and(|q| q.sub(o).dot(n).abs() <= eps))
    }) {
        return None;
    }
    let mut out = body.clone();
    let mut changed = false;
    for f in out
        .shells
        .iter_mut()
        .flat_map(|s| &mut s.faces)
        .filter(|f| carried(f))
    {
        restrict(f, &out.edges, eps, r)?;
        changed = true;
    }
    if !changed || !out.validate().is_empty() {
        return None;
    }
    Some(out)
}

pub(super) fn localize(
    stock: &BrepSolid,
    o: Vec3,
    n: Vec3,
    (a, below): (&BrepSolid, &mut BrepSolid),
    (b, above): (&BrepSolid, &mut BrepSolid),
) -> Option<()> {
    let n = n.normalized().ok()?;
    let r = brep_topology::Resolution::of(&[stock])?.r;
    let lo = candidate(stock, a, below, o, n, r)?;
    let hi = candidate(stock, b, above, o, n, r)?;
    *below = lo;
    *above = hi;
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("split cap chart: pair");
    }
    Some(())
}

