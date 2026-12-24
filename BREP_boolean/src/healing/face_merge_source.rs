//! Try the two original charts in fixed older-first order. Preserve the
//! surviving coedges in the selected chart. Never extend a chart to fit a trim.
//! The Boolean still owns the scaled frame here. Outside that scope there
//! is no working resolution and the ordinary merge proceeds unchanged.
use super::{
    axial_hull, face_area, parameter_space_area, reproject_loops, ruled_cylinder_support,
    EdgeRecord, FaceRecord, HashMap, HashSet, LoopRecord, NurbsSurface, BOUNDARY_AREA_ADMIT,
};

pub(crate) fn enabled() -> bool {
    crate::switch!("BREP_FACE_MERGE_SOURCE_CYLINDER", true)
}

pub(super) fn retain(
    older: &FaceRecord,
    newer: &FaceRecord,
    loops: &[LoopRecord],
    edges: &HashMap<u64, &EdgeRecord>,
    tolerance: f64,
) -> Option<FaceRecord> {
    if !enabled() || loops.len() != 1 {
        return None;
    }
    let r = crate::imprint::loopback::working_resolution()?;
    let a = ruled_cylinder_support(older, tolerance, false, false).ok()??;
    let b = ruled_cylinder_support(newer, tolerance, false, false).ok()??;
    if a.slope != 0. || b.slope != 0. {
        return None;
    }
    let mut separation = 0f64;
    // Distance to the other axis is convex along each axis. The control
    // hull bounds the full axial extent, including tilt over the union.
    for (x, y) in [(&a, &b), (&b, &a)] {
        for c in &loops[0].coedges {
            let curve = &edges.get(&c.edge_id)?.curve;
            if curve.control_points.iter().any(|p| !(p.w > 0.)) {
                return None;
            }
            for z in axial_hull(curve, x) {
                let d = x
                    .origin
                    .add(x.axis.scale(z))
                    .sub(y.origin)
                    .cross(y.axis)
                    .length();
                if !d.is_finite() {
                    return None;
                }
                separation = separation.max(d);
            }
        }
    }
    let eps = 64. * f64::EPSILON * (a.origin.length() + b.origin.length() + a.radius + b.radius);
    let gap = separation + (a.radius - b.radius).abs() + eps;
    if !(gap < r) {
        return None;
    }
    for (source, other) in [(older, newer), (newer, older)] {
        let Some(mut face) = project(source, other, &loops[0], edges, r - eps) else {
            continue;
        };
        face.id = older.id;
        face.name = older.name.clone();
        let area = parameter_space_area(&face).ok()?;
        if !(area.abs() > tolerance * tolerance && area.is_sign_positive() == face.same_sense) {
            continue;
        }
        let expected = face_area(older).ok()? + face_area(newer).ok()?;
        let actual = face_area(&face).ok()?;
        if expected.is_finite()
            && expected > 0.
            && (actual - expected).abs() <= expected * BOUNDARY_AREA_ADMIT
        {
            if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!(
                    "source cylinder {}x{} chart {} gap/r={:e} area={:e}",
                    older.id,
                    newer.id,
                    source.id,
                    gap / r,
                    (actual - expected) / expected
                );
            }
            return Some(face);
        }
    }
    None
}

fn project(
    source: &FaceRecord,
    other: &FaceRecord,
    lp: &LoopRecord,
    edges: &HashMap<u64, &EdgeRecord>,
    r: f64,
) -> Option<FaceRecord> {
    let surface = &source.surface;
    let [u0, u1] = surface.domain_u().ok()?;
    let [v0, v1] = surface.domain_v().ok()?;
    let height = height_map(&other.surface, surface, r);
    let kept: HashSet<_> = source
        .loops
        .iter()
        .flat_map(|l| &l.coedges)
        .map(|c| (c.id, c.edge_id, c.forward))
        .collect();
    let mut merged = lp.clone();
    for c in &mut merged.coedges {
        if !kept.contains(&(c.id, c.edge_id, c.forward)) {
            if let Some((lo, slope)) = height {
                for p in c.pcurve.control_points_mut() {
                    if !(p.y >= 0. && p.y <= p.w) {
                        return None;
                    }
                    p.y = lo * p.w + slope * p.y;
                }
            } else {
                let single = LoopRecord {
                    id: lp.id,
                    coedges: vec![c.clone()],
                };
                let mut pieces = reproject_loops(surface, vec![single], edges).ok()?;
                *c = pieces.pop()?.coedges.pop()?;
            }
        }
        let pc = &c.pcurve;
        if !pc.control_points.iter().all(|p| {
            p.w.is_finite()
                && p.w > 0.
                && (u0 * p.w..=u1 * p.w).contains(&p.x)
                && (v0 * p.w..=v1 * p.w).contains(&p.y)
        }) {
            return None;
        }
        let e = edges.get(&c.edge_id)?;
        // The hull certifies chart containment. Independently screen
        // same-parameter tracking in coedge order on each nonempty span.
        let [a, b] = pc.domain().ok()?;
        for pair in pc.knots.windows(2) {
            if pair[0] < a || pair[1] > b || pair[0] >= pair[1] {
                continue;
            }
            for j in 0..=4 {
                let t = pair[0] + (pair[1] - pair[0]) * (j as f64 / 4.);
                let uv = pc.evaluate(t).ok()?;
                let frac = (t - a) / (b - a);
                let q = e
                    .curve
                    .evaluate(e.t0 + (e.t1 - e.t0) * if c.forward { frac } else { 1. - frac })
                    .ok()?;
                let miss = surface.evaluate(uv.x, uv.y).ok()?.sub(q).length();
                if !(miss < r) {
                    return None;
                }
            }
        }
    }
    for (a, b) in merged
        .coedges
        .iter()
        .zip(merged.coedges.iter().cycle().skip(1))
    {
        let p = a.pcurve.evaluate(a.pcurve.domain().ok()?[1]).ok()?;
        let q = b.pcurve.evaluate(b.pcurve.domain().ok()?[0]).ok()?;
        // The direct join must be local on this chart, including at a seam.
        let gap = surface
            .evaluate(p.x, p.y)
            .ok()?
            .sub(surface.evaluate(q.x, q.y).ok()?)
            .length();
        if !((p.x - q.x).abs() < (u1 - u0) / 2. && (p.y - q.y).abs() < (v1 - v0) / 2. && gap < r) {
            return None;
        }
    }
    Some(FaceRecord {
        surface: surface.clone(),
        loops: vec![merged],
        id: source.id,
        same_sense: source.same_sense,
        name: source.name.clone(),
    })
}

// Both charts are ruled with the same positive rational u basis. The
// displacement at a fixed u is affine in v. Bound both endpoint rows
// *after* choosing the map. Only trim poles inside each chart are used.
fn height_map(from: &NurbsSurface, to: &NurbsSurface, r: f64) -> Option<(f64, f64)> {
    if from.knots_u != to.knots_u
        || from.degree_u != to.degree_u
        || from.control_points.len() != to.control_points.len()
        || [from, to]
            .iter()
            .any(|s| s.degree_v != 1 || s.knots_v != [0., 0., 1., 1.])
    {
        return None;
    }
    let mut endpoints = [0., 0.];
    let mut rows = vec![];
    for (old, new) in from.control_points.iter().zip(&to.control_points) {
        let ([p, q], [u, v]) = (old.as_slice(), new.as_slice()) else {
            return None;
        };
        if !(p.w > 0. && p.w == q.w && q.w == u.w && u.w == v.w) {
            return None;
        }
        let a = u.point().ok()?;
        let d = v.point().ok()?.sub(a);
        if !(d.length() > r) {
            return None;
        }
        let xs = [p.point().ok()?, q.point().ok()?];
        for (mean, x) in endpoints.iter_mut().zip(xs) {
            *mean += x.sub(a).dot(d) / d.dot(d);
        }
        rows.push((xs, a, d));
    }
    let [lo, hi] = endpoints.map(|t| t / rows.len() as f64);
    let slope = hi - lo;
    if !(slope > 0.) {
        return None;
    }
    for (xs, a, d) in rows {
        for (x, t) in xs.into_iter().zip([lo, lo + slope]) {
            let eps = 64. * f64::EPSILON * (x.length() + a.length() + t.abs() * d.length());
            if !(x.sub(a.add(d.scale(t))).length() + eps < r) {
                return None;
            }
        }
    }
    Some((lo, slope))
}

