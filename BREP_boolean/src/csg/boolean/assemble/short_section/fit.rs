//! Fit the two changed edge ends and check the lifted boundary on each side.
use super::{ends, point, BTreeMap, BTreeSet, BrepSolid, EdgeRecord, Key, Vec3};
use brep_geometry::{
    pcurve::{fit_pcurve_on_surface_range_dense, PCURVE_REFINEMENT_TOLERANCE},
    NurbsCurve, NurbsSurface, Vec4,
};
pub(super) fn snap(e: &mut EdgeRecord, mid: Key, dst: Key, target: Vec3) -> Option<()> {
    let c = &e.curve;
    if c.domain().ok()? != [e.t0, e.t1] || e.degenerate || e.start_vertex_id == e.end_vertex_id {
        return None;
    }
    let first = e.start_vertex_id == mid;
    let knots = &c.knots;
    let mut cp = c.control_points.clone();
    let (end, p) = if first {
        if knots.iter().take_while(|&&x| x == e.t0).count() != c.degree + 1 {
            return None;
        }
        (&mut e.start_vertex_id, cp.first_mut()?)
    } else {
        if e.end_vertex_id != mid
            || knots.iter().rev().take_while(|&&x| x == e.t1).count() != c.degree + 1
        {
            return None;
        }
        (&mut e.end_vertex_id, cp.last_mut()?)
    };
    if !(p.w > 0. && p.w.is_finite()) {
        return None;
    }
    *end = dst;
    *p = Vec4::from_point(target, p.w);
    e.curve = NurbsCurve::new(c.degree, knots.clone(), cp).ok()?;
    Some(())
}

// The dense fitter floors the requested distance. Scale only its temporary
// inputs by a power of two to ask for a sixteenth of our budget. The UV
// chart is unchanged. All acceptance checks use the original geometry.
pub(super) fn refit(
    s: &NurbsSurface,
    e: &EdgeRecord,
    forward: bool,
    tol: f64,
) -> Option<NurbsCurve> {
    let factor = (PCURVE_REFINEMENT_TOLERANCE / (tol / 16.))
        .log2()
        .ceil()
        .max(0.)
        .exp2();
    if !factor.is_finite() {
        return None;
    }
    let mut fs = s.clone();
    let mut fc = e.curve.clone();
    for p in fs
        .control_points_mut()
        .iter_mut()
        .flatten()
        .chain(fc.control_points_mut())
    {
        p.x *= factor;
        p.y *= factor;
        p.z *= factor;
        if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
            return None;
        }
    }
    Some(
        fit_pcurve_on_surface_range_dense(
            &fs,
            &fc,
            e.t0,
            e.t1,
            forward,
            tol * factor / 16.,
            64,
            3,
            513,
        )
        .ok()?
        .curve,
    )
}

fn lift(s: &NurbsSurface, pc: &NurbsCurve, t: f64) -> Option<Vec3> {
    let q = pc.evaluate(t).ok()?;
    let [a, b] = s.domain_u().ok()?;
    let [c, d] = s.domain_v().ok()?;
    s.evaluate(q.x.clamp(a, b), q.y.clamp(c, d)).ok()
}
fn close(p: Vec3, q: Vec3, tol: f64) -> Option<()> {
    (p.sub(q).length() <= tol).then_some(())
}
pub(super) fn verify(solid: &BrepSolid, changed: &[Key], tol: f64) -> Option<()> {
    let edges: BTreeMap<_, _> = solid.edges.iter().map(|e| (e.id, e)).collect();

    let mut check = BTreeSet::new();
    for &id in changed {
        let e = edges.get(&id)?;
        for (v, t) in [(e.start_vertex_id, e.t0), (e.end_vertex_id, e.t1)] {
            check.insert(v);
            close(e.curve.evaluate(t).ok()?, point(&solid.vertices, v)?, tol)?;
        }
    }
    let mut seen = BTreeSet::new();
    for f in solid.shells.iter().flat_map(|s| &s.faces) {
        for l in &f.loops {
            for (co, next) in l.coedges.iter().zip(l.coedges.iter().cycle().skip(1)) {
                let e = *edges.get(&co.edge_id)?;
                let ids = ends(e, co.forward);
                if ids[1] != ends(edges.get(&next.edge_id)?, next.forward)[0] {
                    return None;
                }
                if !ids.iter().any(|i| check.contains(i)) {
                    continue;
                }
                let [lo, hi] = co.pcurve.domain().ok()?;
                for (v, t) in [(ids[0], lo), (ids[1], hi)] {
                    if check.contains(&v) {
                        close(
                            lift(&f.surface, &co.pcurve, t)?,
                            point(&solid.vertices, v)?,
                            tol,
                        )?;
                    }
                }
                if !changed.contains(&e.id) {
                    continue;
                }
                if !seen.insert((e.id, co.forward)) {
                    return None;
                }
                let read = |t: f64| {
                    let u = if co.forward { t } else { 1. - t };
                    close(
                        lift(&f.surface, &co.pcurve, lo + t * (hi - lo))?,
                        e.curve.evaluate(e.t0 + (e.t1 - e.t0) * u).ok()?,
                        tol,
                    )
                };
                for i in 0..=512 {
                    read(i as f64 / 512.)?
                }
                for k in co.pcurve.knots.windows(2).filter(|k| k[0] < k[1]) {
                    for i in 0..=4 {
                        read((k[0] - lo + (k[1] - k[0]) * (i as f64 / 4.)) / (hi - lo))?;
                    }
                }
            }
        }
    }
    (seen.len() == 2 * changed.len()).then_some(())
}
