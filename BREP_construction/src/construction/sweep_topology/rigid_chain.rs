//! Exact sweep for an open G1 planar mixed chain. An offset
//! from a circular spine rotates about that bend's axis, so all profile
//! poles share a quadratic column basis. Lines are degree elevated once.
//! The v intervals label spans and do not measure physical length.
//! The station-report entry keeps its measured loft, as do chains whose
//! controls cannot establish circular motion to roundoff.
use super::*;

struct Step {
    start: Vec3,
    mid: Vec3,
    end: Vec3,
    weight: f64,
    circle: Option<(Vec3, Vec3)>,
}
fn path_steps(chain: &[NurbsCurve], eps: f64) -> Option<Vec<Step>> {
    let mut out = Vec::new();
    let mut line = false;
    let mut normal: Option<Vec3> = None;
    for c in chain {
        let [a, b] = c.domain().ok()?;
        if c.degree == 1 && c.control_points.len() == 2 {
            let start = c.evaluate(a).ok()?;
            let end = c.evaluate(b).ok()?;
            line = true;
            out.push(Step {
                start,
                mid: start.add(end).scale(0.5),
                end,
                weight: 1.,
                circle: None,
            });
            continue;
        }
        if c.degree != 2 {
            return None;
        }
        let circ = crate::recognize_circle(c, a, b, eps)?;
        let center = circ.centre;
        let axis = circ.axis;
        if normal.is_some_and(|n| n.cross(axis).length() > 1e-12) {
            return None;
        }
        normal = Some(axis);
        let spans = crate::curve::bezier_decompose_raw(
            &c.knots,
            &c.control_points,
            2,
            Vec4 {
                x: 0.,
                y: 0.,
                z: 0.,
                w: 0.,
            },
            |x, y, t| x.scale(1. - t).add(y.scale(t)),
        )?;
        for span in spans {
            let [p, q, r] = span.as_slice() else {
                return None;
            };
            if !(p.w > 0. && q.w > 0. && r.w == p.w) {
                return None;
            }
            let start = p.point().ok()?;
            let end = r.point().ok()?;
            let u = start.sub(center);
            let v = end.sub(center);
            let cos = u.dot(v) / (circ.radius * circ.radius);
            if !((-1e-12..1.).contains(&cos)
                && u.dot(axis).abs() < eps
                && v.dot(axis).abs() < eps
                && (u.length() - circ.radius).abs() < eps
                && (v.length() - circ.radius).abs() < eps)
            {
                return None;
            }
            let weight = ((1. + cos) * 0.5).sqrt();
            let mid = center.add(u.add(v).scale(1. / (1. + cos)));
            // Canonical arc control triangle and homogeneous weight.
            if !(mid.sub(q.point().ok()?).length() < eps && (weight - q.w / p.w).abs() < 1e-12) {
                return None;
            }
            out.push(Step {
                start,
                mid,
                end,
                weight,
                circle: Some((center, axis)),
            });
        }
    }
    let n = normal?;
    if !line {
        return None;
    }
    for s in &out {
        if s.end.sub(s.start).dot(n).abs() > eps {
            return None;
        }
    }
    for seq in out.windows(2) {
        let x = seq[0].end.sub(seq[0].mid).normalized().ok()?;
        let y = seq[1].mid.sub(seq[1].start).normalized().ok()?;
        if !(seq[1].start.sub(seq[0].end).length() < eps && x.sub(y).length() < 1e-12) {
            return None;
        }
    }
    Some(out)
}
fn column(first: Vec4, last: Vec4, steps: &[Step], eps: f64) -> Option<Vec<Vec4>> {
    if !(first.w > 0. && last.w == first.w) {
        return None;
    }
    let mut p = first.point().ok()?;
    let t = steps[0].mid.sub(steps[0].start).normalized().ok()?;
    if p.sub(steps[0].start).dot(t).abs() > eps {
        return None;
    }
    let mut poles = vec![first];
    for s in steps {
        let (mid, end) = if let Some((center, n)) = s.circle {
            let shift = p.sub(center);
            let ray = s.start.sub(center);
            let reach = shift.dot(ray) / ray.dot(ray);
            if !(reach * ray.length() > eps) {
                return None;
            }
            let offset = n.scale(shift.dot(n));
            let at = |q: Vec3| center.add(offset).add(q.sub(center).scale(reach));
            if at(s.start).sub(p).length() > eps {
                return None;
            }
            (at(s.mid), at(s.end))
        } else {
            let d = p.sub(s.start);
            (s.mid.add(d), s.end.add(d))
        };
        poles.push(Vec4::from_point(mid, first.w * s.weight));
        poles.push(Vec4::from_point(end, first.w));
        p = end;
    }
    if !(p.sub(last.point().ok()?).length() < eps) {
        return None;
    }
    *poles.last_mut()? = last;
    Some(poles)
}
// With the same positive rational basis, the control differences bound
// the distance everywhere. This also checks the two uses of a seam.
fn same_curve(a: &NurbsCurve, b: &NurbsCurve, eps: f64) -> Option<()> {
    if a.degree != b.degree
        || a.knots != b.knots
        || a.control_points.len() != b.control_points.len()
    {
        return None;
    }
    for (p, q) in a.control_points.iter().zip(&b.control_points) {
        if !(p.w > 0. && p.w == q.w && p.point().ok()?.sub(q.point().ok()?).length() <= eps) {
            return None;
        }
    }
    Some(())
}

pub(super) fn reskin(old: &BrepSolid, chain: &[NurbsCurve], count: usize) -> Option<BrepSolid> {
    if chain.len() < 2 || old.shells.len() != 1 || old.shells[0].faces.len() != count + 2 {
        return None;
    }
    // Restrict canonical recognition to roundoff on the bounded solid.
    // A distant translation must not turn a noncircular span into an arc.
    let resolution = crate::Resolution::of(&[old])?;
    let eps = 64. * f64::EPSILON * resolution.magnitude;
    if !(eps > 0. && eps < resolution.r) {
        return None;
    }
    let steps = path_steps(chain, eps)?;
    let mut knots = vec![0.; 3];
    for i in 1..steps.len() {
        knots.extend([i as f64 / steps.len() as f64; 2])
    }
    knots.extend([1.; 3]);
    let mut s = old.clone();
    s.mass_properties_cache = Default::default();
    for f in &mut s.shells[0].faces[..count] {
        let surface = &f.surface;
        let mut net = vec![];
        for row in &surface.control_points {
            net.push(column(*row.first()?, *row.last()?, &steps, eps)?);
        }
        let new = NurbsSurface::new(
            surface.degree_u,
            2,
            surface.knots_u.clone(),
            knots.clone(),
            net,
        )
        .ok()?;
        let [a, b] = new.domain_u().ok()?;
        let [lp] = f.loops.as_mut_slice() else {
            return None;
        };
        let [bottom, right, top, left] = lp.coedges.as_mut_slice() else {
            return None;
        };
        if !bottom.forward || !right.forward || top.forward || left.forward {
            return None;
        }
        // Preserve both cap edges. Install each new longitudinal edge
        // once, from its left boundary use, then check its other use below.
        let edge = |id| s.edges.iter().find(|e| e.id == id);
        same_curve(
            &new.iso_curve_v(0.).ok()?,
            &edge(bottom.edge_id)?.curve,
            eps,
        )?;
        same_curve(&new.iso_curve_v(1.).ok()?, &edge(top.edge_id)?.curve, eps)?;
        let left_edge = s.edges.iter_mut().find(|e| e.id == left.edge_id)?;
        if [left_edge.t0, left_edge.t1] != [0., 1.] {
            return None;
        }
        left_edge.curve = new.iso_curve_u(a).ok()?;
        left.pcurve = parameter_line(a, 1., a, 0.).ok()?;
        right.pcurve = parameter_line(b, 0., b, 1.).ok()?;
        f.surface = new;
    }
    for f in &s.shells[0].faces[..count] {
        let right = &f.loops[0].coedges[1];
        let edge = s.edges.iter().find(|e| e.id == right.edge_id)?;
        let [_, b] = f.surface.domain_u().ok()?;
        same_curve(&f.surface.iso_curve_u(b).ok()?, &edge.curve, eps)?;
    }
    if !s.validate().is_empty() {
        return None;
    }
    let ok = crate::accept_sound(s, "sweepSolid").ok()?;
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("rigid chain accepted");
    }
    Some(ok)
}

