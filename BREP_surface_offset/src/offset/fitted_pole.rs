//! Refit a trimmed blend ending at a common offset pole. A collapsed
//! source edge alone is insufficient: a cone apex offsets to a circle.
use super::*;

struct Rail<'a> {
    start: Vec3,
    end: Vec3,
    mate: &'a FaceRecord,
    other: &'a CoedgeRecord,
}

fn line(c: &CoedgeRecord) -> Option<(Vec3, Vec3)> {
    let [a, b] = c.pcurve.control_points.as_slice() else {
        return None;
    };
    (c.pcurve.degree == 1 && a.w == b.w && a.w > 0.).then_some((a.point().ok()?, b.point().ok()?))
}

impl<'a> Rail<'a> {
    fn new(solid: &'a BrepSolid, face: &FaceRecord, c: &CoedgeRecord) -> Option<Self> {
        let (start, end) = line(c)?;
        let mut uses = solid
            .shells
            .iter()
            .flat_map(|s| &s.faces)
            .filter(|f| f.id != face.id)
            .flat_map(|f| f.loops.iter().flat_map(|l| &l.coedges).map(move |e| (f, e)))
            .filter(|(_, e)| e.edge_id == c.edge_id);
        let (mate, other) = uses.next()?;
        if uses.next().is_some() || c.forward == other.forward {
            return None;
        }
        Some(Self {
            start,
            end,
            mate,
            other,
        })
    }

    // The uses run in opposite directions. Normalize each domain before
    // comparing them; inherited pcurves need not use [0,1].
    fn image(&self, t: f64, d: f64) -> Option<(Vec3, Vec3)> {
        let [a, b] = self.other.pcurve.domain().ok()?;
        let uv = self.other.pcurve.evaluate(a * t + b * (1. - t)).ok()?;
        let p = self.mate.surface.evaluate(uv.x, uv.y).ok()?;
        let n = stable_face_normal(self.mate, uv.x, uv.y).ok()?;
        Some((p, p.sub(n.scale(d))))
    }

    fn check(&self, source: &NurbsSurface, fit: &NurbsSurface, t: f64, d: f64, r: f64) -> Option<()> {
        let uv = self.start.scale(1. - t).add(self.end.scale(t));
        let (p, q) = self.image(t, d)?;
        let old = source.evaluate(uv.x, uv.y).ok()?;
        let new = fit.evaluate(uv.x, uv.y).ok()?;
        (old.sub(p).length() <= r && new.sub(q).length() <= r).then_some(())
    }
}

pub(super) fn pin(
    solid: &BrepSolid,
    face: &FaceRecord,
    fit: &NurbsSurface,
    pole: &CoedgeRecord,
    vertex: u64,
    d: f64,
    band: f64,
) -> Option<(NurbsSurface, MeasuredTolerance)> {
    let [ring] = face.loops.as_slice() else {
        return None;
    };
    let s = &face.surface;
    if ring.coedges.len() != 4
        || s.knots_u != fit.knots_u
        || s.knots_v != fit.knots_v
        || s.degree_u != fit.degree_u
        || s.degree_v != fit.degree_v
        || !(1..=3).contains(&s.degree_u)
        || !(1..=3).contains(&s.degree_v)
    {
        return None;
    }
    let [u0, u1] = s.domain_u().ok()?;
    let [v0, v1] = s.domain_v().ok()?;
    let (a, b) = line(pole)?;
    let at_start = a.x == u0;
    if !(a.x == b.x && (at_start || a.x == u1) && a.y.min(b.y) == v0 && a.y.max(b.y) == v1) {
        return None;
    }
    let i = ring.coedges.iter().position(|e| e.edge_id == pole.edge_id)?;
    let rail = |j: usize| Rail::new(solid, face, &ring.coedges[(i + j) % 4]);
    let (left, contact, right) = (rail(1)?, rail(2)?, rail(3)?);
    let cut = contact.start.x;
    let same = |p: Vec3, q: Vec3| p.x == q.x && p.y == q.y;
    if !(u0 < cut
        && cut < u1
        && contact.end.x == cut
        && contact.start.y == b.y
        && contact.end.y == a.y
        && same(left.start, b)
        && same(left.end, contact.start)
        && same(right.start, contact.end)
        && same(right.end, a)
        && left.mate.id != right.mate.id)
    {
        return None;
    }
    // Only one quadratic span on a linear extrusion, traversed once.
    let (start, end) = line(contact.other)?;
    let mate = &contact.mate.surface;
    let [low, high] = mate.domain_u().ok()?;
    if !(mate.degree_v == 1
        && mate.degree_u == 2
        && mate.control_points.len() == 3
        && mate.control_points[0].len() == 2
        && start.y == end.y
        && start.x.min(end.x) == low
        && start.x.max(end.x) == high)
    {
        return None;
    }

    // Tolerance rule B/C: use the bounded source, never the extrapolated fit.
    let magnitude = solid
        .vertices
        .iter()
        .map(|v| v.point.x.abs().max(v.point.y.abs()).max(v.point.z.abs()))
        .fold(0., f64::max);
    let r = (solid_model_scale(solid) * 1e-7).max(64. * f64::EPSILON * magnitude);
    let point = solid.vertices.iter().find(|v| v.id == vertex)?.point;
    let (p, target) = left.image(0., d)?;
    let (q, second) = right.image(1., d)?;
    if !(r > 0.
        && r.is_finite()
        && p.sub(point).length() <= r
        && q.sub(point).length() <= r
        && target.sub(second).length() <= r
        && p.sub(target).sub(q.sub(second)).length() <= r)
    {
        return None;
    }
    // The first transverse row must lie in the shared tangent plane.
    let normal = p.sub(target).normalized().ok()?;
    let row = if at_start {
        0
    } else {
        s.control_points.len().checked_sub(1)?
    };
    let next = if at_start { 1 } else { row.checked_sub(1)? };
    if s.knots_u.iter().filter(|&&u| u == a.x).count() != s.degree_u + 1 {
        return None;
    }
    for w in s.control_points.get(row)? {
        if !(w.w > 0. && w.point().ok()?.sub(point).length() < r) {
            return None;
        }
    }
    for w in s.control_points.get(next)? {
        if !(w.w > 0. && w.point().ok()?.sub(point).dot(normal).abs() <= r) {
            return None;
        }
    }
    if !fit
        .control_points
        .get(row)?
        .iter()
        .any(|w| w.point().is_ok_and(|x| x.sub(target).length() > r))
    {
        return None;
    }

    // Expose the opposite trim as a Greville row. Constrain samples
    // before interpolation: moving just the end controls after fitting
    // displaces the adjacent span away from both incident faces.
    let result = refit(face, fit, &contact, target, d, band, r, at_start)?;
    for span in result.knots_u.windows(2) {
        if span[0] == span[1] || span[0] < cut.min(a.x) || span[1] > cut.max(a.x) {
            continue;
        }
        for u in [span[0], 0.5 * (span[0] + span[1]), span[1]] {
            let t = (u - a.x) / (cut - a.x);
            left.check(s, &result, t, d, r)?;
            right.check(s, &result, 1. - t, d, r)?;
        }
    }
    for k in 0..=16 {
        contact.check(s, &result, k as f64 / 16., d, r)?;
    }
    let measured = measure_surface_fit_against_pointwise_offset(s, face.same_sense, &result, d, band).ok()?;
    if measured.exceeds_band() {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("fitted pole: face {} edge {}", face.id, pole.edge_id);
    }
    Some((result, measured))
}

fn refit(
    face: &FaceRecord,
    fit: &NurbsSurface,
    contact: &Rail<'_>,
    target: Vec3,
    d: f64,
    band: f64,
    r: f64,
    at_start: bool,
) -> Option<NurbsSurface> {
    let s = &face.surface;
    let cut = contact.start.x;
    let mut common = fit.clone();
    for _ in 0..s.degree_u {
        common = insert_offset_fit_knots(&common, &[cut], &[]).ok()?;
    }
    let ku = KnotVector::new(common.knots_u.clone(), s.degree_u).ok()?;
    let kv = KnotVector::new(common.knots_v.clone(), s.degree_v).ok()?;
    let mut us = greville_parameters(&ku);
    let vs = greville_parameters(&kv);
    let j = ku
        .knots
        .windows(s.degree_u)
        .position(|span| span.iter().all(|&u| u == cut))?
        .checked_sub(1)?;
    *us.get_mut(j)? = cut;
    // Bound storage for the dense, non-separable tensor solve (2 MiB).
    if us.len().checked_mul(vs.len())? > 512 {
        return None;
    }
    let weights: Vec<Vec<_>> = common
        .control_points
        .iter()
        .map(|row| row.iter().map(|w| w.w).collect())
        .collect();
    let evaluator = OffsetEvaluator::new(
        "offset_surface",
        s,
        OffsetNormal::FaceStable {
            same_sense: face.same_sense,
        },
    );
    let pole_index = if at_start { 0 } else { us.len() - 1 };
    let mut samples = Vec::new();
    for (index, &u) in us.iter().enumerate() {
        let mut points = Vec::new();
        for &v in &vs {
            points.push(if index == pole_index {
                target
            } else if u == cut {
                contact
                    .image((v - contact.start.y) / (contact.end.y - contact.start.y), d)?
                    .1
            } else {
                evaluator.at(u, v, -d).ok()?.point
            });
        }
        samples.push(points);
    }
    let net = interpolate_tensor(&ku, &kv, &us, &vs, &samples, &weights).ok()?;
    // Equal positive weights on a common basis bound the entire move
    // by the largest control displacement, including between samples.
    for (old, new) in common.control_points.iter().flatten().zip(net.iter().flatten()) {
        if !(old.w > 0.
            && old.w == new.w
            && old.w.is_finite()
            && old.point().ok()?.sub(new.point().ok()?).length() <= band)
        {
            return None;
        }
    }
    let end = net.get(pole_index)?;
    for w in end {
        if !(w.point().ok()?.sub(target).length() < r * 0.5) {
            return None;
        }
    }
    NurbsSurface::new(s.degree_u, s.degree_v, common.knots_u, common.knots_v, net).ok()
}
