//! At a tip of a convex surface of revolution, one point can have a
//! continuum of supporting normals. Its parallel image runs along the
//! offset carrier's boundary and is also a trim of the vertex ball.
use super::*;
use std::collections::BTreeMap;

// Chart of a convex revolution. The v boundaries are parallels and
// u boundaries meridians. Accept the whole chart only, including both
// seam uses for a full turn. No extrapolation through a tip.
fn whole(c: &CoedgeRecord, a: (f64, f64), b: (f64, f64)) -> Option<()> {
    let line = &c.pcurve;
    let [p, q] = line.control_points.as_slice() else {
        return None;
    };
    if line.degree != 1 || !(p.w == q.w && p.w > 0.) {
        return None;
    }
    let (p, q) = (p.point().ok()?, q.point().ok()?);
    ((p.x, p.y) == a && (q.x, q.y) == b).then_some(())
}

// Axis intersections are the ends of a convex circular meridian only
// on the short branch. Its circle centre lies across the axis from the
// interior of the arc. The outer branch (apple) folds at the tips.
fn arc_motion(curve: &NurbsCurve, tol: f64) -> Option<Mover> {
    let [v0, v1] = curve.domain().ok()?;
    let circle = crate::recognize_circle(curve, v0, v1, tol)?;
    let x = curve.evaluate(v0).ok()?;
    let y = curve.evaluate(v1).ok()?;
    let radial = x.add(y).scale(0.5).sub(circle.centre);
    let unit = radial.normalized().ok()?;
    if radial.length() <= tol
        || curve
            .control_points
            .iter()
            .any(|q| !q.point().is_ok_and(|p| p.sub(x).dot(unit) >= -tol))
    {
        return None;
    }
    Some(Mover::Sphere {
        centre: circle.centre,
        radius: circle.radius,
        sign: 1.,
    })
}

// The two meridians at a singular tip do not in general have the same
// normal. Use the same vertex for both only at a periodic seam.
struct Tip {
    face: u64,
    v: u64,
    before: u64,
    after: u64,
    arc: NurbsCurve,
}

#[derive(Default)]
pub(super) struct Expansion {
    images: HashMap<u64, NurbsSurface>,
    tips: HashMap<u64, Tip>,
    // Map the far end of a cone meridian back onto its regular rim.
    cone: HashMap<u64, u64>,
    // (face, boundary edge) -> private mover key for this meridian.
    meridians: HashMap<(u64, u64), u64>,
}

impl Expansion {
    pub(super) fn key(&self, m: u64, v: u64) -> u64 {
        if self.corner(v) {
            m
        } else {
            self.cone.get(&m).copied().unwrap_or(m)
        }
    }
    pub(super) fn side(&self, f: u64, e: u64) -> u64 {
        self.meridians.get(&(f, e)).copied().unwrap_or(f)
    }
    pub(super) fn corner(&self, v: u64) -> bool {
        self.tips.values().any(|t| t.v == v)
    }
    pub(super) fn image(&mut self, f: u64) -> Option<NurbsSurface> {
        self.images.remove(&f)
    }
    pub(super) fn has_tip(&self, e: u64) -> bool {
        self.tips.contains_key(&e)
    }
    pub(super) fn endpoints(&self, f: u64, e: u64) -> (u64, u64) {
        if let Some(t) = self.tips.get(&e) {
            return (t.before, t.after);
        }
        let side = self.side(f, e);
        (side, side)
    }
    pub(super) fn arc(&self, e: u64) -> Option<NurbsCurve> {
        self.tips.get(&e).map(|t| t.arc.clone())
    }

    pub(super) fn prepare(
        &mut self,
        f: &FaceRecord,
        source: &BrepSolid,
        d: f64,
        movers: &mut HashMap<u64, Mover>,
    ) -> Option<()> {
        let s = &f.surface;
        let [l] = f.loops.as_slice() else { return None };
        if !f.same_sense || l.coedges.len() != 4 || s.control_points.iter().flatten().any(|p| !(p.w > 0.)) {
            return None;
        }
        let cs = &l.coedges;
        let edge = |i: usize| source.edges.iter().find(|e| e.id == cs[i].edge_id);
        let [u0, u1] = s.domain_u().ok()?;
        let [v0, v1] = s.domain_v().ok()?;
        let corners = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)];
        let start = cs.iter().position(|c| whole(c, corners[0], corners[1]).is_some())?;
        for i in 0..4 {
            whole(&cs[(start + i) % 4], corners[i], corners[(i + 1) % 4])?;
        }
        let poles: Vec<_> = [start, (start + 2) % 4]
            .into_iter()
            .filter(|&i| edge(i).is_some_and(|e| e.degenerate))
            .collect();
        if poles.is_empty() {
            return None;
        }
        // A nonzero parallel has no movable pole. Reject an incomplete
        // chart before registering a separate motion for either side.
        let tol = crate::Resolution::of(&[source])?.r.min(d * 1e-7);
        let mut base = None;
        let image = match s.analytic()? {
            AnalyticSurface::RuledRevolution {
                frame,
                rho0,
                rho1,
                height,
            } if *height != 0. && poles.len() == 1 && rho0.min(*rho1).abs() <= tol && rho0.max(*rho1) > tol => {
                let slope = (rho1 - rho0) / height;
                let m = Mover::Cone {
                    origin: frame.origin,
                    axis: frame.axis,
                    rho0: *rho0,
                    slope,
                    sign: 1.,
                };
                // The normal along a straight ruling is constant. Read
                // it from the nonzero end and shift both controls, avoiding
                // a division by zero at the apex.
                let far = if rho0 > rho1 { 0 } else { 1 };
                if s.degree_v != 1 || s.control_points.iter().any(|r| r.len() != 2) {
                    return None;
                }
                let mut net = s.control_points.clone();
                for row in &mut net {
                    let n = m.normal(row[far].point().ok()?);
                    for p in row {
                        *p = Vec4::from_point(p.point().ok()?.add(n.scale(d)), p.w);
                    }
                }
                base = Some(m);
                NurbsSurface::new(s.degree_u, s.degree_v, s.knots_u.clone(), s.knots_v.clone(), net).ok()?
            }
            AnalyticSurface::Revolution { .. } | AnalyticSurface::Torus { .. } if poles.len() == 2 => {
                let (out, lane) =
                    crate::offset::offset_surface_with_lane(f, -d, &crate::CarrierExtension::uniform(0.)).ok()?;
                if lane != crate::OffsetSurfaceLane::Analytic {
                    return None;
                }
                out
            }
            _ => return None,
        };
        // The analytic offset must move along the outward normal, not
        // the normal of a reversed face. A pole may have no point normal.
        let (u, v) = ((u0 + u1) * 0.5, (v0 + v1) * 0.5);
        let n = super::super::face_normal(f, u, v).ok()?;
        if !(image
            .evaluate(u, v)
            .ok()?
            .sub(s.evaluate(u, v).ok()?)
            .sub(n.scale(d))
            .length()
            <= tol)
        {
            return None;
        }
        for (i, u) in [((start + 1) % 4, u1), ((start + 3) % 4, u0)] {
            let c = &cs[i];
            let e = edge(i)?;
            if e.degenerate {
                return None;
            }
            let meridian = s.iso_curve_u(u).ok()?;
            let x = meridian.evaluate((v0 + v1) * 0.5).ok()?;
            let m = if let Some(m) = base {
                Mover::Plane { normal: m.normal(x) }
            } else {
                arc_motion(&meridian, tol)?
            };
            // Require the shared rail and its movement to agree. The
            // meridian and the 3D edge can run in opposite directions.
            let forward = if u == u1 { c.forward } else { !c.forward };
            for j in 0..=8 {
                let t = j as f64 / 8.;
                let v = v0 + (v1 - v0) * t;
                let on_edge = e
                    .curve
                    .evaluate(e.t0 + (e.t1 - e.t0) * if forward { t } else { 1. - t })
                    .ok()?;
                if !(on_edge.sub(meridian.evaluate(v).ok()?).length() <= tol
                    && m.moved(on_edge, d).sub(image.evaluate(u, v).ok()?).length() <= tol)
                {
                    return None;
                }
            }
            // The seam occurs twice in a full turn. Both uses must
            // induce the same motion. Coedge IDs privately distinguish
            // the two sides of a partial turn, never escaping as face IDs.
            if let Some(key) = self.meridians.get(&(f.id, e.id)) {
                if movers[key].normal(x).sub(m.normal(x)).length() > 1e-10 {
                    return None;
                }
            } else {
                if source.shells[0].faces.iter().any(|face| face.id == c.id) || movers.insert(c.id, m).is_some() {
                    return None;
                }
                self.meridians.insert((f.id, e.id), c.id);
            }
        }
        if let Some(m) = base {
            movers.insert(f.id, m);
            for c in cs {
                if let Some(&m) = self.meridians.get(&(f.id, c.edge_id)) {
                    self.cone.insert(m, f.id);
                }
            }
        }
        for i in poles {
            let e = edge(i)?;
            let c = &cs[i];
            let [a, b] = c.pcurve.domain().ok()?;
            let p = c.pcurve.evaluate(a).ok()?;
            let q = c.pcurve.evaluate(b).ok()?;

            let v = e.start_vertex_id;
            let origin = source.vertices.iter().find(|vert| vert.id == v)?.point;
            // Rule C. Prove the whole source row represents this one
            // vertex. A short but resolved ring is never consumed here.
            let row = s.iso_curve_v(p.y).ok()?;
            if !row
                .control_points
                .iter()
                .all(|control| control.point().is_ok_and(|x| x.sub(origin).length() <= tol))
            {
                return None;
            }
            let mut arc = image.iso_curve_v(p.y).ok()?;
            if p.x > q.x {
                arc = arc.reversed().ok()?;
            }
            let before = *self.meridians.get(&(f.id, edge((i + 3) % 4)?.id))?;
            let after = *self.meridians.get(&(f.id, edge((i + 1) % 4)?.id))?;
            if v != e.end_vertex_id
                || arc.evaluate(u0).ok()?.sub(movers[&before].moved(origin, d)).length() > tol
                || arc.evaluate(u1).ok()?.sub(movers[&after].moved(origin, d)).length() > tol
            {
                return None;
            }
            if !(0..=16).all(|k| {
                arc.evaluate(u0 + (u1 - u0) * k as f64 / 16.)
                    .is_ok_and(|x| (x.sub(origin).length() - d).abs() <= tol)
            }) {
                return None;
            }
            if self
                .tips
                .insert(
                    e.id,
                    Tip {
                        face: f.id,
                        v,
                        before,
                        after,
                        arc,
                    },
                )
                .is_some()
            {
                return None;
            }
        }
        self.images.insert(f.id, image);
        Some(())
    }
}
impl Expansion {
    pub(super) fn any(&self) -> bool {
        !self.tips.is_empty()
    }
    #[allow(clippy::too_many_arguments)]
    pub(super) fn close(
        &self,
        arcs: &HashMap<(u64, u64), u64>,
        edge_of: &HashMap<(u64, u64), u64>,
        centres: &HashMap<u64, Vec3>,
        verts: &mut Vec<VertexRecord>,
        edges: &mut Vec<EdgeRecord>,
        faces: &mut Vec<FaceRecord>,
        sources: &mut Vec<Option<u64>>,
        d: f64,
        take: &mut dyn FnMut() -> u64,
    ) -> Option<()> {
        let mut ids = BTreeMap::<u64, Vec<u64>>::new();
        for (e, t) in &self.tips {
            let edge = *edge_of.get(&(t.face, *e))?;
            ids.entry(t.v).or_default().push(edge);
        }
        for ((_, v), e) in arcs {
            if let Some(ring) = ids.get_mut(v) {
                ring.push(*e);
            }
        }
        for (v, mut ring) in ids {
            let centre = centres[&v];
            ring.sort_unstable();
            let bounds = ring
                .iter()
                .map(|id| edges.iter().find(|e| e.id == *id).cloned())
                .collect::<Option<Vec<_>>>()?;
            let patch = if let [circle] = bounds.as_slice() {
                cap(centre, d, circle, verts, edges, take)?
            } else {
                let normals = bounds
                    .iter()
                    .map(|e| Some(e.curve.evaluate(e.t0).ok()?.sub(centre).scale(1. / d)))
                    .collect::<Option<Vec<_>>>()?;
                // A parallel of the vertex ball can be a small circle.
                // Fitting the actual arc is essential even when the three
                // contact directions happen to be mutually perpendicular.
                crate::blend::corner::build_general_corner_patch(centre, d, &normals, &bounds, true, None, take).ok()?
            };
            faces.push(patch);
            sources.push(None);
        }
        Some(())
    }
}
// A full turn needs the cap from the parallel to the outward axis.
// Construct the meridian from the rim and the exact pole at centre+d*axis.
fn cap(
    centre: Vec3,
    d: f64,
    rim: &EdgeRecord,
    verts: &mut Vec<VertexRecord>,
    edges: &mut Vec<EdgeRecord>,
    take: &mut dyn FnMut() -> u64,
) -> Option<FaceRecord> {
    if rim.start_vertex_id != rim.end_vertex_id {
        return None;
    }
    let c = crate::recognize_circle(&rim.curve, rim.t0, rim.t1, d * 1e-8)?;
    let z = c.centre.sub(centre);
    let axis = z.normalized().ok()?;
    let start = rim.curve.evaluate(rim.t0).ok()?;
    let x = start.sub(c.centre);
    let meridian = crate::make_arc(
        centre,
        x,
        axis,
        d,
        z.length().atan2(c.radius),
        std::f64::consts::FRAC_PI_2,
    )
    .ok()?;
    let surface = crate::make_revolution(centre, axis, &meridian, std::f64::consts::TAU).ok()?;
    for i in 0..=32 {
        let t = i as f64 / 32.;
        if surface
            .evaluate(t, 0.)
            .ok()?
            .sub(rim.curve.evaluate(rim.t1 - t * (rim.t1 - rim.t0)).ok()?)
            .length()
            > d * 1e-8
        {
            return None;
        }
    }
    let id = take();
    let p = centre.add(axis.scale(d));
    verts.push(VertexRecord { id, point: p });
    let seam = take();
    let pole = take();
    edges.push(EdgeRecord {
        id: seam,
        curve: meridian,
        start_vertex_id: rim.start_vertex_id,
        end_vertex_id: id,
        t0: 0.,
        t1: 1.,
        degenerate: false,
        name: None,
    });
    edges.push(EdgeRecord {
        id: pole,
        curve: crate::make_line(p, p).ok()?,
        start_vertex_id: id,
        end_vertex_id: id,
        t0: 0.,
        t1: 1.,
        degenerate: true,
        name: None,
    });
    let mut co = |edge_id, forward, u, v, s, t| {
        Some(CoedgeRecord {
            id: take(),
            edge_id,
            forward,
            pcurve: crate::sweep_topology::parameter_line(u, v, s, t).ok()?,
        })
    };
    let coedges = vec![
        co(rim.id, false, 0., 0., 1., 0.)?,
        co(seam, true, 1., 0., 1., 1.)?,
        co(pole, true, 1., 1., 0., 1.)?,
        co(seam, false, 0., 1., 0., 0.)?,
    ];
    Some(FaceRecord {
        id: take(),
        surface,
        same_sense: true,
        name: None,
        loops: vec![LoopRecord { id: take(), coedges }],
    })
}
