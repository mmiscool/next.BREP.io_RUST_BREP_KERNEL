//! Where a plane meets the graph z = k x y the dihedral changes sign at
//! the origin. The two rolling centres have different limits there, but
//! both contact rails and the entire circular section have the same limit.
use super::*;
use crate::blend::edge::{boundary_edge_at_vertex, end_face_id, fresh_id_source, trim_edge_at};
use crate::topology::{CoedgeRecord, LoopRecord, VertexRecord};
use crate::{NurbsSurface, Vec4};

struct Saddle {
    origin: Vec3,
    x: Vec3,
    y: Vec3,
    z: Vec3,
    twist: f64,
    width: f64,
    ends: [f64; 2],
}

impl Saddle {
    // Prove a bilinear graph, allowing degree elevation. Its fixed-x
    // boundaries run along v and the edge at x=0 is the whole ruling.
    fn read(edge: &EdgeRecord, plane: &FaceRecord, face: &FaceRecord, radius: f64) -> Option<Self> {
        let p = edge.curve.evaluate(edge.t0).ok()?;
        let q = edge.curve.evaluate(edge.t1).ok()?;
        let y = q.sub(p).normalized().ok()?;
        let z = super::analyze::face_plane_normal(plane, p).ok()?.1;
        let x = y.cross(z).normalized().ok()?;
        let h = p.sub(q).length();
        let surface = &face.surface;
        let (u, v) = (surface.degree_u, surface.degree_v);
        if u == 0 || v == 0 || surface.control_points.len() != u + 1 || surface.control_points[0].len() != v + 1 {
            return None;
        }
        let net = &surface.control_points;
        let weight = net[0][0].w;
        let point = |i: usize, j: usize| net[i][j].point().ok();
        let across = point(u, 0)?.sub(point(0, 0)?);
        let x = x.scale(across.dot(x).signum());
        let width = across.dot(x);
        let along = point(0, v)?.sub(point(0, 0)?).dot(y).signum();
        let (a, b) = if along > 0.0 { (0, v) } else { (v, 0) };
        let m0 = point(u, a)?.sub(p).dot(z) / width;
        let m1 = point(u, b)?.sub(q).dot(z) / width;
        let twist = (m1 - m0) / h;
        if !(width > radius && radius > 0.0 && m0 * m1 < 0.0 && m0.abs().max(m1.abs()) < 0.4
            && (twist * radius).abs() < 0.1 && z.dot(y).abs() < 1e-10) {
            return None;
        }
        // These limits keep the small root of the offset equation
        // isolated and the axial update contractive on both sides.
        let ends = [m0 / twist, m1 / twist];
        if ends[0].abs().min(ends[1].abs()) <= crate::tolerance::DEFAULT_MODEL {
            return None;
        }
        let origin = p.sub(y.scale(ends[0]));
        let band = 1e-10 * h.min(width);
        for (i, row) in net.iter().enumerate() {
            let dx = width * i as f64 / u as f64;
            for (j, c) in row.iter().enumerate() {
                let dy = ends[0] + h * j.abs_diff(a) as f64 / v as f64;
                let expected = origin.add(x.scale(dx)).add(y.scale(dy)).add(z.scale(twist * dx * dy));
                if c.w != weight || c.point().ok()?.sub(expected).length() > band {
                    return None;
                }
            }
        }
        for c in &super::analyze::edge_piece(&edge.curve, edge.t0, edge.t1)?.control_points {
            if c.point().ok()?.sub(origin).cross(y).length() > band {
                return None;
            }
        }
        if super::analyze::face_plane_normal(face, origin).ok()?.1.dot(z) < 1.0 - 1e-10 {
            return None;
        }
        Some(Self { origin, x, y, z, twist, width, ends })
    }

    // Signed ball radius rho. For saddle foot (a,b), q is the length
    // of its graph normal and k*a*b = rho*(1-1/q). Rationalise and solve
    // for a/b, well conditioned right up to b=0. Interpolating the two
    // normals and normalising gives the circular section. Solve for its
    // axial coordinate as well, so the end is cut in the end plane.
    fn section(&self, height: f64, t: f64, rho: f64) -> Option<Vec3> {
        let k = self.twist;
        let (mut b, mut slope) = (height, 0.0);
        for _ in 0..24 {
            let a = b * slope;
            let d = k*k*(a*a + b*b);
            let q = (1.0 + d).sqrt();
            let w = (1.0 + t*t*d).sqrt();
            let next = rho*k*(1.0 + slope*slope) / (q * (1.0 + q));
            let delta = rho*k*(t/w - 1.0/q);
            let axial = height - a*delta;
            if (next - slope).abs() < 1e-14 && (axial - b).abs() < 1e-14 * height.abs().max(1.0) {
                let dx = a + b*delta;
                let dz = rho*t*t*d / (w*(1.0 + w));
                return Some(self.origin.add(self.x.scale(dx)).add(self.y.scale(height)).add(self.z.scale(dz)));
            }
            (b, slope) = (axial, next);
        }
        None
    }

    // Fit in a local frame, then translate. The first row is one
    // point and is represented by a collapsed chart edge.
    fn strip(&self, height: f64, radius: f64) -> Option<NurbsSurface> {
        let rho = radius * (height * self.twist).signum();
        let at = |s: f64, t: f64| self.section(height * s, t, rho);
        let params: Vec<f64> = (0..=16).map(|i| i as f64 / 16.0).collect();
        let fit = |points: Vec<Vec3>| crate::fit::interpolate_curve(&points, 7, &params).ok();
        let mut rows = Vec::new();
        for &s in &params {
            let points = params.iter().map(|&t| Some(at(s, t)?.sub(self.origin))).collect::<Option<Vec<_>>>()?;
            rows.push(fit(points)?);
        }
        let mut net = vec![Vec::new(); params.len()];
        for j in 0..params.len() {
            let column = rows.iter().map(|r| r.control_points.get(j)?.point().ok()).collect::<Option<Vec<_>>>()?;
            let curve = fit(column)?;
            for (row, c) in net.iter_mut().zip(&curve.control_points) {
                row.push(Vec4::from_point(c.point().ok()?.add(self.origin), c.w));
            }
        }
        let knots = &rows[0].knots;
        let patch = NurbsSurface::new(7, 7, knots.clone(), knots.clone(), net).ok()?;
        for i in 0..=32 {
            for j in 0..=32 {
                let (s, t) = (i as f64 / 32.0, j as f64 / 32.0);
                if patch.evaluate(s, t).ok()?.sub(at(s, t)?).length() > 1e-9 {
                    return None;
                }
            }
        }
        Some(patch)
    }
}

impl Saddle {
    // The two horizontal coordinates on the saddle are affine in the
    // original chart. Map the rail control by control in that same chart.
    fn track(&self, face: &FaceRecord, curve: &NurbsCurve) -> Option<NurbsCurve> {
        let surface = &face.surface;
        let [u0, u1] = surface.domain_u().ok()?;
        let [v0, v1] = surface.domain_v().ok()?;
        let p = surface.evaluate(u0, v0).ok()?;
        let dy = surface.evaluate(u0, v1).ok()?.sub(p).dot(self.y);
        let controls = curve.control_points.iter().map(|c| {
            let d = c.point().ok()?.sub(p);
            let u = u0 + (u1 - u0)*d.dot(self.x)/self.width;
            let v = v0 + (v1 - v0)*d.dot(self.y)/dy;
            Some(Vec4::from_point(Vec3::new(u, v, 0.0), c.w))
        }).collect::<Option<_>>()?;
        NurbsCurve::new(curve.degree, curve.knots.clone(), controls).ok()
    }
}

fn traversal(coedge: &CoedgeRecord, forward: bool) -> Option<CoedgeRecord> {
    let mut c = coedge.clone();
    if c.forward != forward {
        c.pcurve = c.pcurve.reversed().ok()?;
        c.forward = forward;
    }
    Some(c)
}

fn record(id: u64, curve: NurbsCurve, start: u64, end: u64) -> EdgeRecord {
    EdgeRecord {
        id, curve, t0: 0.0, t1: 1.0, start_vertex_id: start, end_vertex_id: end,
        degenerate: start == end, name: None,
    }
}

// From the flush point towards one end. Trim the two old end edges
// in place. Both rails start at the same physical vertex, and each strip
// gets its own collapsed chart side there.
fn half(
    solid: &BrepSolid, out: &mut BrepSolid, seam: &EdgeRecord, supports: [&FaceRecord; 2],
    frame: &Saddle, radius: f64, side: usize, tip: u64, take: &mut impl FnMut() -> u64,
    name: Option<&str>,
) -> Option<[CoedgeRecord; 2]> {
    let old = [seam.start_vertex_id, seam.end_vertex_id][side];
    let boundary = |f| boundary_edge_at_vertex(solid, f, old, seam.id).ok();
    let ends = [boundary(supports[0])?, boundary(supports[1])?];
    let id = end_face_id(solid, supports[0].id, supports[1].id, ends[0], ends[1]).ok()?;
    let cap = out.shells[0].faces.iter().find(|f| f.id == id)?;
    if cap.loops.len() != 1 || !matches!(cap.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })) {
        return None;
    }
    super::g2_prism::planar_normal(cap)?;
    let corner = solid.vertices.iter().find(|v| v.id == old)?.point;
    let (_, n) = super::analyze::face_plane_normal(cap, corner).ok()?;
    if n.cross(frame.y).length() > 1e-10 || n.dot(frame.y)*frame.ends[side] <= 0.0 {
        return None;
    }
    if solid.edges.iter().filter(|e| e.start_vertex_id == old || e.end_vertex_id == old).count() != 3 {
        return None;
    }
    let surface = frame.strip(frame.ends[side], radius)?;
    // Require the whole control net on the material side of every
    // unrelated plane. Include the opposite end plane in this test.
    for face in &solid.shells[0].faces {
        if face.id == id || supports.iter().any(|f| f.id == face.id) {
            continue;
        }
        if !matches!(face.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })) {
            return None;
        }
        let (p, normal) = super::analyze::face_plane_normal(face, frame.origin).ok()?;
        for c in surface.control_points.iter().flatten() {
            if c.point().ok()?.sub(p).dot(normal) >= -crate::tolerance::DEFAULT_MODEL {
                return None;
            }
        }
    }
    let rails = [surface.iso_curve_v(0.0).ok()?, surface.iso_curve_v(1.0).ok()?];
    let cut = surface.iso_curve_u(1.0).ok()?;
    let ids = [take(), take(), take(), take()];
    let vertices = [take(), take()];
    let mut outside = Vec::new();
    for i in 0..2 {
        let point = rails[i].evaluate(1.0).ok()?;
        let edge = solid.edges.iter().find(|e| e.id == ends[i])?;
        let hit = crate::project_point_to_curve(&edge.curve, point).ok()?;
        if hit.distance > 1e-9 || !(hit.u > edge.t0 && hit.u < edge.t1) {
            return None;
        }
        out.vertices.push(VertexRecord { id: vertices[i], point });
        trim_edge_at(out, edge.id, hit.u, old, vertices[i]).ok()?;
        let pcurve = if i == 0 {
            super::g2_prism::mapped_on_plane(supports[0], &rails[0])?
        } else {
            frame.track(supports[1], &rails[1])?
        };
        outside.push(CoedgeRecord { id: take(), edge_id: ids[i], forward: true, pcurve });
        out.edges.push(record(ids[i], rails[i].clone(), tip, vertices[i]));
    }

    let cap = out.shells[0].faces.iter_mut().find(|f| f.id == id)?;
    let pcurve = super::g2_prism::mapped_on_plane(cap, &cut)?;
    let coedges = &mut cap.loops[0].coedges;
    let index = coedges.iter().position(|c| ends.contains(&c.edge_id)
        && solid.edges.iter().find(|e| e.id == c.edge_id).is_some_and(|e| {
            (if c.forward { e.end_vertex_id } else { e.start_vertex_id }) == old
        }))?;
    let start = coedges[index].edge_id == ends[0];
    if coedges[(index + 1) % coedges.len()].edge_id != ends[usize::from(start)] {
        return None;
    }
    let across = CoedgeRecord { id: take(), edge_id: ids[2], forward: true, pcurve };
    coedges.insert(index + 1, traversal(&across, start)?);
    out.edges.push(record(ids[2], cut, vertices[0], vertices[1]));
    out.edges.push(record(ids[3], crate::make_line(frame.origin, frame.origin).ok()?, tip, tip));

    let uv = |u, v| Vec3::new(u, v, 0.0);
    let ll = uv(0., 0.);
    let lr = uv(1., 0.);
    let ur = uv(1., 1.);
    let ul = uv(0., 1.);
    let mut border = Vec::new();
    for (i, a, b, forward) in [(0, ll, lr, true), (2, lr, ur, true), (1, ur, ul, false), (3, ul, ll, true)] {
        border.push(CoedgeRecord { id: take(), edge_id: ids[i], forward, pcurve: crate::make_line(a, b).ok()? });
    }
    let same_sense = surface.normal(0.5, 0.5).ok()?.dot(frame.z) > 0.0;
    if !same_sense {
        border.reverse();
        for c in &mut border {
            *c = traversal(c, !c.forward)?;
        }
    }
    if start == same_sense {
        return None;
    }
    out.shells[0].faces.push(FaceRecord {
        id: take(), surface, same_sense, loops: vec![LoopRecord { id: take(), coedges: border }],
        name: name.map(|s| format!("{s}:ROUND_{side}")),
    });
    outside.try_into().ok()
}

pub(super) fn build(solid: &BrepSolid, point: Vec3, radius: f64, name: Option<&str>) -> Option<BrepSolid> {
    if solid.shells.len() != 1 {
        return None;
    }
    let id = super::edges::resolve_edge_by_point(solid, point).ok()?;
    let (edge, faces) = super::analyze::edge_and_faces(solid, id).ok()?;
    let [a, b] = faces.as_slice() else { return None };
    let plane = |f: &FaceRecord| matches!(f.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. }));
    let supports = match (plane(a), plane(b)) {
        (true, false) => [*a, *b],
        (false, true) => [*b, *a],
        _ => return None,
    };
    if faces.iter().any(|f| f.loops.len() != 1 || f.loops[0].coedges.len() != 4) {
        return None;
    }
    super::g2_prism::planar_normal(supports[0])?;
    let frame = Saddle::read(edge, supports[0], supports[1], radius)?;
    let mut take = fresh_id_source(solid);
    let tip = take();
    let mut out = solid.clone();
    out.vertices.push(VertexRecord { id: tip, point: frame.origin });
    let first = half(solid, &mut out, edge, supports, &frame, radius, 0, tip, &mut take, name)?;
    let last = half(solid, &mut out, edge, supports, &frame, radius, 1, tip, &mut take, name)?;
    for i in 0..2 {
        let face = out.shells[0].faces.iter_mut().find(|f| f.id == supports[i].id)?;
        let ring = &mut face.loops[0].coedges;
        let pos = ring.iter().position(|c| c.edge_id == id)?;
        let (near, far) = if ring[pos].forward { (&first, &last) } else { (&last, &first) };
        ring.splice(pos..=pos, [traversal(&near[i], false)?, far[i].clone()]);
    }
    out.edges.retain(|e| e.id != id);
    out.vertices.retain(|v| v.id != edge.start_vertex_id && v.id != edge.end_vertex_id);
    super::analyze::check_loop_self_crossings(&out, "fillet_edges").ok()?;
    super::analyze::check_blend_wall_loops(&out, "fillet_edges").ok()?;
    if !out.validate().is_empty() {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FLUSH_POINT") {
        eprintln!("flush point: both round strips closed");
    }
    Some(out)
}
