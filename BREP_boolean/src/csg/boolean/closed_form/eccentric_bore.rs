//! Parallel circular walls with two real crossings can bound a crescent
//! thinner than the ordinary imprint and cap arrangement resolve.
//! A through shaft wholly inside the outer wall gives three axial regions.
//! Each region has a circular-arc profile and the interfaces differ only by
//! the crescent where the shaft protrudes out of the bore.

use super::{BooleanOperation, BooleanOptions, BrepSolid, Vec3};
use super::super::{assemble_fragments, closed_single_shell, BELOW_TOLERANCE_BAND};
use crate::curve::{curve_to_plane_parameters, parameter_line};
use crate::transform_topology::transform_curve;
use crate::{
    make_arc, make_extrusion, make_line, make_plane, AffineTransform, AnalyticSurface, FaceFragmentRecord,
    FaceRecord, FragmentCoedge, FragmentEdgeSource, FragmentLoop, ImprintResultRecord, NurbsCurve, Vec2,
};

struct Wall<'a> {
    face: &'a FaceRecord,
    base: Vec3,
    axis: Vec3,
    height: f64,
    radius: f64,
    outward: bool,
    rims: [u64; 2],
}

/// Each of the full cylinder chart's four sides must be present in the trim.
fn wall(face: &FaceRecord) -> Option<Wall<'_>> {
    let surface = &face.surface;
    let AnalyticSurface::RuledRevolution { frame, rho0, rho1, height } = surface.analytic()? else { return None };
    if (rho0 - rho1).abs() > 1e-12 * rho0 || *rho0 <= 0.0 || *height == 0.0 {
        return None;
    }
    let [lp] = face.loops.as_slice() else { return None };
    let [u0, u1] = surface.domain_u().ok()?;
    let [v0, v1] = surface.domain_v().ok()?;
    let corners = [[u0, v0], [u1, v0], [u1, v1], [u0, v1]];
    let corner = |point: Vec3| corners.iter().position(|&[u, v]| {
        (u - point.x).abs() <= 1e-12 * (u1 - u0) && (v - point.y).abs() <= 1e-12 * (v1 - v0)
    });
    let mut edges = [None; 4];
    for coedge in &lp.coedges {
        let curve = &coedge.pcurve;
        if curve.degree != 1 || curve.control_points.len() != 2 {
            return None;
        }
        let a = corner(curve.control_points[0].point().ok()?)?;
        let b = corner(curve.control_points[1].point().ok()?)?;
        let side = if (a + 1) % 4 == b { a } else if (b + 1) % 4 == a { b } else { return None };
        if edges[side].replace(coedge.edge_id).is_some() {
            return None;
        }
    }
    let [Some(low), Some(seam), Some(high), Some(other)] = edges else { return None };
    if seam != other || low == high || low == seam || high == seam {
        return None;
    }
    let u = (u0 + u1) * 0.5;
    let v = (v0 + v1) * 0.5;
    let point = surface.evaluate(u, v).ok()?;
    let delta = point.sub(frame.origin);
    let radial = delta.sub(frame.axis.scale(delta.dot(frame.axis)));
    let normal = surface.normal(u, v).ok()?;
    let outward = (normal.dot(radial) > 0.0) == face.same_sense;
    let shift = frame.axis.scale(height.min(0.0));
    Some(Wall {
        face, base: frame.origin.add(shift), axis: frame.axis, height: height.abs(),
        radius: *rho0, outward, rims: [low, high],
    })
}

struct Tube<'a> {
    outer: Wall<'a>,
    bore: Wall<'a>,
    caps: [&'a FaceRecord; 2],
}

fn tube(body: &BrepSolid) -> Option<Tube<'_>> {
    let [shell] = body.shells.as_slice() else { return None };
    if body.genus != 1 || shell.faces.len() != 4 || !closed_single_shell(body) {
        return None;
    }
    let mut walls = shell.faces.iter().filter_map(wall);
    let (a, b) = (walls.next()?, walls.next()?);
    if walls.next().is_some() {
        return None;
    }
    let (outer, bore) = if a.radius > b.radius { (a, b) } else { (b, a) };
    let axis = outer.axis;
    let bar = 1e-11 * outer.radius.max(outer.height).max(outer.base.length()).max(1.0);
    let a0 = outer.base;
    let a1 = a0.add(axis.scale(outer.height));
    let b0 = bore.base;
    let b1 = b0.add(bore.axis.scale(bore.height));
    let aligned = a0.sub(b0).length().max(a1.sub(b1).length());
    let reversed = a0.sub(b1).length().max(a1.sub(b0).length());
    if !outer.outward || bore.outward || aligned.min(reversed) > bar {
        return None;
    }
    let mut caps = [None; 2];
    for face in shell.faces.iter().filter(|face| face.id != outer.face.id && face.id != bore.face.id) {
        let (origin, normal) = crate::feature_scale::plane_of(&face.surface).ok()??;
        if normal.cross(axis).length() > 1e-11 {
            return None;
        }
        let [first, second] = face.loops.as_slice() else { return None };
        let [edge_a] = first.coedges.as_slice() else { return None };
        let [edge_b] = second.coedges.as_slice() else { return None };
        let (outer_edge, bore_edge) = if outer.rims.contains(&edge_a.edge_id) {
            (edge_a.edge_id, edge_b.edge_id)
        } else {
            (edge_b.edge_id, edge_a.edge_id)
        };
        if !outer.rims.contains(&outer_edge) || !bore.rims.contains(&bore_edge) {
            return None;
        }
        let outward = if face.same_sense { normal } else { normal.scale(-1.0) };
        let end = if origin.sub(a0).dot(axis).abs() <= bar && outward.dot(axis) < 0.0 {
            0
        } else if origin.sub(a1).dot(axis).abs() <= bar && outward.dot(axis) > 0.0 {
            1
        } else {
            return None;
        };
        if caps[end].replace(face).is_some() {
            return None;
        }
    }
    let [Some(low), Some(high)] = caps else { return None };
    Some(Tube { outer, bore, caps: [low, high] })
}

#[derive(Clone, Copy)]
struct ArcUse {
    id: usize,
    forward: bool,
}

type Ring = Vec<ArcUse>;

fn ring(arcs: &[usize]) -> Ring {
    arcs.iter().map(|&id| ArcUse { id, forward: true }).collect()
}

fn reverse(ring: &[ArcUse]) -> Ring {
    ring.iter().rev().map(|arc| ArcUse { id: arc.id, forward: !arc.forward }).collect()
}

struct Profile {
    arcs: [NurbsCurve; 6],
    bound: f64,
}

impl Profile {
    fn curve(&self, usage: ArcUse, level: f64) -> Option<NurbsCurve> {
        let raw = &self.arcs[usage.id];
        let move_to_level = AffineTransform::new([
            1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, level,
            0.0, 0.0, 0.0, 1.0,
        ]).ok()?;
        let curve = transform_curve(raw, move_to_level).ok()?;
        if usage.forward { Some(curve) } else { curve.reversed().ok() }
    }

    fn cap(&self, rings: &[Ring], level: f64, up: bool, interior_x: f64, source: (u8, u64)) -> Option<FaceFragmentRecord> {
        let corner = Vec3::new(-self.bound, -self.bound, level);
        let x = Vec3::new(1.0, 0.0, 0.0);
        let y = Vec3::new(0.0, 1.0, 0.0);
        let surface = make_plane(corner, x, y, 2.0 * self.bound, 2.0 * self.bound).ok()?;
        let loops = rings.iter().map(|ring| {
            let directed = if up { ring.clone() } else { reverse(ring) };
            let coedges = directed.into_iter().map(|arc| {
                let curve = self.curve(arc, level)?;
                let pcurve = curve_to_plane_parameters(&curve, corner, x, y).ok()?;
                coedge(curve, pcurve)
            }).collect::<Option<Vec<_>>>()?;
            Some(FragmentLoop { coedges })
        }).collect::<Option<Vec<_>>>()?;
        Some(FaceFragmentRecord {
            operand: source.0, source_face_id: source.1, same_sense: up, surface, loops,
            test_point: Vec3::new(interior_x, 0.0, level),
            test_uv: Vec2 { x: interior_x + self.bound, y: self.bound },
            extra_test_points: Vec::new(), order: None,
        })
    }

    fn side(&self, arc: ArcUse, low: f64, high: f64, source: (u8, u64)) -> Option<FaceFragmentRecord> {
        let bottom = self.curve(arc, low)?;
        let top = self.curve(ArcUse { forward: !arc.forward, ..arc }, high)?;
        let [u0, u1] = bottom.domain().ok()?;
        let height = Vec3::new(0.0, 0.0, high - low);
        let surface = make_extrusion(&bottom, height).ok()?;
        let start = bottom.evaluate(u0).ok()?;
        let end = bottom.evaluate(u1).ok()?;
        let u = (u0 + u1) * 0.5;
        let test_point = surface.evaluate(u, 0.5).ok()?;
        let coedges = vec![
            coedge(bottom, parameter_line(u0, 0.0, u1, 0.0).ok()?)?,
            coedge(make_line(end, end.add(height)).ok()?, parameter_line(u1, 0.0, u1, 1.0).ok()?)?,
            coedge(top, parameter_line(u1, 1.0, u0, 1.0).ok()?)?,
            coedge(make_line(start.add(height), start).ok()?, parameter_line(u0, 1.0, u0, 0.0).ok()?)?,
        ];
        Some(FaceFragmentRecord {
            operand: source.0, source_face_id: source.1, surface, same_sense: true,
            loops: vec![FragmentLoop { coedges }], test_point, test_uv: Vec2 { x: u, y: 0.5 },
            extra_test_points: Vec::new(), order: None,
        })
    }
}

fn coedge(curve: NurbsCurve, pcurve: NurbsCurve) -> Option<FragmentCoedge> {
    let [t0, t1] = curve.domain().ok()?;
    let start = curve.evaluate(t0).ok()?;
    let end = curve.evaluate(t1).ok()?;
    Some(FragmentCoedge { source: FragmentEdgeSource::Derived { curve, t0, t1, start, end }, forward: true, pcurve })
}

fn operands<'a>(a: &'a BrepSolid, b: &'a BrepSolid) -> Option<(Tube<'a>, super::through_hole::Drill<'a>)> {
    Some((tube(a)?, super::through_hole::recognise(b).ok()?))
}

pub(in crate::boolean) fn build(
    first: &BrepSolid,
    second: &BrepSolid,
    operation: BooleanOperation,
    options: &BooleanOptions,
) -> Option<BrepSolid> {
    use std::f64::consts::PI;
    let (tube, shaft, tube_body, shaft_body, tube_first) = operands(first, second)
        .map(|(tube, shaft)| (tube, shaft, first, second, true))
        .or_else(|| operands(second, first).map(|(tube, shaft)| (tube, shaft, second, first, false)))?;
    if !super::plain(options) || [first, second].into_iter().any(|solid| {
        !solid.kind.is_solid() || !solid.cells.is_empty() || !solid.validate().is_empty()
    }) {
        return None;
    }
    let origin = tube.outer.base;
    let axis = tube.outer.axis;
    let height = tube.outer.height;
    let outer = tube.outer.radius;
    let bore = tube.bore.radius;
    let radius = shaft.radius;
    let offset = shaft.base.sub(origin);
    let z0 = offset.dot(axis);
    let radial = offset.sub(axis.scale(z0));
    let distance = radial.length();
    let z1 = z0 + axis.dot(shaft.axis) * shaft.height;
    let [low, high] = [z0.min(z1), z0.max(z1)];
    let roundoff = 1e-11 * height.max(outer).max(origin.length()).max(shaft.base.length()).max(1.0);
    if axis.cross(shaft.axis).length() * shaft.height > roundoff
        || distance > BELOW_TOLERANCE_BAND * 10.0
        || distance - (bore - radius).abs() <= 16.0 * roundoff
        || radius + distance >= outer - 16.0 * roundoff
        || low >= -16.0 * roundoff || high <= height + 16.0 * roundoff
    {
        return None;
    }
    let chord_x = 0.5 * (distance + (bore - radius) * (bore + radius) / distance);
    let half_chord = ((bore - chord_x) * (bore + chord_x)).sqrt();
    let alpha = (chord_x / bore).acos();
    let beta = ((chord_x - distance) / radius).acos();
    if !(half_chord > 16.0 * roundoff && alpha.is_finite() && beta.is_finite()) {
        return None;
    }
    let crescent_area = (radius - bore) * (radius + bore) * beta + bore * bore * (beta - alpha) + distance * half_chord;
    let common = crescent_area * height;
    if !common.is_finite() || common <= 0.0 {
        return None;
    }
    let tube_volume = PI * (outer - bore) * (outer + bore) * height;
    let shaft_volume = PI * radius * radius * shaft.height;
    let volume = match (operation, tube_first) {
        (BooleanOperation::Intersect, _) => common,
        (BooleanOperation::Subtract, true) => tube_volume - common,
        (BooleanOperation::Subtract, false) => shaft_volume - common,
        (BooleanOperation::Union, _) => tube_volume + shaft_volume - common,
    };

    // The proof is in model coordinates. Move only assembly above its weld
    // floor so the two arcs sharing a chord keep their own edge records.
    let factor = (8.0 * crate::tolerance::COMMIT_WELD_FLOOR / (distance - (bore - radius).abs())).max(1.0);
    let x = radial.normalized().ok()?;
    let y = axis.cross(x);
    let transform = AffineTransform::new([
        x.x / factor, y.x / factor, axis.x / factor, origin.x,
        x.y / factor, y.y / factor, axis.y / factor, origin.y,
        x.z / factor, y.z / factor, axis.z / factor, origin.z,
        0.0, 0.0, 0.0, 1.0,
    ]).ok()?;
    let x = Vec3::new(1.0, 0.0, 0.0);
    let y = Vec3::new(0.0, 1.0, 0.0);
    let arc = |cx, r, start, end| make_arc(Vec3::new(cx * factor, 0.0, 0.0), x, y, r * factor, start, end).ok();
    // The shaft's right and left arcs, bore's right and left arcs, and the
    // two outer arcs. All are oriented counter-clockwise in their own disk.
    let profile = Profile {
        arcs: [
            arc(distance, radius, -beta, beta)?, arc(distance, radius, beta, 2.0 * PI - beta)?,
            arc(0.0, bore, -alpha, alpha)?, arc(0.0, bore, alpha, 2.0 * PI - alpha)?,
            arc(0.0, outer, 0.0, PI)?, arc(0.0, outer, PI, 2.0 * PI)?,
        ],
        bound: 2.0 * outer * factor,
    };
    let h = height * factor;
    let low = low * factor;
    let high = high * factor;
    let crescent = [vec![ArcUse { id: 0, forward: true }, ArcUse { id: 2, forward: false }]];
    let tube_cut = [ring(&[4, 5]), reverse(&ring(&[0, 3]))];
    let void = vec![ArcUse { id: 1, forward: true }, ArcUse { id: 3, forward: false }];
    let outside_tube = [ring(&[4, 5]), void];
    let source = [(1, shaft.side.id), (1, shaft.side.id), (0, tube.bore.face.id), (0, tube.bore.face.id),
        (0, tube.outer.face.id), (0, tube.outer.face.id)];
    let mut faces = Vec::new();
    let mut sides = |rings: &[Ring], from, to| -> Option<()> {
        for &arc in rings.iter().flatten() {
            faces.push(profile.side(arc, from, to, source[arc.id])?);
        }
        Some(())
    };
    let tube_caps = tube.caps.map(|face| (0, face.id));
    let shaft_caps = if z0 < z1 { shaft.caps } else { [shaft.caps[1], shaft.caps[0]] };
    let shaft_caps = shaft_caps.map(|(face, _)| (1, face.id));
    let shaft_disk = [ring(&[0, 1])];
    let crescent_x = factor * 0.5 * (bore + distance + radius);
    let tube_x = -factor * 0.5 * (outer + bore.max(radius - distance));
    match (operation, tube_first) {
        (BooleanOperation::Intersect, _) => {
            sides(&crescent, 0.0, h)?;
            faces.push(profile.cap(&crescent, 0.0, false, crescent_x, tube_caps[0])?);
            faces.push(profile.cap(&crescent, h, true, crescent_x, tube_caps[1])?);
        }
        (BooleanOperation::Subtract, true) => {
            sides(&tube_cut, 0.0, h)?;
            faces.push(profile.cap(&tube_cut, 0.0, false, tube_x, tube_caps[0])?);
            faces.push(profile.cap(&tube_cut, h, true, tube_x, tube_caps[1])?);
        }
        (BooleanOperation::Subtract, false) | (BooleanOperation::Union, _) => {
            sides(&shaft_disk, low, 0.0)?;
            sides(&shaft_disk, h, high)?;
            if matches!(operation, BooleanOperation::Subtract) {
                sides(&[ring(&[2, 1])], 0.0, h)?;
                faces.push(profile.cap(&crescent, 0.0, true, crescent_x, tube_caps[0])?);
                faces.push(profile.cap(&crescent, h, false, crescent_x, tube_caps[1])?);
            } else {
                sides(&outside_tube, 0.0, h)?;
                faces.push(profile.cap(&tube_cut, 0.0, false, tube_x, tube_caps[0])?);
                faces.push(profile.cap(&tube_cut, h, true, tube_x, tube_caps[1])?);
            }
            faces.push(profile.cap(&shaft_disk, low, false, distance * factor, shaft_caps[0])?);
            faces.push(profile.cap(&shaft_disk, high, true, distance * factor, shaft_caps[1])?);
        }
    }
    let solids = [(0, tube_body), (1, shaft_body)].into_iter().collect();
    let body = assemble_fragments(faces, &solids, &ImprintResultRecord::default(), 1e-9).ok()?;
    let body = crate::transform_brep(&body, transform, false).ok()?;
    let body = crate::accept_sound(body, "eccentric bore").ok()?;
    let measured = crate::solid_mass_properties(&body).ok()?.volume;
    let band = (volume.abs() * 1e-10).max(roundoff * (tube_volume + shaft_volume) / height * 32.0);
    if !measured.is_finite() || (measured - volume).abs() > band
        || !closed_single_shell(&body) || !body.validate().is_empty()
    {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_BOOL") {
        eprintln!("boolean.eccentric_bore: {operation:?}, certified volume {volume:.12e}");
    }
    Some(body)
}
