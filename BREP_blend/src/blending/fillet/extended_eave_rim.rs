//! A straight slab rim can roll onto an earlier concave eave that ends before
//! the rim does. Carry its contact circle to the end planes of the rim. Beyond
//! the pad ends the underside clips that same cylindrical patch.

use super::analyze::{edge_and_faces, face_plane_normal};
use super::edges::resolve_edge_by_point;
use super::*;
use crate::topology::LoopRecord;
use crate::{AnalyticSurface, KernelTolerances};

const ANGLE_BAR: f64 = 1e-8;
type Bounds = [[f64; 2]; 3];

struct SectionFrame {
    origin: Vec3,
    axis: Vec3,
    outward: Vec3,
    up: Vec3,
}

impl SectionFrame {
    fn local(&self, point: Vec3) -> [f64; 3] {
        let d = point.sub(self.origin);
        [d.dot(self.axis), d.dot(self.outward), d.dot(self.up)]
    }

    fn at(&self, x: f64, u: f64, z: f64) -> Vec3 {
        self.origin.add(self.axis.scale(x)).add(self.outward.scale(u)).add(self.up.scale(z))
    }
}

fn plane(face: &FaceRecord) -> bool {
    matches!(face.surface.analytic(), Some(AnalyticSurface::Plane { .. }))
}

fn edge(solid: &BrepSolid, id: u64) -> Option<&EdgeRecord> {
    solid.edges.iter().find(|edge| edge.id == id && !edge.degenerate)
}

fn line_ends(edge: &EdgeRecord, bar: f64) -> Option<[Vec3; 2]> {
    edge.curve.straight_segment(bar)?;
    let a = edge.curve.evaluate(edge.t0).ok()?;
    let b = edge.curve.evaluate(edge.t1).ok()?;
    (a.sub(b).length() > bar).then_some([a, b])
}

fn include(bounds: &mut Bounds, point: [f64; 3]) {
    for (span, coord) in bounds.iter_mut().zip(point) {
        span[0] = span[0].min(coord);
        span[1] = span[1].max(coord);
    }
}

fn rectangle(solid: &BrepSolid, lp: &LoopRecord, frame: &SectionFrame, flat: usize, bar: f64) -> Option<Bounds> {
    if lp.coedges.len() != 4 {
        return None;
    }
    let mut bounds = [[f64::INFINITY, f64::NEG_INFINITY]; 3];
    let mut directions = [0; 3];
    for coedge in &lp.coedges {
        let [a, b] = line_ends(edge(solid, coedge.edge_id)?, bar)?.map(|p| frame.local(p));
        let mut along = (0..3).filter(|&i| (a[i] - b[i]).abs() > bar);
        let axis = along.next()?;
        if along.next().is_some() { return None }
        directions[axis] += 1;
        include(&mut bounds, a);
        include(&mut bounds, b);
    }
    let mut expected = [2; 3];
    expected[flat] = 0;
    (directions == expected && bounds[flat][1] - bounds[flat][0] <= bar).then_some(bounds)
}

fn trim_bounds(solid: &BrepSolid, face: &FaceRecord, frame: &SectionFrame) -> Option<Bounds> {
    let mut bounds = [[f64::INFINITY, f64::NEG_INFINITY]; 3];
    for coedge in face.loops.iter().flat_map(|lp| &lp.coedges) {
        let edge = edge(solid, coedge.edge_id)?;
        for control in &edge.curve.control_points {
            if !(control.w > 0.0) {
                return None;
            }
            include(&mut bounds, frame.local(control.point().ok()?));
        }
    }
    bounds.iter().flatten().all(|n| n.is_finite()).then_some(bounds)
}

fn mate(solid: &BrepSolid, edge_id: u64, own: u64) -> Option<&FaceRecord> {
    let (_, faces) = edge_and_faces(solid, edge_id).ok()?;
    let [a, b] = faces.as_slice() else { return None };
    if a.id == own { Some(*b) } else if b.id == own { Some(*a) } else { None }
}

fn inside(face: &FaceRecord, point: Vec3, bar: f64) -> Option<()> {
    let uv = crate::project_point_to_surface(&face.surface, point).ok()?;
    let param = crate::Vec2 { x: uv.u, y: uv.v };
    (uv.distance <= bar && matches!(crate::parameter_point_in_face(face, param, ANGLE_BAR), Ok(crate::PolygonClass::Inside))).then_some(())
}

fn on(a: f64, b: f64, bar: f64) -> bool { (a - b).abs() <= bar }

fn circular_span(curve: &NurbsCurve, bar: f64) -> Option<crate::analytic_surface::RecognizedCircle> {
    let [a, b, c] = curve.control_points.as_slice() else { return None };
    let [low, high] = curve.domain().ok()?;
    if curve.degree != 2 || curve.knots.as_slice() != [low, low, low, high, high, high] {
        return None;
    }
    let circle = crate::analytic_surface::recognize_circle(curve, low, high, bar)?;
    let scale = a.w.max(b.w).max(c.w);
    let w = [a.w / scale, b.w / scale, c.w / scale];
    let minimum = w.into_iter().fold(1.0, f64::min);
    if !(minimum > 0.0) { return None }
    let p = [a.point().ok()?, b.point().ok()?, c.point().ok()?].map(|p| p.sub(circle.centre));
    if p.iter().any(|p| p.dot(circle.axis).abs() > bar) { return None }
    let dot = |i: usize, j: usize| p[i].dot(p[j]) * w[i] * w[j] - (circle.radius * w[i]) * (circle.radius * w[j]);
    // Coefficients of |Q|² - r²W² in degree four Bernstein form.
    // The positive weights bound W away from zero over the whole span.
    let residual = [dot(0, 0), dot(0, 1), (dot(0, 2) + 2.0 * dot(1, 1)) / 3.0, dot(1, 2), dot(2, 2)];
    residual.into_iter().all(|d| d.abs() <= circle.radius * minimum * minimum * bar).then_some(circle)
}

struct Pad<'a> {
    face: &'a FaceRecord,
    ends: [(u64, u64); 2],
    radius: f64,
}

fn read_pad<'a>(solid: &'a BrepSolid, flat: &FaceRecord, hole: &LoopRecord, frame: &SectionFrame, footprint: Bounds, bar: f64) -> Option<Pad<'a>> {
    let [x, u, _] = footprint;
    let mut rulings = hole.coedges.iter().filter_map(|coedge| {
        let ends = line_ends(edge(solid, coedge.edge_id)?, bar)?;
        ends.iter().all(|&p| on(frame.local(p)[1], u[1], bar)).then_some(coedge.edge_id)
    });
    let ruling = rulings.next()?;
    if rulings.next().is_some() { return None }
    let pad = mate(solid, ruling, flat.id)?;
    let [lp] = pad.loops.as_slice() else { return None };
    if lp.coedges.len() != 4 { return None }
    let sweep = pad.surface.linear_extrusion()?;
    if sweep.direction.normalized().ok()?.cross(frame.axis).length() > ANGLE_BAR { return None }
    let circle = circular_span(&sweep.profile, bar)?;
    let r = circle.radius;
    let [_, center_u, center_z] = frame.local(circle.centre);
    if !(r > bar && on(center_u, u[1], bar) && on(center_z, -r, bar)) { return None }

    // The two rulings bound a quarter circle. Its arc stops on a pair of
    // transverse faces, both strictly inside the rim's extent.
    let mut other_ruling = false;
    let mut end_faces = [None; 2];
    for coedge in lp.coedges.iter().filter(|coedge| coedge.edge_id != ruling) {
        let e = edge(solid, coedge.edge_id)?;
        let a = frame.local(e.curve.evaluate(e.t0).ok()?);
        let b = frame.local(e.curve.evaluate(e.t1).ok()?);
        if let Some(k) = x.iter().position(|&level| on(a[0], level, bar) && on(b[0], level, bar)) {
            let cap = mate(solid, e.id, pad.id)?;
            if end_faces[k].is_some() || !plane(cap) || cap.loops.len() != 1 || line_ends(e, bar).is_some() {
                return None;
            }
            let (_, n) = face_plane_normal(cap, frame.at(x[k], u[1], 0.0)).ok()?;
            if n.dot(frame.axis) * (2.0 * k as f64 - 1.0) < 1.0 - ANGLE_BAR { return None }
            let arc = circular_span(&e.curve, bar)?;
            let [_, cu, cz] = frame.local(arc.centre);
            if !(on(arc.radius, r, bar) && on(cu, center_u, bar) && on(cz, center_z, bar)) { return None }
            end_faces[k] = Some((cap.id, e.id));
        } else {
            line_ends(e, bar)?;
            if other_ruling || ![a, b].iter().all(|p| on(p[1], u[1] - r, bar) && on(p[2], -r, bar)) {
                return None;
            }
            other_ruling = true;
        }
    }
    if !other_ruling { return None }
    Some(Pad { face: pad, ends: [end_faces[0]?, end_faces[1]?], radius: r })
}

fn slab_ends(solid: &BrepSolid, side: &FaceRecord, lp: &LoopRecord, frame: &SectionFrame, width: [f64; 2], length: f64, height: f64, bar: f64) -> Option<[u64; 2]> {
    let mut found = [None; 2];
    for coedge in &lp.coedges {
        let [a, b] = line_ends(edge(solid, coedge.edge_id)?, bar)?.map(|p| frame.local(p));
        let Some(k) = [0.0, length].iter().position(|&x| on(a[0], x, bar) && on(b[0], x, bar)) else { continue };
        let cap = mate(solid, coedge.edge_id, side.id)?;
        let [cap_loop] = cap.loops.as_slice() else { return None };
        if !plane(cap) || found[k].is_some() { return None }
        let [_, cu, cz] = rectangle(solid, cap_loop, frame, 0, bar)?;
        let (_, n) = face_plane_normal(cap, frame.at(a[0], 0.0, height * 0.5)).ok()?;
        if !on(cu[0], width[0], bar) || !on(cu[1], width[1], bar)
            || !on(cz[0], 0.0, bar) || !on(cz[1], height, bar)
            || n.dot(frame.axis) * (2.0 * k as f64 - 1.0) < 1.0 - ANGLE_BAR
        { return None }
        found[k] = Some(cap.id);
    }
    Some([found[0]?, found[1]?])
}

fn circle_area(radius: f64, from: f64, to: f64) -> f64 {
    let primitive = |x: f64| {
        let q = (x / radius).clamp(-1.0, 1.0);
        0.5 * radius * radius * (q * (1.0 - q * q).sqrt() + q.asin())
    };
    primitive(to) - primitive(from)
}

pub(super) fn retry(solid: &BrepSolid, pick: Vec3, r: f64, name: Option<&str>) -> Option<BrepSolid> {
    let [shell] = solid.shells.as_slice() else { return None };
    let bar = KernelTolerances::for_solid(solid, crate::tolerance::DEFAULT_MODEL).model;
    if !solid.kind.is_solid() || solid.genus != 0 || !(r.is_finite() && r > bar) { return None }
    let id = resolve_edge_by_point(solid, pick).ok()?;
    let (selected, mates) = edge_and_faces(solid, id).ok()?;
    let [a, b] = mates.as_slice() else { return None };
    let (floor, side) = match (a.loops.len(), b.loops.len()) {
        (2, 1) => (*a, *b),
        (1, 2) => (*b, *a),
        _ => return None,
    };
    if !plane(floor) || !plane(side) { return None }
    let [p, q] = line_ends(selected, bar)?;
    let length = q.sub(p).length();
    let (_, floor_normal) = face_plane_normal(floor, p).ok()?;
    let (_, outward) = face_plane_normal(side, p).ok()?;
    let up = floor_normal.scale(-1.0);
    let axis = outward.cross(up).normalized().ok()?;
    if outward.dot(up).abs() > ANGLE_BAR || axis.cross(q.sub(p).normalized().ok()?).length() > ANGLE_BAR { return None }
    let origin = if q.sub(p).dot(axis) > 0.0 { p } else { q };
    let frame = SectionFrame { origin, axis, outward, up };
    let (outline, hole) = if floor.loops[0].coedges.iter().any(|c| c.edge_id == id) {
        (&floor.loops[0], &floor.loops[1])
    } else { (&floor.loops[1], &floor.loops[0]) };
    if !outline.coedges.iter().any(|c| c.edge_id == id) { return None }
    let [x, width, z] = rectangle(solid, outline, &frame, 2, bar)?;
    let [sx, side_u, side_z] = rectangle(solid, &side.loops[0], &frame, 1, bar)?;
    let footprint = rectangle(solid, hole, &frame, 2, bar)?;
    let [start, end] = footprint[0];
    let join = footprint[1][1];
    let height = side_z[1];
    if ![x, sx].into_iter().all(|l| on(l[0], 0.0, bar) && on(l[1], length, bar))
        || !on(width[1], 0.0, bar) || !on(z[0], 0.0, bar) || !on(footprint[2][0], 0.0, bar)
        || !on(side_u[0], 0.0, bar) || !on(side_z[0], 0.0, bar)
        || !(start > bar && end < length - bar && footprint[1][0] > width[0] + bar && join < -bar && join > -r + bar)
    { return None }
    let pad = read_pad(solid, floor, hole, &frame, footprint, bar)?;
    let ends = slab_ends(solid, side, &side.loops[0], &frame, width, length, height, bar)?;

    // Offset the plane inwards and the concave circle outwards. Its upper
    // intersection is the only centre inside the slab above its underside.
    let old = pad.radius;
    let center_u = -r;
    let du = center_u - join;
    let dz = ((old + r).powi(2) - du * du).sqrt();
    let center_z = dz - old;
    if !(center_z > bar && center_z < r - bar && center_z + r < height - bar) { return None }
    let touch_u = join + old * du / (old + r);
    let touch_z = -old + old * dz / (old + r);
    let foot = center_u + (r * r - center_z * center_z).sqrt();
    if !(touch_u > join - old + bar && touch_z < -bar && foot > touch_u + bar && foot < -bar) { return None }
    let mid = (start + end) * 0.5;
    let touch = frame.at(mid, touch_u, touch_z);
    inside(pad.face, touch, bar)?;
    inside(side, frame.at(mid, 0.0, center_z), bar)?;
    let (_, n) = face_plane_normal(pad.face, touch).ok()?;
    if n.dot(frame.at(mid, join, -old).sub(touch).normalized().ok()?) < 1.0 - ANGLE_BAR { return None }

    // Positive-weight trim hulls separate every unrelated planar face from
    // the swept ball. The two pad caps and two slab stops are the only
    // transverse trims the section is allowed to cross.
    for (cap_id, arc_id) in pad.ends {
        let cap = shell.faces.iter().find(|face| face.id == cap_id)?;
        let mut upper_boundary = false;
        for coedge in cap.loops[0].coedges.iter().filter(|coedge| coedge.edge_id != arc_id) {
            let [a, b] = line_ends(edge(solid, coedge.edge_id)?, bar)?.map(|p| frame.local(p));
            let [lo, hi] = [a[1].min(b[1]), a[1].max(b[1])];
            if hi < touch_u - bar { continue }
            if upper_boundary || !on(a[2], 0.0, bar) || !on(b[2], 0.0, bar)
                || !on(hi, join, bar) || lo >= touch_u - bar
            { return None }
            upper_boundary = true;
        }
        if !upper_boundary { return None }
    }
    let pad_length = old + r;
    let floor_z = -old - pad_length;
    let allowed = [floor.id, side.id, pad.face.id, pad.ends[0].0, pad.ends[1].0, ends[0], ends[1]];
    for face in shell.faces.iter().filter(|face| !allowed.contains(&face.id)) {
        if !plane(face) { return None }
        let [x, u, z] = trim_bounds(solid, face, &frame)?;
        if !(x[1] < -pad_length - bar || x[0] > length + pad_length + bar
            || u[1] < touch_u.min(-2.0 * r) - bar || u[0] > pad_length + bar
            || z[0] > center_z + r + bar || z[1] < floor_z - bar)
        { return None }
    }

    let angle = (touch_z - center_z).atan2(touch_u - center_u);
    let end_angle = (-center_z / r).asin();
    let pad_angle = (touch_z + old).atan2(touch_u - join);
    let pocket = center_z * -touch_u - circle_area(r, touch_u - center_u, r)
        + old * (join - touch_u) - circle_area(old, touch_u - join, 0.0);
    let wing = center_z * -foot - circle_area(r, foot - center_u, r);
    let mid_length = end - start;
    let end_length = length - mid_length;
    let removed = mid_length * pocket + end_length * wing;
    let area_change = mid_length * (-r * angle - old * (pad_angle - std::f64::consts::FRAC_PI_2) + join - center_z)
        + end_length * (-r * end_angle + foot - center_z) - 2.0 * pocket;
    let measure_bar = 32.0 * bar * (length + old + r);
    let volume_bar = measure_bar * (old + r);
    if !(wing > 0.0 && pocket > wing && removed > volume_bar && solid.validate().is_empty()) { return None }

    // Close the cutter outside the stock. The only cutter face allowed to
    // survive the subtraction is the cylindrical arc above its floor.
    let cutter_x = -pad_length;
    let at = |u, z| frame.at(cutter_x, u, z);
    let arc = make_arc(at(center_u, center_z), outward, up, r, angle, 0.0).ok()?.reversed().ok()?;
    let profile = [
        make_line(at(touch_u, floor_z), at(pad_length, floor_z)).ok()?,
        make_line(at(pad_length, floor_z), at(pad_length, center_z)).ok()?,
        make_line(at(pad_length, center_z), at(0.0, center_z)).ok()?,
        arc,
        make_line(at(touch_u, touch_z), at(touch_u, floor_z)).ok()?,
    ];
    let mut cutter = extrude_profile_brep(&profile, axis, length + 2.0 * pad_length).ok()?;
    let scaffold = super::tool::scaffold_tag(name);
    for face in cutter.shells.iter_mut().flat_map(|shell| &mut shell.faces) {
        face.name = if plane(face) { Some(scaffold.clone()) } else { name.map(str::to_owned) };
    }
    let result = boolean_operation(solid, &cutter, BooleanOperation::Subtract, &BooleanOptions::default()).ok()?;
    let [out] = result.shells.as_slice() else { return None };
    if !result.kind.is_solid() || result.genus != solid.genus || !result.validate().is_empty()
        || out.faces.iter().any(|face| face.name.as_deref().is_some_and(|n| n.starts_with(&scaffold)))
    { return None }
    let before = crate::solid_mass_properties(solid).ok()?;
    let after = crate::solid_mass_properties(&result).ok()?;
    if !on(before.volume - after.volume, removed, volume_bar)
        || !on(after.surface_area - before.surface_area, area_change, measure_bar) { return None }
    if crate::profile::profile_enabled() {
        profile_line!("fillet.extended_eave_rim accepted");
    }
    Some(result)
}

