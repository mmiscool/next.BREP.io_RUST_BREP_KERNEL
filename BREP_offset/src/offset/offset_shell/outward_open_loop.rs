//! A thin rim can weld to the opening during direct assembly. Retry the
//! difference on fresh operands only where the prism supplies an independent
//! oracle for both the layout and the material on either side of the rim.
use super::super::{
    classify_point, solid::offset_shell_by_boolean, BrepSolid, KernelStage, OffsetShellResultRecord, PointClass,
    MINIMUM_DISTANCE,
};
use super::{recognize, RightPrism, P2};
use crate::{KernelRefusal, RefusalClass};

pub(in super::super) fn retry(
    source: &BrepSolid,
    openings: &[u64],
    distance: f64,
    refusal: &KernelRefusal,
) -> Option<OffsetShellResultRecord> {
    let [opening] = openings else { return None };
    let d = -distance;
    if !(d > MINIMUM_DISTANCE && d <= 2e-3_f64.max(crate::solid_scale(source) * 5e-5))
        || !matches!(refusal.stage, KernelStage::Validate)
        || !matches!(
            refusal.class,
            RefusalClass::DegenerateArrangement { open_edges: 1.., .. }
        )
        || !refusal
            .message
            .starts_with("boolean assembly: completed shell has invalid topology:")
        || !refusal.message.contains(" is open between coedges ")
    {
        return None;
    }
    let tol = MINIMUM_DISTANCE.min(d * 1e-4);
    check_lines(source, tol)?;
    let prism = recognize(source, tol).ok()?;
    let cap = prism.faces.iter().find(|face| face.id == *opening)?;
    let p = cap.loops.first()?.coedges.first()?;
    let uv = p.pcurve.evaluate(p.pcurve.domain().ok()?[0]).ok()?;
    let level = cap.surface.evaluate(uv.x, uv.y).ok()?.sub(prism.origin).dot(prism.axis);
    let normal = cap.surface.normal(uv.x, uv.y).ok()?;
    if !(normal.dot(prism.axis).abs() >= 1.0 - 1e-12 && prism.height > 4.0 * d) {
        return None;
    }
    let floor = if level.abs() <= tol {
        prism.height
    } else if (level - prism.height).abs() <= tol {
        0.0
    } else {
        return None;
    };
    let (area, perimeter) = plan(&prism, d)?;
    let result = offset_shell_by_boolean(source, openings, distance).ok()?;
    let solid = &result.solid;
    let [shell] = solid.shells.as_slice() else { return None };
    let n = prism.outline.len();
    // Two sets of sides and floors, plus one ring in the opening plane.
    if shell.faces.len() != 2 * n + 3
        || result.face_images.len() != shell.faces.len()
        || solid.vertices.len() != 4 * n
        || solid.edges.len() != 6 * n
        || shell.faces.iter().filter(|f| f.loops.len() == 2).count() != 1
        || !solid.validate().is_empty()
    {
        return None;
    }
    check_lines(solid, tol)?;
    // Four more convex than reflex corners. Avoid subtracting two nearly
    // equal volumes when the wall is thin.
    let gain = (perimeter + 4.0 * d) * d;
    let volume = gain * prism.height + (area + gain) * d;
    let surface = 2.0 * (area + gain) + perimeter * prism.height + (perimeter + 8.0 * d) * (prism.height + d);
    let mass = crate::solid_mass_properties(solid).ok()?;
    if !((mass.volume - volume).abs() <= 1e-9 * volume && (mass.surface_area - surface).abs() <= 1e-9 * surface) {
        return None;
    }
    witnesses(&prism, solid, d, Some(floor), tol)?;
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("outward open loop: checked prism difference");
    }
    Some(result)
}

// A simple orthogonal outline without a closing slot or vanishing edge.
// For disjoint straight segments a minimum is attained at an endpoint.
fn plan(prism: &RightPrism<'_>, d: f64) -> Option<(f64, f64)> {
    let points = &prism.outline;
    let n = points.len();
    if prism.faces.len() != n + 2 {
        return None;
    }
    let mut twice_area = 0.0;
    let mut perimeter = 0.0;
    for (i, &a) in points.iter().enumerate() {
        let b = points[(i + 1) % n];
        let run = b.sub(a);
        let next = points[(i + 2) % n].sub(b);
        if !(run.len() > 4.0 * d && run.dot(next).abs() <= 1e-12 * run.len() * next.len()) {
            return None;
        }
        for (j, &p) in points.iter().enumerate() {
            if j != i && j != (i + 1) % n {
                let v = p.sub(a);
                let t = (v.dot(run) / run.dot(run)).clamp(0.0, 1.0);
                if !(v.sub(run.scale(t)).len() > 4.0 * d) {
                    return None;
                }
            }
        }
        twice_area += a.cross(b);
        perimeter += run.len();
    }
    Some((0.5 * twice_area, perimeter))
}

fn witnesses(prism: &RightPrism<'_>, solid: &BrepSolid, d: f64, floor: Option<f64>, tol: f64) -> Option<()> {
    let expect = |p: P2, z: f64, class: PointClass| {
        let point = prism
            .origin
            .add(prism.ex.scale(p.x))
            .add(prism.ey.scale(p.y))
            .add(prism.axis.scale(z));
        (classify_point(point, solid, tol).ok()?.class == class).then_some(())
    };
    let points = &prism.outline;
    let mid = 0.5 * prism.height;
    let normal = |v: P2| P2 { x: v.y, y: -v.x }.scale(d / v.len());
    for (i, &a) in points.iter().enumerate() {
        let b = points[(i + 1) % points.len()];
        let run = b.sub(a);
        let next = points[(i + 2) % points.len()].sub(b);
        let step = normal(run);
        let centre = a.add(run.scale(0.5));
        expect(centre.add(step.scale(0.5)), mid, PointClass::In)?;
        expect(centre.add(step.scale(2.0)), mid, PointClass::Out)?;
        let inside = centre.sub(step.scale(2.0));
        expect(inside, mid, if floor.is_some() { PointClass::Out } else { PointClass::In })?;
        if i == 0 {
            for (end, step) in [(0.0, -d), (prism.height, d)] {
                if floor.is_none() || floor == Some(end) {
                    expect(inside, end + 0.5 * step, PointClass::In)?;
                    expect(inside, end + 2.0 * step, PointClass::Out)?;
                }
            }
        }
        if run.cross(next) < 0.0 {
            let across = normal(next);
            for (x, y) in [(0.5, 0.5), (2.0, 0.5), (0.5, 2.0), (2.0, 2.0)] {
                let class = if x > 1.0 && y > 1.0 {
                    PointClass::Out
                } else {
                    PointClass::In
                };
                expect(b.add(step.scale(x)).add(across.scale(y)), mid, class)?;
            }
        }
    }
    Some(())
}

// On affine carriers a straight trim is fixed by its lifted ends.
fn check_lines(solid: &BrepSolid, tol: f64) -> Option<()> {
    for face in solid.shells.iter().flat_map(|s| &s.faces) {
        if !face.surface.is_affine().ok()? {
            return None;
        }
        for c in face.loops.iter().flat_map(|l| &l.coedges) {
            let edge = solid.edges.iter().find(|e| e.id == c.edge_id)?;
            if edge.degenerate
                || edge.curve.degree != 1
                || edge.curve.control_points.len() != 2
                || c.pcurve.degree != 1
                || c.pcurve.control_points.len() != 2
            {
                return None;
            }
            let [a, b] = c.pcurve.domain().ok()?;
            for (t, u, id) in [
                (edge.t0, if c.forward { a } else { b }, edge.start_vertex_id),
                (edge.t1, if c.forward { b } else { a }, edge.end_vertex_id),
            ] {
                let uv = c.pcurve.evaluate(u).ok()?;
                let lift = face.surface.evaluate(uv.x, uv.y).ok()?;
                let point = edge.curve.evaluate(t).ok()?;
                let vertex = solid.vertices.iter().find(|v| v.id == id)?.point;
                if !(lift.sub(point).length() <= tol && vertex.sub(point).length() <= tol) {
                    return None;
                }
            }
        }
    }
    Some(())
}

// A wide skin band can make the foot on an adjacent cap look like the
// opposite wall of a pinched cavity. Only retry a refused sharp growth
// where the input proves no such pinch and the output is checkable.
pub(in super::super) fn sharp(
    source: &BrepSolid,
    d: f64,
    refusal: &KernelRefusal,
) -> Option<OffsetShellResultRecord> {
    if !matches!(refusal.stage, KernelStage::Select)
        || !matches!(&refusal.class, RefusalClass::UnsupportedGeometry { what } if what == super::super::refusals::TANGENT_OFFSETS)
        || !(d > MINIMUM_DISTANCE && 0.25 * d < super::super::carriers::offset_skin_band(crate::solid_scale(source), -d))
    {
        return None;
    }
    let tol = MINIMUM_DISTANCE.min(d * 1e-4);
    check_lines(source, tol)?;
    let prism = recognize(source, tol).ok()?;
    if !(prism.height > 4.0 * d) {
        return None;
    }
    let (area, perimeter) = plan(&prism, d)?;
    let result = super::super::pipeline::thin_sharp_body(source, d).ok()?;
    let solid = &result.solid;
    let [shell] = solid.shells.as_slice() else { return None };
    let n = prism.outline.len();
    if shell.faces.len() != n + 2
        || result.face_images.len() != shell.faces.len()
        || solid.vertices.len() != 2 * n
        || solid.edges.len() != 3 * n
        || shell.faces.iter().any(|f| f.loops.len() != 1)
        || !solid.validate().is_empty()
    {
        return None;
    }
    check_lines(solid, tol)?;
    let base = area + (perimeter + 4.0 * d) * d;
    let height = prism.height + 2.0 * d;
    let volume = base * height;
    let surface = 2.0 * base + (perimeter + 8.0 * d) * height;
    let mass = crate::solid_mass_properties(solid).ok()?;
    if !((mass.volume - volume).abs() <= 1e-9 * volume && (mass.surface_area - surface).abs() <= 1e-9 * surface) {
        return None;
    }
    witnesses(&prism, solid, d, None, tol)?;
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("thin sharp prism: checked skin retry");
    }
    Some(result)
}
