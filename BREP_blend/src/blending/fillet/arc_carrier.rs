//! A selection whose corner ball lands past the end of an extruded arc
//! (`BREP_FILLET_ARC_CARRIER`, default on; `=0` restores the ordinary ladder).
//!
//! nist-ctc-05 (bench lane, 2026-12-02): a rib extruded from a section with a
//! crown arc of radius 8 meets a hub. The round of the crown/hub curve and the
//! round of the upright rib/hub edge under it meet at a vertex whose third
//! edge, the rib's own crown/side edge, is convex and stays sharp. The ball
//! that sits where the two rounds meet touches the hub, the rib's side plane
//! and the crown's cylinder 0.175 PAST the crown's edge (r·tan of half the
//! turn there): on the cylinder, but outside the face. The crown face's
//! carrier is the extrusion's own patch, an arc of 40 degrees, and past its end
//! the evaluator continues it along its tangent plane, 1.9e-3 off the
//! cylinder at that ball. The corner ball rightly refuses that root
//! ("converged onto a fictitious EXTENSION"), the two-edge miter that needs
//! the ball never starts, and the cutter compositions behind it either refuse
//! or build another body (the pair above came out as each edge's own round with
//! no joint between them, valid, and short of the joint).
//! The same junction with the crown cut from a cylinder primitive, whose
//! carrier is closed, builds: all sixteen edges in one call.
//!
//! So where the network refuses by that class and a mate of a selected edge
//! is an arc of a circular cylinder, that face is given the whole cylinder as
//! its carrier (its trims rebuilt on it from their edges, the body otherwise
//! untouched) and the group is built again on that body. The cylinder IS the
//! face's surface; only the patch standing for it was short.
//!
//! Arc faces at the END vertices of the selected edges are widened too (a
//! round that stops against such a face is closed against it, past its end as
//! well), and a refusal of the group on the widened body is the answer: the
//! ladder is not asked again. So the extruded body builds, or refuses, what
//! the same body made from primitives does.
use super::*;

/// `BREP_FILLET_ARC_CARRIER` (default on).
pub(super) fn on() -> bool {
    crate::switch!("BREP_FILLET_ARC_CARRIER", true)
}

thread_local! {
    // Set while the group is rebuilt on the widened body, so it does not ask again.
    static ACTIVE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Is this the corner ball's (or a station's) "landed on the carrier's
/// fictitious extension" refusal?
pub(super) fn is_carrier_extension(refusal: &KernelRefusal) -> bool {
    matches!(&refusal.class, RefusalClass::UnsupportedGeometry { what } if what == "carrier_extension")
}

/// Runs `build` on `solid` with every arc-of-a-cylinder mate of the selected
/// edges carried by its whole cylinder. `None` where no mate is such an arc,
/// where a trim does not rebuild, or inside such a rebuild already.
pub(super) fn rebuilt_on_whole_cylinders<T>(
    solid: &BrepSolid,
    selected_edge_ids: &[u64],
    build: impl FnOnce(&BrepSolid) -> T,
) -> Option<T> {
    if ACTIVE.with(|active| active.get()) {
        return None;
    }
    let wide = widened(solid, selected_edge_ids)?;
    crate::blend::record_count("count.arc_carrier.rebuilt", 1);
    ACTIVE.with(|active| active.set(true));
    let built = build(&wide);
    ACTIVE.with(|active| active.set(false));
    Some(built)
}

/// The circular cylinder an open ruled patch is an arc of: a point on its
/// axis, the axis' unit direction, the radius, the axial extent of the patch
/// from that point, the unit direction from the axis to the middle of the arc,
/// and the arc's half angle.
struct Arc {
    base: Vec3,
    axis: Vec3,
    radius: f64,
    height: f64,
    middle: Vec3,
    half_angle: f64,
}

/// Samples along the arc that must stand on the circle.
const ARC_SAMPLES: usize = 16;
/// Widest arc taken: past it the patch already holds most of the cylinder,
/// and the seam of the whole one needs room opposite the face.
const WIDEST_HALF_ANGLE: f64 = 0.75 * std::f64::consts::PI;

fn arc_of_cylinder(surface: &crate::NurbsSurface) -> Option<Arc> {
    // Read from the patch itself: an extruded arc may or may not carry an
    // analytic record (a partial revolution of a line does), and either way
    // it is the open arc that falls short.
    let (closed_u, closed_v) = surface.closed_directions().ok()?;
    if closed_u || closed_v {
        return None;
    }
    let [u0, u1] = surface.domain_u().ok()?;
    let [v0, v1] = surface.domain_v().ok()?;
    let at = |s: f64, t: f64, ruled_u: bool| {
        if ruled_u {
            surface.evaluate(u0 + (u1 - u0) * t, v0 + (v1 - v0) * s)
        } else {
            surface.evaluate(u0 + (u1 - u0) * s, v0 + (v1 - v0) * t)
        }
    };
    // The ruled direction: degree one, one span.
    let ruled_u = if surface.degree_u == 1 && surface.control_points.len() == 2 {
        true
    } else if surface.degree_v == 1 && surface.control_points.first().map_or(0, Vec::len) == 2 {
        false
    } else {
        return None;
    };
    let (start, mid, end) = (at(0.0, 0.0, ruled_u).ok()?, at(0.5, 0.0, ruled_u).ok()?, at(1.0, 0.0, ruled_u).ok()?);
    let ruling = at(0.0, 1.0, ruled_u).ok()?.sub(start);
    let height = ruling.length();
    let axis = ruling.normalized().ok()?;
    // The circle through three points of the first rail, in the plane across the axis.
    let (a, b) = (mid.sub(start), end.sub(start));
    if a.dot(axis).abs() > 1e-9 * (1.0 + a.length()) || b.dot(axis).abs() > 1e-9 * (1.0 + b.length()) {
        return None;
    }
    let normal = a.cross(b);
    let area2 = normal.dot(normal);
    if !(area2 > 1e-24) {
        return None;
    }
    let to_centre = b.cross(normal).scale(a.dot(a)).add(normal.cross(a).scale(b.dot(b))).scale(0.5 / area2);
    let base = start.add(to_centre);
    let radius = to_centre.length();
    let bar = 1e-10 * (1.0 + radius);
    for row in [0.0, 1.0] {
        for k in 0..=ARC_SAMPLES {
            let point = at(k as f64 / ARC_SAMPLES as f64, row, ruled_u).ok()?;
            let from = point.sub(base);
            let along = from.dot(axis);
            if (along - row * height).abs() > bar.max(1e-10 * height) || (from.sub(axis.scale(along)).length() - radius).abs() > bar {
                return None;
            }
        }
    }
    let middle = mid.sub(base).normalized().ok()?;
    let half_angle = start.sub(base).normalized().ok()?.dot(middle).clamp(-1.0, 1.0).acos();
    // The patch's own middle must be the arc's middle to the eye (a rational
    // arc's is), so the seam opposite it is clear of the face on both sides.
    let other = end.sub(base).normalized().ok()?.dot(middle).clamp(-1.0, 1.0).acos();
    if (half_angle - other).abs() > 1e-6 || half_angle > WIDEST_HALF_ANGLE {
        return None;
    }
    Some(Arc { base, axis, radius, height, middle, half_angle })
}

fn widened(solid: &BrepSolid, selected_edge_ids: &[u64]) -> Option<BrepSolid> {
    let debug = brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok();
    let mut wide = solid.clone();
    let curves: std::collections::HashMap<u64, (crate::NurbsCurve, f64, f64)> =
        solid.edges.iter().map(|edge| (edge.id, (edge.curve.clone(), edge.t0, edge.t1))).collect();
    // Every face at a selected edge, and every face at one of its END vertices: where a
    // selected edge stops against such an arc (the flat's arc stopping where the other
    // crown begins), the end of its blend is closed against that face, past its end too.
    let ends: std::collections::HashSet<u64> =
        solid.edges.iter().filter(|edge| selected_edge_ids.contains(&edge.id)).flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id]).collect();
    let touching: std::collections::HashSet<u64> =
        solid.edges.iter().filter(|edge| ends.contains(&edge.start_vertex_id) || ends.contains(&edge.end_vertex_id)).map(|edge| edge.id).collect();
    let mut moved = 0usize;
    for face in wide.shells.iter_mut().flat_map(|shell| &mut shell.faces) {
        if !face.loops.iter().flat_map(|l| &l.coedges).any(|coedge| touching.contains(&coedge.edge_id)) {
            continue;
        }
        let Some(arc) = arc_of_cylinder(&face.surface) else {
            if debug {
                eprintln!("arc carrier: face {} is not an open arc of a circular cylinder (degrees {} x {}, analytic {})", face.id, face.surface.degree_u, face.surface.degree_v, face.surface.analytic().is_some());
            }
            continue;
        };
        // The whole cylinder, its seam opposite the middle of the arc, turned so
        // that its normal is the patch's.
        let seam = arc.base.sub(arc.middle.scale(arc.radius));
        let far = seam.add(arc.axis.scale(arc.height));
        let build = |reversed: bool| -> Option<crate::NurbsSurface> {
            let generatrix = if reversed { crate::make_line(far, seam) } else { crate::make_line(seam, far) }.ok()?;
            crate::make_revolution(arc.base, arc.axis, &generatrix, std::f64::consts::TAU).ok()
        };
        let [u0, u1] = face.surface.domain_u().ok()?;
        let [v0, v1] = face.surface.domain_v().ok()?;
        let (um, vm) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let (point, before) = (face.surface.evaluate(um, vm).ok()?, face.surface.normal(um, vm).ok()?);
        let mut cylinder = build(false)?;
        let foot = crate::project_point_to_surface(&cylinder, point).ok()?;
        if cylinder.normal(foot.u, foot.v).ok()?.dot(before) < 0.0 {
            cylinder = build(true)?;
            let foot = crate::project_point_to_surface(&cylinder, point).ok()?;
            if cylinder.normal(foot.u, foot.v).ok()?.dot(before) <= 0.0 {
                return None;
            }
        }
        for coedge in face.loops.iter_mut().flat_map(|l| &mut l.coedges) {
            let (curve, t0, t1) = curves.get(&coedge.edge_id)?;
            let rebuilt = crate::build_pcurve_on_surface_range(&cylinder, curve, *t0, *t1, coedge.forward, crate::pcurve::PCURVE_REFINEMENT_TOLERANCE);
            match rebuilt {
                Ok(pcurve) => coedge.pcurve = pcurve,
                Err(error) => {
                    if debug {
                        eprintln!("arc carrier: face {}'s trim for edge {} does not rebuild on the whole cylinder ({error})", face.id, coedge.edge_id);
                    }
                    return None;
                }
            }
        }
        if debug {
            eprintln!(
                "arc carrier: face {} is {:.2} degrees of a cylinder of radius {:.6}; carried by the whole cylinder",
                face.id,
                2.0 * arc.half_angle.to_degrees(),
                arc.radius
            );
        }
        face.surface = cylinder;
        moved += 1;
    }
    if moved == 0 {
        return None;
    }
    wide.mass_properties_cache = Default::default();
    let issues = wide.validate();
    if !issues.is_empty() {
        if debug {
            eprintln!("arc carrier: the body on whole cylinders does not validate ({})", issues[0].message);
        }
        return None;
    }
    Some(wide)
}
