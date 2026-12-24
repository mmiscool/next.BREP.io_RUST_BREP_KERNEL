//! `body − drill`, where the drill is a whole cylinder and every body face it
//! reaches is a plane square to its axis that contains the drill's whole
//! section with room to spare: a through hole (or a hole through several
//! walls). Each crossed face gains a circular hole loop and each stretch of
//! material the drill passes gains one cylindrical face on the drill's own
//! side surface, bounded by two of that surface's own circles and its seam.
//!
//! The rule answers only when it can show, in closed form, that the drill
//! touches nothing else:
//! - every other face is clear of the drill by more than the decline margin
//!   (beyond an end along the axis, across a separating direction in the
//!   plane square to the axis, or a parallel cylinder nested with or apart
//!   from the drill);
//! - on a crossed face, every boundary edge stays more than the drill radius
//!   plus the margin from the drill's axis, and the axis point is inside the
//!   face;
//! - the crossed faces alternate entering and leaving material along the
//!   axis, starting and ending outside it.
//! Everything else is declined, including every near-tangent or flush
//! configuration inside the margin.
use super::{Built, Decline};

pub(super) mod parallel_drills;
use crate::classification::{parameter_point_in_face, PolygonClass};
use crate::topology::{
    BrepSolid, CoedgeRecord, EdgeRecord, FaceRecord, HashMap, HashSet, LoopRecord, VertexRecord,
};
use crate::curve::parameter_line;
use crate::{AnalyticSurface, KernelTolerances, NurbsCurve, Vec2, Vec3, Vec4};

/// A whole cylinder as a primitive builds it: one side face on a ruled
/// revolution between two flat caps.
pub(super) struct Drill<'a> {
    pub(super) side: &'a FaceRecord,
    /// The flat cap and its rim edge at the `v = 0` end and at the `v = 1` end.
    pub(super) caps: [(&'a FaceRecord, &'a EdgeRecord); 2],
    /// The side's seam edge.
    seam: &'a EdgeRecord,
    /// The axis point at the side surface's `v = 0` end.
    pub(super) base: Vec3,
    /// Unit, from the `v = 0` end to the `v = 1` end.
    pub(super) axis: Vec3,
    pub(super) radius: f64,
    pub(super) height: f64,
}

impl Drill<'_> {
    pub(super) fn axial(&self, point: Vec3) -> f64 {
        point.sub(self.base).dot(self.axis)
    }

    pub(super) fn radial(&self, point: Vec3) -> Vec3 {
        let offset = point.sub(self.base);
        offset.sub(self.axis.scale(offset.dot(self.axis)))
    }
}

pub(super) fn unit_domain(knots: &[f64], degree: usize) -> bool {
    knots.len() > 2 * degree + 1 && knots[degree] == 0.0 && knots[knots.len() - 1 - degree] == 1.0
}

pub(super) fn recognise(tool: &BrepSolid) -> Result<Drill<'_>, Decline> {
    const NOT: Decline = "the tool is not a whole cylinder";
    let [shell] = tool.shells.as_slice() else { return Err(NOT) };
    if shell.faces.len() != 3 || tool.edges.len() != 3 || tool.vertices.len() != 2 || tool.genus != 0 {
        return Err(NOT);
    }
    let mut sides = shell.faces.iter().filter(|face| super::carrier_kind(&face.surface) == "cylinder");
    let (Some(side), None) = (sides.next(), sides.next()) else { return Err(NOT) };
    let Some(AnalyticSurface::RuledRevolution { frame, rho0, .. }) = side.surface.analytic() else { return Err(NOT) };
    let surface = &side.surface;
    if !side.same_sense
        || side.loops.len() != 1
        || side.loops[0].coedges.len() != 4
        || !unit_domain(&surface.knots_u, surface.degree_u)
        || !unit_domain(&surface.knots_v, surface.degree_v)
    {
        return Err(NOT);
    }
    let at = |u: f64, v: f64| surface.evaluate(u, v).map_err(|_| NOT);
    let (low, high) = (at(0.0, 0.0)?, at(0.0, 1.0)?);
    let generatrix = high.sub(low);
    let mut axis = frame.axis;
    let mut height = generatrix.dot(axis);
    if height < 0.0 {
        axis = axis.scale(-1.0);
        height = -height;
    }
    let base = frame.origin.add(axis.scale(low.sub(frame.origin).dot(axis)));
    let radius = low.sub(base).length();
    let scale = radius.max(height);
    let exact = 1e-10 * scale;
    if !(height > 0.0 && radius > 0.0)
        || generatrix.sub(axis.scale(height)).length() > exact
        || (radius - rho0).abs() > exact
    {
        return Err(NOT);
    }
    let seam = side.loops[0]
        .coedges
        .iter()
        .filter_map(|coedge| tool.edges.iter().find(|edge| edge.id == coedge.edge_id))
        .find(|edge| edge.start_vertex_id != edge.end_vertex_id)
        .ok_or(NOT)?;
    let mut drill = Drill { side, caps: [(side, &tool.edges[0]); 2], seam, base, axis, radius, height };
    // The side's natural normal points away from the axis, so with
    // `same_sense` the material is the inside of the cylinder.
    let middle = at(0.0, 0.5)?;
    let around = at(1.0 / 64.0, 0.5)?.sub(middle);
    if around.cross(generatrix).dot(drill.radial(middle)) <= 0.0 {
        return Err(NOT);
    }
    // The two rims are the side surface's own end circles, each the whole
    // boundary of a flat cap square to the axis.
    let mut ends = [false; 2];
    for cap in shell.faces.iter().filter(|face| !std::ptr::eq(*face, side)) {
        let Some(AnalyticSurface::Plane { origin, u_dir, v_dir, .. }) = cap.surface.analytic() else { return Err(NOT) };
        let normal = u_dir.cross(*v_dir).normalized().map_err(|_| NOT)?;
        let [ring] = cap.loops.as_slice() else { return Err(NOT) };
        let [coedge] = ring.coedges.as_slice() else { return Err(NOT) };
        let Some(rim) = tool.edges.iter().find(|edge| edge.id == coedge.edge_id) else { return Err(NOT) };
        if normal.dot(axis).abs() < 1.0 - 1e-12 || rim.start_vertex_id != rim.end_vertex_id || rim.degenerate {
            return Err(NOT);
        }
        let level = drill.axial(*origin);
        let end = if level.abs() <= exact { 0 } else if (level - height).abs() <= exact { 1 } else { return Err(NOT) };
        if std::mem::replace(&mut ends[end], true) || !side.loops[0].coedges.iter().any(|side_coedge| side_coedge.edge_id == rim.id) {
            return Err(NOT);
        }
        drill.caps[end] = (cap, rim);
        for step in 0..8 {
            let point = rim.curve.evaluate(rim.t0 + (rim.t1 - rim.t0) * step as f64 / 8.0).map_err(|_| NOT)?;
            if (drill.axial(point) - level).abs() > exact || (drill.radial(point).length() - radius).abs() > exact {
                return Err(NOT);
            }
        }
    }
    if !ends[0] || !ends[1] {
        return Err(NOT);
    }
    Ok(drill)
}

/// A body face the drill passes through.
struct Crossing {
    shell: usize,
    face: usize,
    /// Along the drill's axis from its base.
    level: f64,
    /// Whether the face's outward normal points along the axis (the drill
    /// leaves material here) or against it (it enters).
    leaves: bool,
    /// The drill's end (0 its base) that lies on this face, if one does.
    end: Option<usize>,
}

fn control_points(controls: impl Iterator<Item = Vec4>, into: &mut Vec<Vec3>) -> Result<(), Decline> {
    for control in controls {
        if !(control.w > 0.0) {
            return Err("a control point has no positive weight");
        }
        into.push(control.point().map_err(|_| "a control point is not finite")?);
    }
    Ok(())
}

/// A lower bound on the distance from `centre` to the edge, both in one plane
/// square to `axis`.
fn edge_clearance(edge: &EdgeRecord, centre: Vec3, axis: Vec3, scale: f64) -> Result<f64, Decline> {
    const BAD: Decline = "an edge of a crossed face does not evaluate";
    let curve = &edge.curve;
    if curve.degree == 1 && curve.control_points.len() == 2 {
        let start = curve.evaluate(edge.t0).map_err(|_| BAD)?;
        let end = curve.evaluate(edge.t1).map_err(|_| BAD)?;
        return Ok(centre.distance_to_segment_squared(start, end).sqrt());
    }
    if let Some(circle) = crate::recognize_circle(curve, edge.t0, edge.t1, 1e-10 * scale) {
        if circle.axis.dot(axis).abs() > 1.0 - 1e-12 {
            // The whole circle, which the arc is part of.
            let offset = centre.sub(circle.centre);
            let in_plane = offset.sub(axis.scale(offset.dot(axis)));
            return Ok((in_plane.length() - circle.radius).abs());
        }
    }
    // Any other curve lies in the hull of its control points.
    let mut hull = Vec::new();
    control_points(curve.control_points.iter().copied(), &mut hull)?;
    let middle = hull.iter().fold(Vec3::new(0.0, 0.0, 0.0), |sum, point| sum.add(*point)).scale(1.0 / hull.len() as f64);
    let reach = hull.iter().map(|point| point.sub(middle).length()).fold(0.0, f64::max);
    Ok(centre.sub(middle).length() - reach)
}

/// The faces of `body` the drill passes through, lowest first. An error
/// where the drill touches the body in any way the rule does not cover. A
/// drill may end on a face it passes, or up to `flush` beyond it, where the
/// caller gives a `flush`; it then passes the face at its own end.
fn crossings(body: &BrepSolid, drill: &Drill, margin: f64, flush: Option<f64>, policy: &KernelTolerances) -> Result<Vec<Crossing>, Decline> {
    let edges: HashMap<u64, &EdgeRecord> = body.edges.iter().map(|edge| (edge.id, edge)).collect();
    let reach = drill.radius + margin;
    let scale = drill.radius.max(drill.height);
    let mut found = Vec::new();
    let mut hull = Vec::new();
    for (shell_index, shell) in body.shells.iter().enumerate() {
        for (face_index, face) in shell.faces.iter().enumerate() {
            let analytic = face.surface.analytic();
            let plane = match analytic {
                Some(AnalyticSurface::Plane { origin, u_dir, v_dir, .. }) => {
                    Some((*origin, *u_dir, *v_dir, u_dir.cross(*v_dir).normalized().map_err(|_| "a degenerate plane")?))
                }
                _ => None,
            };
            // A parallel cylinder apart from the drill, around it or inside
            // it by more than the margin does not touch it.
            if let Some(AnalyticSurface::RuledRevolution { frame, rho0, rho1, .. }) = analytic {
                if (rho0 - rho1).abs() <= 1e-12 * rho0.abs() && frame.axis.dot(drill.axis).abs() > 1.0 - 1e-12 {
                    let apart = drill.radial(frame.origin).length();
                    if apart > reach + rho0 || apart + reach < *rho0 {
                        continue;
                    }
                }
            }
            // The face lies in the hull of these points: a flat face in the
            // hull of its edges' control points, any other in its patch's.
            hull.clear();
            if plane.is_some() {
                for coedge in face.loops.iter().flat_map(|ring| &ring.coedges) {
                    let edge = edges.get(&coedge.edge_id).ok_or("a coedge names no edge")?;
                    control_points(edge.curve.control_points.iter().copied(), &mut hull)?;
                }
            } else {
                control_points(face.surface.control_points.iter().flatten().copied(), &mut hull)?;
            }
            if hull.is_empty() {
                return Err("a face without geometry");
            }
            if hull.iter().all(|point| drill.axial(*point) > drill.height + margin)
                || hull.iter().all(|point| drill.axial(*point) < -margin)
            {
                continue;
            }
            let radials: Vec<Vec3> = hull.iter().map(|point| drill.radial(*point)).collect();
            let mean = radials.iter().fold(Vec3::new(0.0, 0.0, 0.0), |sum, radial| sum.add(*radial));
            let nearest = radials.iter().copied().min_by(|a, b| a.length_squared().total_cmp(&b.length_squared()));
            let wall = plane.map(|(_, _, _, normal)| normal).filter(|normal| normal.dot(drill.axis).abs() < 1e-12);
            let separated = [Some(mean), nearest, wall, wall.map(|normal| normal.scale(-1.0))].into_iter().flatten().any(|direction| {
                direction.normalized().is_ok_and(|direction| radials.iter().all(|radial| radial.dot(direction) > reach))
            });
            if separated {
                continue;
            }
            // Not shown clear: it must be a flat face square to the axis,
            // strictly between the drill's ends, holding the whole section.
            let Some((origin, u_dir, v_dir, normal)) = plane else { return Err("the drill reaches a face that is not flat") };
            let along = normal.dot(drill.axis);
            if along.abs() < 1.0 - 1e-12 {
                return Err("the drill reaches a flat face not square to its axis");
            }
            let mut level = drill.axial(origin);
            let mut end = None;
            if !(level > margin && level < drill.height - margin) {
                // The face may be past the drill's end by rounding only: the
                // wall is a piece of the drill's side and ends where it does.
                let rounding = 1e-10 * scale;
                let ends_on = |past: f64| flush.is_some_and(|flush| past >= -rounding && past <= flush);
                end = [level, drill.height - level].into_iter().position(ends_on);
                if end.is_none() {
                    return Err("a drill end is flush with or near a face");
                }
                level = level.clamp(0.0, drill.height);
            }
            let centre = drill.base.add(drill.axis.scale(level));
            for coedge in face.loops.iter().flat_map(|ring| &ring.coedges) {
                let edge = edges.get(&coedge.edge_id).ok_or("a coedge names no edge")?;
                if !(edge_clearance(edge, centre, drill.axis, scale)? > reach) {
                    return Err("the hole reaches or nears the boundary of a face");
                }
            }
            // No boundary point is within the drill's reach of the centre, so
            // the whole section is on the side of the boundary the centre is.
            let offset = centre.sub(origin);
            let (uu, uv, vv) = (u_dir.dot(u_dir), u_dir.dot(v_dir), v_dir.dot(v_dir));
            let determinant = uu * vv - uv * uv;
            if !(determinant > 0.0) {
                return Err("a degenerate plane");
            }
            let (pu, pv) = (offset.dot(u_dir), offset.dot(v_dir));
            let parameter = Vec2 { x: (pu * vv - pv * uv) / determinant, y: (pv * uu - pu * uv) / determinant };
            match parameter_point_in_face(face, parameter, policy.model) {
                Ok(PolygonClass::Inside) => {}
                Ok(PolygonClass::Outside) => continue,
                _ => return Err("the drill's axis is not clearly inside or outside a face"),
            }
            found.push(Crossing { shell: shell_index, face: face_index, level, leaves: (along > 0.0) == face.same_sense, end });
        }
    }
    found.sort_by(|a, b| a.level.total_cmp(&b.level));
    if found.is_empty() {
        return Err("the drill crosses no face");
    }
    if found.len() % 2 != 0 {
        return Err("a drill end is inside the body");
    }
    for (index, crossing) in found.iter().enumerate() {
        // A hole joining two shells (through a void) changes the shells.
        if crossing.shell != found[0].shell {
            return Err("the crossed faces are on different shells");
        }
        if crossing.leaves != (index % 2 == 1) {
            return Err("the crossed faces do not alternate");
        }
        if index > 0 && !(crossing.level - found[index - 1].level > margin) {
            return Err("two crossed faces are within the margin");
        }
    }
    Ok(found)
}

/// `curve` (on the plane `origin + u·u_dir + v·v_dir`) in the plane's
/// parameters: an affine map, so the control points map exactly.
pub(super) fn in_plane(curve: &NurbsCurve, origin: Vec3, u_dir: Vec3, v_dir: Vec3) -> Result<NurbsCurve, Decline> {
    let (uu, uv, vv) = (u_dir.dot(u_dir), u_dir.dot(v_dir), v_dir.dot(v_dir));
    let determinant = uu * vv - uv * uv;
    let mut controls = Vec::with_capacity(curve.control_points.len());
    for control in &curve.control_points {
        let offset = control.point().map_err(|_| "a control point is not finite")?.sub(origin);
        let (pu, pv) = (offset.dot(u_dir), offset.dot(v_dir));
        controls.push(Vec4 {
            x: (pu * vv - pv * uv) / determinant * control.w,
            y: (pv * uu - pu * uv) / determinant * control.w,
            z: 0.0,
            w: control.w,
        });
    }
    NurbsCurve::new(curve.degree, curve.knots.clone(), controls).map_err(|_| "a plane pcurve does not build")
}

pub(super) fn subtract(body: &BrepSolid, tool: &BrepSolid, policy: &KernelTolerances) -> Result<Built, Decline> {
    let drill = recognise(tool)?;
    // The decline band: well above every band the pipeline snaps within, so
    // a configuration it could read as touching is never answered here.
    let margin = (1e3 * policy.sew_search).max(1e-4 * drill.radius);
    crossings(body, &drill, margin, None, policy)?;
    // The operands as the pipeline would read them (healed, band seams
    // normalised), and the crossings again on that body.
    let (mut result, _) = super::super::prepared_operands(body, tool, policy).map_err(|_| "operand preparation refuses")?;
    let found = crossings(&result, &drill, margin, None, policy)?;
    let next_vertex = result.vertices.iter().map(|vertex| vertex.id).max().unwrap_or(0) + 1;
    let next_edge = result.edges.iter().map(|edge| edge.id).max().unwrap_or(0) + 1;
    let mut ids = (next_vertex, next_edge);
    let touched_at = append_walls(&mut result, &drill, &found, &mut ids)?;
    let from_body: usize = body.shells.iter().map(|shell| shell.faces.len()).sum();
    super::renumber(&mut result);
    result.mass_properties_cache = Default::default();
    super::super::refresh_derived_genus(&mut result);
    let touched = touched_at.iter().map(|(shell, face)| result.shells[*shell].faces[*face].id).collect();
    // The walls were appended to one shell; every other face is the body's.
    let wall_ids: HashSet<u64> =
        result.shells[found[0].shell].faces.iter().rev().take(found.len() / 2).map(|face| face.id).collect();
    let operand_of = result
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .map(|face| (face.id, u8::from(wall_ids.contains(&face.id))))
        .collect();
    debug_assert_eq!(result.shells.iter().map(|shell| shell.faces.len()).sum::<usize>(), from_body + found.len() / 2);
    Ok(Built { solid: result, touched, operand_of })
}

/// Append to already certified cap faces. New walls come last, so the
/// cap indices remain valid for every disjoint drill in a batch.
fn append_walls(
    result: &mut BrepSolid,
    drill: &Drill,
    found: &[Crossing],
    ids: &mut (u64, u64),
) -> Result<Vec<(usize, usize)>, Decline> {
    const BUILD: Decline = "the hole's geometry does not build";
    let surface = &drill.side.surface;
    let (mut next_vertex, mut next_edge) = *ids;
    // Face, loop and coedge ids are renumbered below.
    let base_circle = surface.iso_curve_v(0.0).map_err(|_| BUILD)?;
    let base_start = surface.evaluate(0.0, 0.0).map_err(|_| BUILD)?;
    let base_quarter = surface.evaluate(0.25, 0.0).map_err(|_| BUILD)?;
    // The seam is cut at each crossing but one at the drill's end.
    let from_base = usize::from(found.first().is_some_and(|crossing| crossing.end == Some(0)));
    let mut walls = Vec::new();
    let mut touched_at: Vec<(usize, usize)> = found.iter().map(|crossing| (crossing.shell, crossing.face)).collect();
    for (wall, pair) in found.chunks(2).enumerate() {
        let mut rims = Vec::new();
        for crossing in pair {
            // The side's base circle moved along the axis into the face's
            // plane: the side's own circle at this level, without the last
            // digits an evaluation at `v` would cost.
            let v = crossing.level / drill.height;
            let shift = drill.axis.scale(crossing.level);
            let circle = moved(&base_circle, shift)?;
            let start = base_start.add(shift);
            let quarter = base_quarter.add(shift);
            let centre = drill.base.add(shift);
            // Whether the circle runs anticlockwise about the axis.
            let anticlockwise = start.sub(centre).cross(quarter.sub(centre)).dot(drill.axis) > 0.0;
            let (vertex_id, edge_id) = (next_vertex, next_edge);
            next_vertex += 1;
            next_edge += 1;
            result.vertices.push(VertexRecord { id: vertex_id, point: start });
            let face = &mut result.shells[crossing.shell].faces[crossing.face];
            let Some(AnalyticSurface::Plane { origin, u_dir, v_dir, .. }) = face.surface.analytic() else { return Err(BUILD) };
            // A hole's loop runs clockwise about the face's outward normal.
            let forward = anticlockwise != crossing.leaves;
            let flat = in_plane(&circle, *origin, *u_dir, *v_dir)?;
            let pcurve = if forward { flat } else { flat.reversed().map_err(|_| BUILD)? };
            face.loops.push(LoopRecord { id: 0, coedges: vec![CoedgeRecord { id: 0, edge_id, forward, pcurve }] });
            // A section edge is named after the two faces it is between,
            // where both have a name.
            let name = match (&face.name, &drill.side.name) {
                // At its own end the drill's rim is the edge.
                _ if crossing.end.is_some() => crossing.end.and_then(|end| drill.caps[end].1.name.clone()),
                // (in the order the two names sort).
                (Some(a), Some(b)) => Some(if a <= b { format!("{a}|{b}") } else { format!("{b}|{a}") }),
                _ => None,
            };
            result.edges.push(EdgeRecord {
                id: edge_id,
                curve: circle,
                t0: 0.0,
                t1: 1.0,
                start_vertex_id: vertex_id,
                end_vertex_id: vertex_id,
                degenerate: false,
                name,
            });
            rims.push((vertex_id, edge_id, v, start));
        }
        let [(low_vertex, low_edge, low_v, low_point), (high_vertex, high_edge, high_v, high_point)] = rims[..] else { return Err(BUILD) };
        let seam_id = next_edge;
        next_edge += 1;
        // The wall's seam is the drill's own seam edge between the two
        // levels, on the drill's curve as the pipeline leaves it: a later
        // operation that lengthens the wall (a blend over the hole's rim)
        // runs the seam on along that curve.
        let (seam_curve, seam_t0, seam_t1) = seam_piece(drill, low_point, high_point)?;
        result.edges.push(EdgeRecord {
            id: seam_id,
            curve: seam_curve,
            t0: seam_t0,
            t1: seam_t1,
            start_vertex_id: low_vertex,
            end_vertex_id: high_vertex,
            degenerate: false,
            // The crossings cut the drill's seam into pieces numbered from
            // its base; this wall's piece is the one after its lower rim.
            // The first piece keeps the seam's name.
            name: drill.seam.name.as_deref().map(|seam| match 2 * wall + 1 - from_base {
                0 => seam.to_string(),
                piece => format!("{seam}_{piece}"),
            }),
        });
        let line = |u0: f64, v0: f64, u1: f64, v1: f64| parameter_line(u0, v0, u1, v1).map_err(|_| BUILD);
        // The drill's side with its sense turned: the mirror of the loop a
        // cylinder primitive's side carries.
        walls.push(FaceRecord {
            id: 0,
            surface: surface.clone(),
            same_sense: false,
            loops: vec![LoopRecord {
                id: 0,
                coedges: vec![
                    CoedgeRecord { id: 0, edge_id: low_edge, forward: false, pcurve: line(1.0, low_v, 0.0, low_v)? },
                    CoedgeRecord { id: 0, edge_id: seam_id, forward: true, pcurve: line(0.0, low_v, 0.0, high_v)? },
                    CoedgeRecord { id: 0, edge_id: high_edge, forward: true, pcurve: line(0.0, high_v, 1.0, high_v)? },
                    CoedgeRecord { id: 0, edge_id: seam_id, forward: false, pcurve: line(1.0, high_v, 1.0, low_v)? },
                ],
            }],
            // Pieces of one face after the first are numbered.
            name: drill.side.name.as_ref().map(|side| if wall == 0 { side.clone() } else { format!("{side}_{wall}") }),
        });
    }
    let Some(shell) = result.shells.get_mut(found[0].shell) else { return Err(BUILD) };
    touched_at.extend((0..walls.len()).map(|wall| (found[0].shell, shell.faces.len() + wall)));
    shell.faces.extend(walls);
    *ids = (next_vertex, next_edge);
    Ok(touched_at)
}

/// The drill's seam curve and the parameters on it of `low` and `high`, the
/// seam's points at a wall's two levels. The seam of a primitive's side is a
/// straight edge from one rim to the other; anything else is declined.
fn seam_piece(drill: &Drill, low: Vec3, high: Vec3) -> Result<(NurbsCurve, f64, f64), Decline> {
    const SEAM: Decline = "the drill's seam is not a straight edge along its axis";
    let seam = drill.seam;
    if seam.curve.degree != 1 || seam.curve.control_points.len() != 2 || seam.degenerate {
        return Err(SEAM);
    }
    let at = |t: f64| seam.curve.evaluate(t).map_err(|_| SEAM);
    let (from, to) = (drill.axial(at(seam.t0)?), drill.axial(at(seam.t1)?));
    if !(to - from > 0.5 * drill.height) {
        return Err(SEAM);
    }
    let parameter = |point: Vec3| seam.t0 + (seam.t1 - seam.t0) * (drill.axial(point) - from) / (to - from);
    let (t0, t1) = (parameter(low), parameter(high));
    let exact = 1e-10 * drill.radius.max(drill.height);
    if !(t0 < t1) || at(t0)?.sub(low).length() > exact || at(t1)?.sub(high).length() > exact {
        return Err(SEAM);
    }
    Ok((seam.curve.clone(), t0, t1))
}

/// `curve` moved by `shift`.
fn moved(curve: &NurbsCurve, shift: Vec3) -> Result<NurbsCurve, Decline> {
    let controls = curve
        .control_points
        .iter()
        .map(|control| Vec4 {
            x: control.x + shift.x * control.w,
            y: control.y + shift.y * control.w,
            z: control.z + shift.z * control.w,
            w: control.w,
        })
        .collect();
    NurbsCurve::new(curve.degree, curve.knots.clone(), controls).map_err(|_| "a moved circle does not build")
}
