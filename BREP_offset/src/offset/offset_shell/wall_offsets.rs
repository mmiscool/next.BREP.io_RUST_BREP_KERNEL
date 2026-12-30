//! A shell whose walls have their own thicknesses.
//!
//! The recipe is the textbook one: the solid less its cavity, the openings held where they are
//! (inward), or the grown body less the solid (outward). The cavity keeps the solid's own graph of
//! faces, edges and corners: every wall's surface moves by that wall's thickness, every corner goes
//! to where the moved surfaces around it meet, and every edge is the section of its two moved
//! surfaces, in closed form where there is one. An edge between two walls that join smoothly has no
//! such section; it moves along their common normal, which needs both to have one thickness.
//!
//! A cavity that has not the solid's graph (an edge shrinks away, a thick wall covers a step) is
//! refused by name, and so is anything that cannot be built exactly on these terms.
use super::smooth_sync::{face_normal, uses_are_tangent};
use super::solid::provenance_by_surface;
use super::*;
use crate::offset_reintersect::{edge_seeds, match_marched_rim_direction, reintersect_carriers, MarchPolicy};
use crate::offset_retrim::{boundary_samples, plane_of_surface, rebuild_loop_pcurves, retrim_planar_face, Plane};
use crate::{boolean_operation, interpolate_curve, make_arc, make_line, make_revolution, AnalyticSurface, BooleanOperation, BooleanOptions, KernelRefusal, NurbsCurve, NurbsSurface, OrRefuse, RevolutionFrame, Vec4};
use std::f64::consts::TAU;

const OP: &str = "offset_shell_walls";
const STAGE: KernelStage = KernelStage::Refine;

fn input(what: &'static str, message: String) -> KernelRefusal {
    KernelRefusal::input(KernelStage::Collect, what, format!("{OP}: {message}"))
}

fn refuse(what: &'static str, message: String) -> KernelRefusal {
    KernelRefusal::unsupported(STAGE, what, format!("{OP}: {message}"))
}

/// `source` shelled with the openings `opening_face_ids`, each other face a wall `thickness` thick
/// or, where `walls` names it, as thick as it says there. The sign is [`offset_shell`]'s: positive
/// puts the walls inside the solid, negative outside, one side for all of them. With no opening the
/// result is the closed hollow. Where every wall has one thickness this is [`offset_shell`]
/// ([`offset_shell_closed`] with no opening).
///
/// Refuses two smoothly joined walls of different thicknesses, and a cavity whose faces, edges and
/// corners are not the solid's own, moved.
pub fn offset_shell_walls(source: &BrepSolid, opening_face_ids: &[u64], thickness: f64, walls: &[(u64, f64)]) -> Result<OffsetShellResultRecord, KernelRefusal> {
    let moves = wall_moves(source, opening_face_ids, thickness, walls)?;
    let mut kept = moves.iter().filter(|(id, _)| !opening_face_ids.contains(id)).map(|(_, distance)| *distance);
    let first = kept.next().ok_or_else(|| input("offset_shell_no_retained_face", "every face is an opening".into()))?;
    if kept.all(|distance| distance == first) {
        return if opening_face_ids.is_empty() { offset_shell_closed(source, first) } else { offset_shell(source, opening_face_ids, first) };
    }
    shell_by_moves(source, opening_face_ids, &moves)
}

/// How far each face moves against its outward normal: an opening not at all.
fn wall_moves(source: &BrepSolid, openings: &[u64], thickness: f64, walls: &[(u64, f64)]) -> Result<HashMap<u64, f64>, KernelRefusal> {
    let mut moves: HashMap<u64, f64> = source.shells.iter().flat_map(|shell| &shell.faces).map(|face| (face.id, thickness)).collect();
    for id in openings {
        *moves.get_mut(id).ok_or_else(|| input("opening", format!("the solid has no face {id}")))? = 0.0;
    }
    let mut named = HashMap::default();
    for (id, distance) in walls {
        if openings.contains(id) {
            return Err(input("wall", format!("face {id} is an opening and cannot have a thickness")));
        }
        if named.insert(*id, *distance).is_some_and(|before| before != *distance) {
            return Err(input("wall", format!("face {id} is given two thicknesses")));
        }
        *moves.get_mut(id).ok_or_else(|| input("wall", format!("the solid has no face {id}")))? = *distance;
    }
    let kept: Vec<f64> = moves.iter().filter(|(id, _)| !openings.contains(id)).map(|(_, distance)| *distance).collect();
    if kept.iter().any(|distance| !distance.is_finite() || distance.abs() <= MINIMUM_DISTANCE) {
        return Err(input("thickness", "every thickness must be finite and not zero".into()));
    }
    if kept.iter().any(|distance| *distance > 0.0) && kept.iter().any(|distance| *distance < 0.0) {
        return Err(input("thickness", "the walls must lie all inside the solid or all outside it (one sign)".into()));
    }
    Ok(moves)
}

fn shell_by_moves(source: &BrepSolid, openings: &[u64], moves: &HashMap<u64, f64>) -> Result<OffsetShellResultRecord, KernelRefusal> {
    let inward = moves.values().any(|distance| *distance > 0.0);
    let body = moved_body(source, openings, moves)?;
    let (kept, removed) = if inward { (source, &body) } else { (&body, source) };
    let solid = boolean_operation(kept, removed, BooleanOperation::Subtract, &BooleanOptions::default())
        .map_err(|error| error.with_message(|message| format!("{OP}: the walls could not be cut out: {message}")))?;
    let volume = |solid: &BrepSolid| crate::solid_mass_properties(solid).map(|properties| properties.volume).or_refuse(KernelStage::Validate, "solid_mass_properties");
    let (outer, inner, walls) = (volume(kept)?, volume(removed)?, volume(&solid)?);
    if !((outer - inner - walls).abs() <= 1e-8 * outer) {
        return Err(refuse("offset_shell_walls_volume", format!("the walls' volume {walls} is not the difference of the outside's {outer} and the inside's {inner}")));
    }
    let image = |face: &FaceRecord, role| OffsetShellFaceImageRecord { role, source_face_id: face.id };
    // The body's faces first: the ring on an opening's plane is that opening's wall.
    let mut operands: Vec<(&FaceRecord, OffsetShellFaceImageRecord)> =
        faces(&body).map(|face| (face, image(face, if openings.contains(&face.id) { OffsetFaceRole::Wall } else { OffsetFaceRole::Offset }))).collect();
    operands.extend(faces(source).map(|face| (face, image(face, OffsetFaceRole::Source))));
    let face_images = provenance_by_surface(&solid, &operands, None)?;
    Ok(OffsetShellResultRecord { solid, face_images })
}

fn faces(solid: &BrepSolid) -> impl Iterator<Item = &FaceRecord> {
    solid.shells.iter().flat_map(|shell| &shell.faces)
}

/// A face's moved surface.
struct Support {
    /// Wide enough for the corners and sections to be found on it.
    wide: NurbsSurface,
    shape: Shape,
    distance: f64,
}

enum Shape {
    Flat(Plane),
    /// A cylinder or cone over part of a turn: its frame and the straight line it turns.
    Sector { frame: RevolutionFrame, line: NurbsCurve },
    /// `wide` in the face's own parameters.
    Whole,
}

/// `source` with each face moved by its own distance, on the source's ids.
fn moved_body(source: &BrepSolid, openings: &[u64], moves: &HashMap<u64, f64>) -> Result<BrepSolid, KernelRefusal> {
    let scale = crate::solid_scale(source).max(1.0);
    let tolerance = scale * 1e-9;
    let most = moves.values().fold(0.0f64, |most, distance| most.max(distance.abs()));
    let all: Vec<&FaceRecord> = faces(source).collect();
    let supports = all.iter().map(|face| support(source, face, moves[&face.id], most, scale)).collect::<Result<Vec<_>, _>>()?;

    let mut around_edge = HashMap::<u64, Vec<(usize, &CoedgeRecord)>>::default();
    for (index, face) in all.iter().enumerate() {
        for coedge in face.loops.iter().flat_map(|record| &record.coedges) {
            around_edge.entry(coedge.edge_id).or_default().push((index, coedge));
        }
    }
    smooth_neighbours_agree(&all, &supports, &around_edge)?;
    let mut around_corner = HashMap::<u64, Vec<usize>>::default();
    for edge in &source.edges {
        for corner in [edge.start_vertex_id, edge.end_vertex_id] {
            let found = around_corner.entry(corner).or_default();
            for (index, _) in around_edge.get(&edge.id).into_iter().flatten() {
                if !found.contains(index) {
                    found.push(*index);
                }
            }
        }
    }
    let place = |point: Vec3, around: &[usize]| -> Result<Vec3, KernelRefusal> { meet(&all, &supports, around, point, tolerance, 16.0 * most) };
    let mut on_seam = HashMap::<u64, (&EdgeRecord, usize, &CoedgeRecord)>::default();
    for edge in source.edges.iter().filter(|edge| !edge.degenerate) {
        if let Some([(first, first_use), (second, _)]) = around_edge.get(&edge.id).map(Vec::as_slice) {
            for corner in [edge.start_vertex_id, edge.end_vertex_id].into_iter().filter(|_| first == second) {
                on_seam.entry(corner).or_insert((edge, *first, *first_use));
            }
        }
    }

    let mut body = source.clone();
    body.mass_properties_cache = Default::default();
    body.cells = Default::default();
    for vertex in &mut body.vertices {
        if let Some(around) = around_corner.get(&vertex.id) {
            // Three walls fix a corner; one or two leave it free to slide off the seam it ends.
            vertex.point = match on_seam.get(&vertex.id).filter(|_| around.len() < 3) {
                Some((seam, face, face_use)) => {
                    let other = around.iter().copied().find(|index| index != face);
                    corner_on_seam(&all, &supports, (seam, *face, face_use), other, vertex.point, tolerance, 16.0 * most)?
                }
                None => place(vertex.point, around)?,
            };
        }
    }
    let corners: HashMap<u64, Vec3> = body.vertices.iter().map(|vertex| (vertex.id, vertex.point)).collect();
    for (edge, old) in body.edges.iter_mut().zip(&source.edges) {
        let uses = around_edge.get(&edge.id).ok_or_else(|| input("edge", format!("edge {} bounds no face", old.id)))?;
        let [start, end] = [corners[&old.start_vertex_id], corners[&old.end_vertex_id]];
        let (curve, t0, t1) = moved_edge(&all, &supports, old, uses, start, end, &place, tolerance)?;
        if !old.degenerate {
            keeps_direction(old, &curve, t0, t1, tolerance)?;
        }
        (edge.curve, edge.t0, edge.t1) = (curve, t0, t1);
    }

    let edges: HashMap<u64, EdgeRecord> = body.edges.iter().map(|edge| (edge.id, edge.clone())).collect();
    for ((face, support), old) in body.shells.iter_mut().flat_map(|shell| &mut shell.faces).zip(&supports).zip(&all) {
        let surface = match &support.shape {
            Shape::Flat(plane) => {
                retrim_planar_face(face, plane, &edges, scale, OP)?;
                None
            }
            Shape::Sector { frame, line } => Some(sector_over(frame, line, &boundary_samples(face, &edges, OP)?)?),
            Shape::Whole => Some(support.wide.clone()),
        };
        if let Some(surface) = surface {
            rebuild_loop_pcurves(face, &edges, &surface, tolerance, OP)?;
            if matches!(support.shape, Shape::Whole) {
                keep_own_parameters(face, old, &edges, &surface)?;
            }
            face.surface = surface;
        }
        let area = |face: &FaceRecord| parameter_space_area(face).or_refuse(STAGE, "parameter_space_area");
        if area(face)? * area(old)? <= 0.0 {
            return Err(graph(format!("wall {} turns over", called(old))));
        }
    }
    let issues = body.validate();
    if !issues.is_empty() {
        return Err(graph(format!("the moved walls do not bound a body: {issues:?}")));
    }
    clear_of_walls(source, &body, &all, openings, moves, scale * 1e-7)?;
    let crossings = crate::solid_self_intersections(&body, crate::SelfIntersectionOptions::for_solid(&body)).or_refuse(STAGE, "solid_self_intersections")?;
    if crossings.is_flagged() || !crate::loop_self_crossings(&body).crossings.is_empty() {
        return Err(graph("the moved walls cross each other".into()));
    }
    if crossings.truncated {
        return Err(refuse("offset_shell_walls_unchecked", "the moved walls are too many to check that none crosses another".into()));
    }
    Ok(body)
}

/// The moved surface's own line of the seam `edge` of wall `face`: the same line of its parameters.
fn moved_seam(all: &[&FaceRecord], supports: &[Support], edge: &EdgeRecord, face: usize, face_use: &CoedgeRecord) -> Result<NurbsCurve, KernelRefusal> {
    let surface = &supports[face].wide;
    if matches!(supports[face].shape, Shape::Whole) {
        match level_line(&face_use.pcurve, surface)? {
            Some((true, level)) => return surface.iso_curve_u(level).or_refuse(STAGE, "iso_curve_u"),
            Some((false, level)) => return surface.iso_curve_v(level).or_refuse(STAGE, "iso_curve_v"),
            None => {}
        }
    }
    Err(refuse("offset_shell_walls_seam", format!("the seam {} of wall {} is no line of its parameters", edge.id, called(all[face]))))
}

/// Where the corner at `point`, which ends a seam of a wall, goes: to the place on the moved seam
/// that the `other` moved wall passes through. With no other wall it is a pole or an apex, or a
/// point where a closed wall meets itself, and it keeps its own parameters.
fn corner_on_seam(
    all: &[&FaceRecord],
    supports: &[Support],
    (edge, face, face_use): (&EdgeRecord, usize, &CoedgeRecord),
    other: Option<usize>,
    point: Vec3,
    tolerance: f64,
    reach: f64,
) -> Result<Vec3, KernelRefusal> {
    let Some(other) = other else {
        let ends = face_use.pcurve.domain().or_refuse(STAGE, "domain")?;
        let mut best = (f64::INFINITY, Vec3::default());
        for t in ends {
            let at = face_use.pcurve.evaluate(t).or_refuse(STAGE, "evaluate")?;
            let off = all[face].surface.evaluate(at.x, at.y).or_refuse(STAGE, "evaluate")?.sub(point).length();
            if off < best.0 {
                best = (off, supports[face].wide.evaluate(at.x, at.y).or_refuse(STAGE, "evaluate")?);
            }
        }
        return Ok(best.1);
    };
    let apart = |why: &str| graph(format!("the moved wall {} does not cross the moved seam of wall {} where they met ({why})", called(all[other]), called(all[face])));
    let seam = moved_seam(all, supports, edge, face, face_use)?;
    let [low, high] = seam.domain().or_refuse(STAGE, "domain")?;
    let guess = point.add(first_step(all, supports, &[face, other], point)?);
    let mut t = crate::project_point_to_curve(&seam, guess).or_refuse(STAGE, "project_point_to_curve")?.u;
    for _ in 0..64 {
        let at = seam.derivatives(t, 1).or_refuse(STAGE, "derivatives")?;
        let (foot, normal) = foot(&supports[other].wide, at[0])?;
        let off = foot.sub(at[0]);
        if at[0].sub(point).length() > reach {
            return Err(apart("they meet too far away"));
        }
        let left = gap(off, normal, tolerance);
        if left <= tolerance * 1e-3 {
            return Ok(at[0]);
        }
        let slope = at[1].dot(normal);
        if slope.abs() <= 1e-9 * at[1].length() {
            return Err(apart("they run side by side"));
        }
        let next = (t + off.dot(normal) / slope).clamp(low, high);
        if (next - t).abs() <= 1e-15 * (high - low) {
            return if left <= tolerance { Ok(at[0]) } else { Err(apart("they are apart")) };
        }
        t = next;
    }
    Err(apart("no point was found"))
}

/// A collapsed edge and a seam stay on the line of `old`'s parameters they were on: a projection
/// cannot tell the parameters of a pole or an apex, nor the two sides of a seam.
fn keep_own_parameters(face: &mut FaceRecord, old: &FaceRecord, edges: &HashMap<u64, EdgeRecord>, surface: &NurbsSurface) -> Result<(), KernelRefusal> {
    let mut uses = HashMap::<u64, usize>::default();
    for coedge in old.loops.iter().flat_map(|record| &record.coedges) {
        *uses.entry(coedge.edge_id).or_default() += 1;
    }
    let before = old.loops.iter().flat_map(|record| &record.coedges);
    for (coedge, before) in face.loops.iter_mut().flat_map(|record| &mut record.coedges).zip(before) {
        let edge = &edges[&coedge.edge_id];
        if edge.degenerate {
            coedge.pcurve = before.pcurve.clone();
            continue;
        }
        if uses[&coedge.edge_id] != 2 {
            continue;
        }
        let Some((along_v, level)) = level_line(&before.pcurve, surface)? else { continue };
        // The edge is a piece of the surface's own line, run either way.
        let [d0, d1] = edge.curve.domain().or_refuse(STAGE, "domain")?;
        let at = |t: f64| if along_v { Vec3::new(level, t, 0.0) } else { Vec3::new(t, level, 0.0) };
        let start = edge.curve.evaluate(edge.t0).or_refuse(STAGE, "evaluate")?;
        let off = |t: f64| -> Result<f64, KernelRefusal> { Ok(surface.evaluate(at(t).x, at(t).y).or_refuse(STAGE, "evaluate")?.sub(start).length()) };
        let turned = off(d0 + d1 - edge.t0)? < off(edge.t0)?;
        let own = |t: f64| at(if turned { d0 + d1 - t } else { t });
        let (from, to) = if coedge.forward { (own(edge.t0), own(edge.t1)) } else { (own(edge.t1), own(edge.t0)) };
        coedge.pcurve = make_line(from, to).or_refuse(STAGE, "make_line")?;
    }
    Ok(())
}

/// Whether `pcurve` is a line of one parameter of `surface`: that it runs along v, and the level.
fn level_line(pcurve: &NurbsCurve, surface: &NurbsSurface) -> Result<Option<(bool, f64)>, KernelRefusal> {
    let [a, b] = pcurve.domain().or_refuse(STAGE, "domain")?;
    let at = |t: f64| pcurve.evaluate(t).or_refuse(STAGE, "evaluate");
    let (p, q, m) = (at(a)?, at(b)?, at(0.5 * (a + b))?);
    let level = |values: [f64; 3], [low, high]: [f64; 2]| values.iter().all(|value| (value - values[0]).abs() <= 1e-12 * (high - low));
    if level([p.x, q.x, m.x], surface.domain_u().or_refuse(STAGE, "domain_u")?) {
        return Ok(Some((true, p.x)));
    }
    Ok(level([p.y, q.y, m.y], surface.domain_v().or_refuse(STAGE, "domain_v")?).then_some((false, p.y)))
}

/// Two faces that join smoothly stay joined only if they move alike.
fn smooth_neighbours_agree(all: &[&FaceRecord], supports: &[Support], around_edge: &HashMap<u64, Vec<(usize, &CoedgeRecord)>>) -> Result<(), KernelRefusal> {
    let mut edges: Vec<_> = around_edge.iter().collect();
    edges.sort_by_key(|(id, _)| **id);
    for (_, uses) in edges {
        let [(first, first_use), (second, second_use)] = uses.as_slice() else { continue };
        let (a, b) = (supports[*first].distance, supports[*second].distance);
        if a == b || first == second || !uses_are_tangent(all[*first], first_use, all[*second], second_use)? {
            continue;
        }
        let of = |index: usize| called(all[index]);
        return Err(refuse("offset_shell_walls_smooth", if a == 0.0 || b == 0.0 {
            format!("the opening {} joins wall {} smoothly, so the wall has no end there", of(if a == 0.0 { *first } else { *second }), of(if a == 0.0 { *second } else { *first }))
        } else {
            format!("walls {} and {} join smoothly, so they need one thickness, not {} and {}", of(*first), of(*second), a.abs(), b.abs())
        }));
    }
    Ok(())
}

/// A face by its name, or by its number where it has none.
fn called(face: &FaceRecord) -> String {
    face.name.as_ref().map_or_else(|| face.id.to_string(), |name| format!("`{name}`"))
}

fn graph(message: String) -> KernelRefusal {
    refuse("offset_shell_walls_graph", format!("the cavity does not keep the solid's faces and edges: {message}"))
}

fn support(source: &BrepSolid, face: &FaceRecord, distance: f64, most: f64, scale: f64) -> Result<Support, KernelRefusal> {
    // A cone that slides keeps its shape: its apex is no place too tight to move.
    let slide = cone_slide(face, distance, scale * 1e-9)?;
    if distance != 0.0 && slide.is_none() && (offset_support_collapsed(face, distance)? || carve_folded_support(source, face, distance)?.is_some()) {
        return Err(refuse("offset_shell_walls_fold", format!("wall {} is curved more tightly than its thickness {} allows", called(face), distance.abs())));
    }
    let moved = match slide {
        Some(slide) => {
            let mut slid = face.surface.clone();
            for pole in slid.control_points.iter_mut().flatten() {
                *pole = Vec4::from_point(pole.point().or_refuse(STAGE, "point")?.add(slide), pole.w);
            }
            NurbsSurface::new(slid.degree_u, slid.degree_v, slid.knots_u, slid.knots_v, slid.control_points).or_refuse(STAGE, "new")?
        }
        None => crate::offset_surface(face, distance, 0.0)?,
    };
    // Past the solid's size a corner is refused as too far.
    let margin = 16.0 * most;
    if let Ok(plane) = plane_of_surface(&moved, (scale * 1e-9).max(1e-9), OP) {
        let reach = 2.0 * scale + margin;
        let near = source.vertices.first().map_or(plane.origin, |vertex| vertex.point);
        let foot = near.sub(plane.normal.scale(near.sub(plane.origin).dot(plane.normal)));
        let origin = foot.sub(plane.u_dir.scale(reach)).sub(plane.v_dir.scale(reach));
        let wide = crate::make_plane(origin, plane.u_dir, plane.v_dir, 2.0 * reach, 2.0 * reach).or_refuse(STAGE, "make_plane")?;
        return Ok(Support { wide, shape: Shape::Flat(plane), distance });
    }
    if let Some(AnalyticSurface::Revolution { frame, sweep, generatrix, .. }) = moved.analytic() {
        if let (Some((low, high)), true) = (generatrix.straight_segment(scale * 1e-9), *sweep < TAU - 1e-9) {
            let (low, high) = lengthened(frame, low, high, margin);
            let line = make_line(low, high).or_refuse(STAGE, "make_line")?;
            // Cut open opposite the middle of the wall, where no edge of it runs.
            let away = 0.5 * sweep + 0.5 * TAU;
            let opened = make_line(low.rotate_about_line(frame, away), high.rotate_about_line(frame, away)).or_refuse(STAGE, "make_line")?;
            let wide = make_revolution(frame.origin, frame.axis, &opened, TAU).or_refuse(STAGE, "make_revolution")?;
            return Ok(Support { wide, shape: Shape::Sector { frame: frame.clone(), line }, distance });
        }
    }
    let wide = match moved.analytic() {
        Some(AnalyticSurface::RuledRevolution { frame, .. }) => lengthened_whole(&moved, frame, margin)?,
        _ => moved.clone(),
    };
    Ok(Support { wide, shape: Shape::Whole, distance })
}

/// A cone moved along its normals is the same cone slid along its axis: the slide, for a cone whose
/// surface runs to its apex, which moving the rulings themselves would take past the axis.
fn cone_slide(face: &FaceRecord, distance: f64, tolerance: f64) -> Result<Option<Vec3>, KernelRefusal> {
    let surface = &face.surface;
    let (frame, pointed) = match surface.analytic() {
        Some(AnalyticSurface::RuledRevolution { frame, rho0, rho1, .. }) => (frame, (rho0.abs() <= tolerance) != (rho1.abs() <= tolerance)),
        Some(AnalyticSurface::Revolution { frame, generatrix, .. }) => {
            let on_axis = |point: Vec3| point.sub(frame.origin).cross(frame.axis).length() <= tolerance;
            (frame, generatrix.straight_segment(tolerance).is_some_and(|(low, high)| on_axis(low) != on_axis(high)))
        }
        _ => return Ok(None),
    };
    if distance == 0.0 || !pointed {
        return Ok(None);
    }
    let middle = |[low, high]: [f64; 2]| 0.5 * (low + high);
    let normal = face_normal(face, middle(surface.domain_u().or_refuse(STAGE, "domain_u")?), middle(surface.domain_v().or_refuse(STAGE, "domain_v")?))?;
    let along = normal.dot(frame.axis);
    // A disc is flat: it has no apex to keep.
    Ok((1.0 - along.abs() > 1e-9 && along.abs() > 1e-9).then(|| frame.axis.scale(-distance / along)))
}

trait AboutLine {
    fn rotate_about_line(self, frame: &RevolutionFrame, angle: f64) -> Vec3;
}

impl AboutLine for Vec3 {
    fn rotate_about_line(self, frame: &RevolutionFrame, angle: f64) -> Vec3 {
        frame.origin.add(self.sub(frame.origin).rotate_about(frame.axis, angle))
    }
}

/// The ruling from `low` to `high` run on by `margin` at both ends, a cone's never past its apex.
fn lengthened(frame: &RevolutionFrame, low: Vec3, high: Vec3, margin: f64) -> (Vec3, Vec3) {
    let step = high.sub(low);
    let radius = |point: Vec3| {
        let arm = point.sub(frame.origin);
        arm.sub(frame.axis.scale(arm.dot(frame.axis))).length()
    };
    let (r0, r1) = (radius(low), radius(high));
    let wanted = margin / step.length();
    // Short of the apex by a thousandth of the way there.
    let room = |near: f64, far: f64| if far > near { wanted.min(0.999 * near / (far - near)) } else { wanted };
    (low.sub(step.scale(room(r0, r1))), high.add(step.scale(room(r1, r0))))
}

/// The same for a surface over the whole turn, in its own parameters.
fn lengthened_whole(surface: &NurbsSurface, frame: &RevolutionFrame, margin: f64) -> Result<NurbsSurface, KernelRefusal> {
    if surface.degree_v != 1 || surface.control_points.iter().any(|row| row.len() != 2) {
        return Ok(surface.clone());
    }
    let mut longer = surface.clone();
    let ends = |row: &[Vec4]| -> Result<(Vec3, Vec3), KernelRefusal> { Ok((row[0].point().or_refuse(STAGE, "point")?, row[1].point().or_refuse(STAGE, "point")?)) };
    let (low, high) = ends(&surface.control_points[0])?;
    let (new_low, new_high) = lengthened(frame, low, high, margin);
    let length = high.sub(low).length();
    let (before, after) = (new_low.sub(low).length() / length, new_high.sub(high).length() / length);
    let rows = surface
        .control_points
        .iter()
        .map(|row| {
            let (low, high) = ends(row)?;
            let step = high.sub(low);
            Ok(vec![Vec4::from_point(low.sub(step.scale(before)), row[0].w), Vec4::from_point(high.add(step.scale(after)), row[1].w)])
        })
        .collect::<Result<Vec<_>, KernelRefusal>>()?;
    longer = NurbsSurface::new(longer.degree_u, longer.degree_v, longer.knots_u.clone(), longer.knots_v.clone(), rows).or_refuse(STAGE, "new")?;
    Ok(longer)
}

/// `line` turned about the axis of `frame` just past the turn `points` cover.
fn sector_over(frame: &RevolutionFrame, line: &NurbsCurve, points: &[Vec3]) -> Result<NurbsSurface, KernelRefusal> {
    let angle = |point: Vec3| {
        let arm = point.sub(frame.origin);
        arm.dot(frame.y_axis).atan2(arm.dot(frame.x_axis))
    };
    let mut turns: Vec<f64> = points.iter().map(|point| angle(*point).rem_euclid(TAU)).collect();
    turns.sort_by(f64::total_cmp);
    // The wall is what the widest gap between neighbouring points leaves.
    let mut widest = (turns[0] + TAU - turns[turns.len() - 1], 0);
    for index in 1..turns.len() {
        widest = if turns[index] - turns[index - 1] > widest.0 { (turns[index] - turns[index - 1], index) } else { widest };
    }
    let slack = (0.25 * widest.0).min(0.05);
    let (from, sweep) = (turns[widest.1] - slack, TAU - widest.0 + 2.0 * slack);
    let at = |t: f64| -> Result<Vec3, KernelRefusal> {
        let point = line.evaluate(t).or_refuse(STAGE, "evaluate")?;
        let arm = point.sub(frame.origin);
        // `line` lies in some half-plane of the axis: turn it to `from`.
        Ok(point.rotate_about_line(frame, from - arm.dot(frame.y_axis).atan2(arm.dot(frame.x_axis))))
    };
    let [t0, t1] = line.domain().or_refuse(STAGE, "domain")?;
    let turned = make_line(at(t0)?, at(t1)?).or_refuse(STAGE, "make_line")?;
    make_revolution(frame.origin, frame.axis, &turned, sweep).or_refuse(STAGE, "make_revolution")
}

/// The unit normal of `surface` nearest `point` and the foot there.
fn foot(surface: &NurbsSurface, point: Vec3) -> Result<(Vec3, Vec3), KernelRefusal> {
    let foot = project_point_to_surface(surface, point).or_refuse(STAGE, "project_point_to_surface")?;
    Ok((foot.point, surface.normal(foot.u, foot.v).or_refuse(STAGE, "normal")?))
}

/// How far a point is from a surface it is `off` away from by the foot found on it. A projection
/// places its foot along the surface only to about the root of its accuracy, which moves the point
/// off the surface by nothing: that much of `off` is not counted. More of it means that the point
/// lies past the surface's edge. (So a point past the border of a fitted wall by no more than that,
/// 1e-7 of the size, counts as on it.)
fn gap(off: Vec3, normal: Vec3, tolerance: f64) -> f64 {
    let across = off.dot(normal);
    if off.sub(normal.scale(across)).length() <= tolerance * 100.0 { across.abs() } else { off.length() }
}

/// The least step that satisfies every `normal · step = value`; directions already spanned are
/// skipped.
fn least_step(conditions: &[(Vec3, f64)]) -> Vec3 {
    let mut rows: Vec<(Vec3, f64)> = Vec::new();
    for (normal, value) in conditions {
        let (mut left, mut rest) = (*normal, *value);
        for (row, done) in &rows {
            let part = normal.dot(*row);
            left = left.sub(row.scale(part));
            rest -= part * done;
        }
        let length = left.length();
        if length > 1e-6 {
            rows.push((left.scale(1.0 / length), rest / length));
        }
    }
    rows.iter().fold(Vec3::default(), |sum, (row, value)| sum.add(row.scale(*value)))
}

/// The step that moves `point`, on the faces `around`, by each one's distance along its own normal.
fn first_step(all: &[&FaceRecord], supports: &[Support], around: &[usize], point: Vec3) -> Result<Vec3, KernelRefusal> {
    let moves = around
        .iter()
        .map(|index| {
            let at = project_point_to_surface(&all[*index].surface, point).or_refuse(STAGE, "project_point_to_surface")?;
            Ok((face_normal(all[*index], at.u, at.v)?, -supports[*index].distance))
        })
        .collect::<Result<Vec<_>, KernelRefusal>>()?;
    Ok(least_step(&moves))
}

/// Where a point of the solid on the faces `around` goes: the nearest point on all their moved
/// surfaces, sought from the move the faces' own normals give.
fn meet(all: &[&FaceRecord], supports: &[Support], around: &[usize], point: Vec3, tolerance: f64, reach: f64) -> Result<Vec3, KernelRefusal> {
    let guess = point.add(first_step(all, supports, around, point)?);
    settle(all, supports, around, guess, point, tolerance, reach)
}

/// The common point of the moved surfaces of the faces `around` nearest `guess`, no further than
/// `reach` from `point`.
fn settle(all: &[&FaceRecord], supports: &[Support], around: &[usize], guess: Vec3, point: Vec3, tolerance: f64, reach: f64) -> Result<Vec3, KernelRefusal> {
    let apart = |why: &str| {
        let names: Vec<String> = around.iter().map(|index| called(all[*index])).collect();
        graph(format!("the moved faces {} have no common point where they met ({why})", names.join(", ")))
    };
    let mut now = guess;
    for _ in 0..64 {
        let mut worst = 0.0f64;
        let mut conditions = Vec::new();
        for index in around {
            let (foot, normal) = foot(&supports[*index].wide, now)?;
            worst = worst.max(gap(foot.sub(now), normal, tolerance));
            conditions.push((normal, foot.sub(now).dot(normal)));
        }
        if now.sub(point).length() > reach {
            return Err(apart("they meet too far away"));
        }
        if worst <= tolerance * 1e-3 {
            return Ok(now);
        }
        let step = least_step(&conditions);
        now = now.add(step);
        if step.length() <= tolerance * 1e-4 {
            return if worst <= tolerance { Ok(now) } else { Err(apart("they are apart")) };
        }
    }
    Err(apart("no point was found"))
}

type Place<'a> = &'a dyn Fn(Vec3, &[usize]) -> Result<Vec3, KernelRefusal>;

#[allow(clippy::too_many_arguments)]
fn moved_edge(
    all: &[&FaceRecord],
    supports: &[Support],
    old: &EdgeRecord,
    uses: &[(usize, &CoedgeRecord)],
    start: Vec3,
    end: Vec3,
    place: Place,
    tolerance: f64,
) -> Result<(NurbsCurve, f64, f64), KernelRefusal> {
    let line = || Ok((make_line(start, end).or_refuse(STAGE, "make_line")?, 0.0, 1.0));
    // A straight edge that no section of two surfaces gives must still lie on its own.
    let line_on = |index: usize| {
        let off = project_point_to_surface(&supports[index].wide, start.add(end).scale(0.5)).or_refuse(STAGE, "project_point_to_surface")?.distance;
        if off > tolerance * 100.0 {
            return Err(refuse("offset_shell_walls_seam", format!("the straight edge {} leaves wall {} by {off:.1e}", old.id, called(all[index]))));
        }
        line()
    };
    if old.degenerate {
        let mut point = old.curve.clone();
        for pole in point.control_points_mut() {
            *pole = Vec4::from_point(start, pole.w);
        }
        return Ok((point, old.t0, old.t1));
    }
    let [(first, first_use), (second, second_use)] = uses else {
        return Err(input("non_manifold", format!("edge {} is used {} times", old.id, uses.len())));
    };
    let straight = old.curve.straight_segment(tolerance).is_some();
    if first == second {
        return match moved_seam(all, supports, old, *first, first_use) {
            Ok(seam) => between(seam, old, start, end, tolerance * 100.0),
            Err(_) if straight => line_on(*first),
            Err(error) => Err(error),
        };
    }
    if uses_are_tangent(all[*first], first_use, all[*second], second_use)? {
        if straight {
            return line_on(*first);
        }
        return Ok((circle_moved(all[*first], old, supports[*first].distance, tolerance)?, old.t0, old.t1));
    }
    if matches!((&supports[*first].shape, &supports[*second].shape), (Shape::Flat(_), Shape::Flat(_))) {
        return line();
    }
    let around = [*first, *second];
    // The ends are the moved corners: found again from here they could slide off a seam.
    let along = edge_seeds(old, 9)?;
    let mut seeds = vec![start];
    for point in &along[1..along.len() - 1] {
        seeds.push(place(*point, &around)?);
    }
    seeds.push(end);
    let middle = seeds[4];
    let policy = MarchPolicy { tolerance: tolerance * 100.0, residual_tolerance: tolerance * 1000.0, seeds: seeds.clone() };
    let found = reintersect_carriers(&supports[*first].wide, &supports[*second].wide, &policy)
        .map_err(|error| graph(format!("moved walls {} and {}: {}", called(all[*first]), called(all[*second]), error.describe())))?;
    let section = found.nearest_section(&seeds)?.curve.clone();
    let [d0, d1] = section.domain().or_refuse(STAGE, "domain")?;
    // Exact where the pair has a closed form (its section is the exact curve); a marched section is
    // taken for a circle only where it is one to `tolerance`, and the arc is then that good.
    if let Some(circle) = crate::recognize_circle(&section, d0, d1, tolerance) {
        return Ok((arc_through(circle.centre, circle.axis, start, middle, end, old.start_vertex_id == old.end_vertex_id, old)?, 0.0, 1.0)).and_then(whole_domain);
    }
    if !matches!(found.lane, crate::offset_reintersect::RimLane::Analytic) {
        let route = Route { all, supports, around, old, tolerance };
        return whole_domain((route.edge(section, start, middle, end)?, 0.0, 1.0));
    }
    if old.start_vertex_id == old.end_vertex_id {
        return whole_domain((ring_from(match_marched_rim_direction(section, old)?, old, start, tolerance)?, 0.0, 1.0));
    }
    let (curve, t0, t1) = between(section, old, start, end, tolerance * 1000.0)?;
    let half = curve.evaluate(0.5 * (t0 + t1)).or_refuse(STAGE, "evaluate")?;
    let passes = crate::project_point_to_curve(&curve, middle).or_refuse(STAGE, "project_point_to_curve")?;
    if passes.u < t0 || passes.u > t1 {
        return Err(refuse("offset_shell_walls_arc", format!("edge {} runs over the start of its section (through {half:?})", old.id)));
    }
    Ok((curve, t0, t1))
}

fn whole_domain((curve, _, _): (NurbsCurve, f64, f64)) -> Result<(NurbsCurve, f64, f64), KernelRefusal> {
    let [t0, t1] = curve.domain().or_refuse(STAGE, "domain")?;
    Ok((curve, t0, t1))
}

/// An edge whose section was marched: the march finds the way, and is itself only good to its own
/// tolerance.
struct Route<'a> {
    all: &'a [&'a FaceRecord],
    supports: &'a [Support],
    around: [usize; 2],
    old: &'a EdgeRecord,
    tolerance: f64,
}

impl Route<'_> {
    /// The curve from `start` through `middle` to `end` along `section`, through points that lie on
    /// both moved walls, as many as put the curve between them on both walls too.
    fn edge(&self, section: NurbsCurve, start: Vec3, middle: Vec3, end: Vec3) -> Result<NurbsCurve, KernelRefusal> {
        let closed = self.old.start_vertex_id == self.old.end_vertex_id;
        let section = if closed { match_marched_rim_direction(section, self.old)? } else { section };
        let [d0, d1] = section.domain().or_refuse(STAGE, "domain")?;
        let at = |t: f64| section.evaluate(t).or_refuse(STAGE, "evaluate");
        let near = self.tolerance * 1000.0;
        let loops = at(d0)?.sub(at(d1)?).length() <= near;
        if closed && !loops {
            return Err(graph(format!("the section of closed edge {} is open", self.old.id)));
        }
        let on = |point: Vec3| -> Result<f64, KernelRefusal> {
            let foot = crate::project_point_to_curve(&section, point).or_refuse(STAGE, "project_point_to_curve")?;
            if foot.distance > near {
                return Err(graph(format!("a corner of edge {} lies {:.1e} off it", self.old.id, foot.distance)));
            }
            Ok(foot.u)
        };
        // Where the edge runs, counted on past the place where a closed section begins.
        let turn = d1 - d0;
        let (from, half, to) = (on(start)?, on(middle)?, on(end)?);
        let run = if closed {
            turn
        } else if loops {
            let ahead = |t: f64| (t - from).rem_euclid(turn);
            if ahead(half) <= ahead(to) { ahead(to) } else { ahead(to) - turn }
        } else if (from.min(to)..=from.max(to)).contains(&half) {
            to - from
        } else {
            return Err(refuse("offset_shell_walls_arc", format!("edge {} doubles back on its section", self.old.id)));
        };
        if run == 0.0 {
            return Err(graph(format!("edge {} shrinks to a point", self.old.id)));
        }
        let along = |fraction: f64| {
            let t = from + run * fraction;
            at(if loops { d0 + (t - d0).rem_euclid(turn) } else { t })
        };
        // On two neighbouring branches of a section the walls cross in opposite senses: the cross
        // product of their normals runs with the one and against the other. So an edge that hops
        // to its neighbour changes sense, however close the two run and however well the walls
        // agree between them.
        let sense = |point: Vec3, way: Vec3| -> Result<f64, KernelRefusal> {
            let [a, b] = self.around;
            let across = foot(&self.supports[a].wide, point)?.1.cross(foot(&self.supports[b].wide, point)?.1);
            Ok(across.dot(way) / way.length())
        };
        let hops = || {
            let [a, b] = self.around.map(|index| called(self.all[index]));
            graph(format!("two branches of the edge between moved walls {a} and {b} run too close to follow one"))
        };
        let way = |fraction: f64| -> Result<Vec3, KernelRefusal> {
            let t = from + run * fraction;
            let t = if loops { d0 + (t - d0).rem_euclid(turn) } else { t };
            Ok(section.derivatives(t, 1).or_refuse(STAGE, "derivatives")?[1].scale(run.signum()))
        };
        let halfway = if !loops {
            (half - from) / run
        } else if run > 0.0 {
            (half - from).rem_euclid(turn) / run
        } else {
            (from - half).rem_euclid(turn) / -run
        };
        let ours = sense(middle, way(halfway)?)?;
        // Below this the walls touch rather than cross, and no sense can be read.
        let same = |found: f64| found * ours.signum() > 1e-6;
        let mut worst = f64::INFINITY;
        for count in [32, 64, 128, 256, 512] {
            let mut points = vec![start];
            for k in 1..count {
                let guide = along(k as f64 / count as f64)?;
                // Walls that cross at a shallow angle meet further from the guide than it is from them.
                points.push(settle(self.all, self.supports, &self.around, guide, guide, self.tolerance, near * 100.0)?);
                if !same(sense(points[k], way(k as f64 / count as f64)?)?) {
                    return Err(hops());
                }
            }
            points.push(end);
            let mut chords = vec![0.0];
            for pair in points.windows(2) {
                chords.push(chords[chords.len() - 1] + pair[1].sub(pair[0]).length());
            }
            let length = chords[count];
            chords.iter_mut().for_each(|chord| *chord /= length);
            let curve = interpolate_curve(&points, 5, &chords).or_refuse(STAGE, "interpolate_curve")?;
            worst = 0.0;
            for pair in chords.windows(2) {
                let point = curve.evaluate(0.5 * (pair[0] + pair[1])).or_refuse(STAGE, "evaluate")?;
                for index in self.around {
                    let (foot, normal) = foot(&self.supports[index].wide, point)?;
                    worst = worst.max(gap(foot.sub(point), normal, self.tolerance));
                }
            }
            if worst <= self.tolerance * 10.0 {
                for pair in chords.windows(2) {
                    let passed = curve.derivatives(0.5 * (pair[0] + pair[1]), 1).or_refuse(STAGE, "derivatives")?;
                    if !same(sense(passed[0], passed[1])?) {
                        return Err(hops());
                    }
                }
                return Ok(curve);
            }
        }
        let [a, b] = self.around.map(|index| called(self.all[index]));
        Err(refuse("offset_shell_walls_section", format!("the edge between moved walls {a} and {b} could not be followed closer than {worst:.1e}")))
    }
}

/// The closed `ring` run from `start`, which lies on it: cut there, its two pieces joined at the
/// place where it began.
fn ring_from(ring: NurbsCurve, old: &EdgeRecord, start: Vec3, tolerance: f64) -> Result<NurbsCurve, KernelRefusal> {
    let near = tolerance * 100.0;
    let [d0, d1] = ring.domain().or_refuse(STAGE, "domain")?;
    let [head, tail] = [ring.evaluate(d0).or_refuse(STAGE, "evaluate")?, ring.evaluate(d1).or_refuse(STAGE, "evaluate")?];
    if head.sub(tail).length() > near {
        return Err(graph(format!("the section of closed edge {} is open", old.id)));
    }
    if head.sub(start).length() <= near {
        return Ok(ring);
    }
    let foot = crate::project_point_to_curve(&ring, start).or_refuse(STAGE, "project_point_to_curve")?;
    if foot.distance > near {
        return Err(refuse("offset_shell_walls_ring", format!("the closed edge {} passes {:.1e} from its wall's seam", old.id, foot.distance)));
    }
    let (before, after) = ring.split(foot.u).or_refuse(STAGE, "split")?;
    let mut knots = after.knots[..after.knots.len() - 1].to_vec();
    knots.extend(before.knots[ring.degree + 1..].iter().map(|knot| knot + (d1 - d0)));
    let mut poles = after.control_points.clone();
    // One weight where the pieces join: scaling every pole of a piece leaves its points.
    let ratio = after.control_points[after.control_points.len() - 1].w / before.control_points[0].w;
    poles.extend(before.control_points[1..].iter().map(|pole| Vec4 { x: pole.x * ratio, y: pole.y * ratio, z: pole.z * ratio, w: pole.w * ratio }));
    NurbsCurve::new(ring.degree, knots, poles).or_refuse(STAGE, "new")
}

/// The piece of `curve` from `start` to `end`, both within `near` of it.
fn between(curve: NurbsCurve, old: &EdgeRecord, start: Vec3, end: Vec3, near: f64) -> Result<(NurbsCurve, f64, f64), KernelRefusal> {
    let at = |curve: &NurbsCurve, point: Vec3| -> Result<f64, KernelRefusal> {
        let foot = crate::project_point_to_curve(curve, point).or_refuse(STAGE, "project_point_to_curve")?;
        if foot.distance > near {
            return Err(graph(format!("a corner of edge {} lies {:.1e} off it", old.id, foot.distance)));
        }
        Ok(foot.u)
    };
    let (a, b) = (at(&curve, start)?, at(&curve, end)?);
    if a < b {
        return Ok((curve, a, b));
    }
    let turned = curve.reversed().or_refuse(STAGE, "reversed")?;
    let (a, b) = (at(&turned, start)?, at(&turned, end)?);
    if a < b { Ok((turned, a, b)) } else { Err(graph(format!("edge {} shrinks to a point", old.id))) }
}

/// The arc of the circle about `centre` from `start` through `middle` to `end`, or the whole circle
/// from `start`, run as `old` runs.
fn arc_through(centre: Vec3, axis: Vec3, start: Vec3, middle: Vec3, end: Vec3, closed: bool, old: &EdgeRecord) -> Result<NurbsCurve, KernelRefusal> {
    let arm = start.sub(centre);
    let radius = arm.length();
    let x = arm.scale(1.0 / radius);
    let arc = |axis: Vec3, sweep: f64| make_arc(centre, x, axis.cross(x), radius, 0.0, sweep).or_refuse(STAGE, "make_arc");
    let turn = |axis: Vec3, point: Vec3| {
        let arm = point.sub(centre);
        arm.dot(axis.cross(x)).atan2(arm.dot(x)).rem_euclid(TAU)
    };
    if closed {
        let along = old.curve.derivatives(old.t0, 1).or_refuse(STAGE, "derivatives")?[1];
        return arc(if axis.cross(x).dot(along) >= 0.0 { axis } else { axis.scale(-1.0) }, TAU);
    }
    let axis = if turn(axis, middle) <= turn(axis, end) { axis } else { axis.scale(-1.0) };
    arc(axis, turn(axis, end))
}

/// A circular edge of `face` moved with it along its normal: a circle on the same axis.
fn circle_moved(face: &FaceRecord, old: &EdgeRecord, distance: f64, tolerance: f64) -> Result<NurbsCurve, KernelRefusal> {
    let circle = crate::recognize_circle(&old.curve, old.t0, old.t1, tolerance)
        .ok_or_else(|| refuse("offset_shell_walls_smooth_edge", format!("the smooth edge {} is neither straight nor a circle", old.id)))?;
    let on = old.curve.evaluate(old.t0).or_refuse(STAGE, "evaluate")?;
    let at = project_point_to_surface(&face.surface, on).or_refuse(STAGE, "project_point_to_surface")?;
    let step = face_normal(face, at.u, at.v)?.scale(-distance);
    let grown = 1.0 + step.dot(on.sub(circle.centre)) / (circle.radius * circle.radius);
    if grown <= 1e-9 {
        return Err(graph(format!("the smooth edge {} shrinks to a point", old.id)));
    }
    let along = circle.axis.scale(step.dot(circle.axis));
    let mut moved = old.curve.clone();
    for pole in moved.control_points_mut() {
        let point = pole.point().or_refuse(STAGE, "point")?;
        let arm = point.sub(circle.centre);
        let height = circle.axis.scale(arm.dot(circle.axis));
        *pole = Vec4::from_point(circle.centre.add(arm.sub(height).scale(grown)).add(height).add(along), pole.w);
    }
    Ok(moved)
}

/// An edge that came out reversed, or with no length, has vanished.
fn keeps_direction(old: &EdgeRecord, curve: &NurbsCurve, t0: f64, t1: f64, tolerance: f64) -> Result<(), KernelRefusal> {
    let way = |curve: &NurbsCurve, t0: f64, t1: f64, fraction: f64| -> Result<Vec3, KernelRefusal> {
        Ok(curve.derivatives(t0 + (t1 - t0) * fraction, 1).or_refuse(STAGE, "derivatives")?[1].scale((t1 - t0).signum()))
    };
    let mut length = 0.0;
    let mut last = curve.evaluate(t0).or_refuse(STAGE, "evaluate")?;
    for step in 1..=8 {
        let next = curve.evaluate(t0 + (t1 - t0) * step as f64 / 8.0).or_refuse(STAGE, "evaluate")?;
        length += next.sub(last).length();
        last = next;
    }
    if length <= tolerance * 100.0 {
        return Err(graph(format!("edge {} shrinks to a point", old.id)));
    }
    for fraction in [0.1, 0.5, 0.9] {
        if way(&old.curve, old.t0, old.t1, fraction)?.dot(way(curve, t0, t1, fraction)?) <= 0.0 {
            return Err(graph(format!("edge {} is covered by a neighbouring wall", old.id)));
        }
    }
    Ok(())
}

/// The slab in front of each wall, as deep as its thickness, must hold no point of the moved body's
/// skin. Read where a point's foot falls inside the wall's own edges, on the side the wall moved to:
/// past an edge the walls' extended surfaces decide, and a thin wall's corner may rightly come
/// nearer a thick neighbour than that one's thickness.
///
/// The points are samples, so a skin that dips into a slab between them is not seen here. To get
/// there it must have crossed the wall's moved face or a neighbour's, which
/// `solid_self_intersections` looks for on a mesh of the body: only a dip finer than that mesh
/// escapes both. This finds a cavity too big, never one too small; with every face on its own moved
/// surface and the solid's own graph there is no other way to be too small than an edge or corner
/// on the wrong branch of a section, which `keeps_direction` and `validate` look for.
fn clear_of_walls(source: &BrepSolid, body: &BrepSolid, all: &[&FaceRecord], openings: &[u64], moves: &HashMap<u64, f64>, tolerance: f64) -> Result<(), KernelRefusal> {
    let mut points: Vec<Vec3> = body.vertices.iter().map(|vertex| vertex.point).collect();
    for edge in &body.edges {
        points.extend(edge_seeds(edge, 9)?);
    }
    for face in faces(body).filter(|face| !openings.contains(&face.id)) {
        for seed in source_seeds(body, face.id)? {
            points.push(face.surface.evaluate(seed.x, seed.y).or_refuse(STAGE, "evaluate")?);
        }
        let ([u0, u1], [v0, v1]) = trim_box(face)?;
        for i in 0..7 {
            for j in 0..7 {
                let at = Vec2 { x: u0 + (u1 - u0) * (i as f64 + 0.5) / 7.0, y: v0 + (v1 - v0) * (j as f64 + 0.5) / 7.0 };
                if parameter_point_in_face(face, at, 1e-9).or_refuse(STAGE, "parameter_point_in_face")? == PolygonClass::Inside {
                    points.push(face.surface.evaluate(at.x, at.y).or_refuse(STAGE, "evaluate")?);
                }
            }
        }
    }
    for wall in all.iter().filter(|face| !openings.contains(&face.id)) {
        let distance = moves[&wall.id];
        let bounds: HashSet<u64> = wall.loops.iter().flat_map(|record| &record.coedges).map(|coedge| coedge.edge_id).collect();
        let bounds: Vec<&EdgeRecord> = source.edges.iter().filter(|edge| bounds.contains(&edge.id) && !edge.degenerate).collect();
        // A foot on the wall's own edge decides nothing.
        let strictly_inside = |foot: Vec3| -> Result<bool, KernelRefusal> {
            for edge in &bounds {
                if crate::project_point_to_curve(&edge.curve, foot).or_refuse(STAGE, "project_point_to_curve")?.distance <= tolerance {
                    return Ok(false);
                }
            }
            Ok(true)
        };
        for point in &points {
            let foot = project_point_to_surface(&wall.surface, *point).or_refuse(STAGE, "project_point_to_surface")?;
            if foot.distance >= distance.abs() - tolerance {
                continue;
            }
            if parameter_point_in_face(wall, Vec2 { x: foot.u, y: foot.v }, 1e-9).or_refuse(STAGE, "parameter_point_in_face")? != PolygonClass::Inside {
                continue;
            }
            let depth = -face_normal(wall, foot.u, foot.v)?.dot(point.sub(foot.point)) * distance.signum();
            if depth > -tolerance && depth >= foot.distance - tolerance && strictly_inside(foot.point)? {
                return Err(graph(format!("wall {} is {} thick and another wall stands {depth:.6} from it", called(wall), distance.abs())));
            }
        }
    }
    Ok(())
}

fn trim_box(face: &FaceRecord) -> Result<([f64; 2], [f64; 2]), KernelRefusal> {
    let (mut u, mut v) = ([f64::INFINITY, f64::NEG_INFINITY], [f64::INFINITY, f64::NEG_INFINITY]);
    for coedge in face.loops.iter().flat_map(|record| &record.coedges) {
        let [a, b] = coedge.pcurve.domain().or_refuse(STAGE, "domain")?;
        for step in 0..=16 {
            let at = coedge.pcurve.evaluate(a + (b - a) * step as f64 / 16.0).or_refuse(STAGE, "evaluate")?;
            (u, v) = ([u[0].min(at.x), u[1].max(at.x)], [v[0].min(at.y), v[1].max(at.y)]);
        }
    }
    Ok((u, v))
}

