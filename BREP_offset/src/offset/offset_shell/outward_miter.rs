//! How far outside a plane face a point lies when the body grows sharp: past
//! the face's rim its moved plane runs on until the moved plane of the
//! neighbour cuts it, so the point's distance is the greatest of its heights
//! over the face and over the neighbours it has passed.
//!
//! Past a rim whose neighbour is not square to the face this is not the
//! distance beyond the rim. The moved planes meet d·tan(turn/2) past it: short
//! of d the surplus as far as d read as skin, and beyond d the skin past d
//! read as none.
use super::carrier_rebuild::{junction_mate, JunctionStation};
use super::*;
use crate::{KernelRefusal, KernelStage, OrRefuse};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_OFFSET_OUTWARD_MITER", true)
}

/// The reading at `point`, or `None` where it is not this simple: the foot is
/// within the trim, or the rim it is past is curved, smooth, concave, or shared
/// with a curved face or none retained.
pub(super) fn reading(face: &FaceRecord, edges: &[&EdgeRecord], point: Vec3, retained: &[(&FaceRecord, Vec<&EdgeRecord>)]) -> Result<Option<f64>, KernelRefusal> {
    if !face.surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")? {
        return Ok(None);
    }
    let Some((uv, foot)) = foot_in_plane(&face.surface, point)? else { return Ok(None) };
    if parameter_point_in_face(face, uv, 1e-9).or_refuse(KernelStage::Refine, "parameter_point_in_face")? != PolygonClass::Outside {
        return Ok(None);
    }
    let mut rims = Vec::with_capacity(edges.len());
    for edge in edges.iter().copied().filter(|edge| !edge.degenerate) {
        let Some((past, _)) = super::carriers::segment_edge_distance(&edge.curve, edge.t0, edge.t1, foot) else { return Ok(None) };
        rims.push((past, edge));
    }
    let nearest = rims.iter().map(|rim| rim.0).fold(f64::INFINITY, f64::min);
    let band = 1e-9 * (1.0 + foot.length());
    let ends = |edge: &EdgeRecord| [edge.start_vertex_id, edge.end_vertex_id];
    let near = rims.iter().filter(|rim| rim.0 <= nearest + band).map(|rim| rim.1).collect::<Vec<_>>();
    let faces = retained.iter().map(|(face, _)| *face).collect::<Vec<_>>();
    let tip = |edge: &EdgeRecord, vertex: u64| {
        let t = if edge.start_vertex_id == vertex { edge.t0 } else { edge.t1 };
        edge.curve.evaluate(t).or_refuse(KernelStage::Refine, "evaluate")
    };
    // Whether `edge` runs on from `rim` round a corner the outline turns
    // outward at. Round an inward one the next neighbour cuts nothing here.
    let beside = |edge: &EdgeRecord, rim: &EdgeRecord| -> Result<bool, KernelRefusal> {
        for vertex in ends(rim) {
            let Some(far) = ends(edge).into_iter().find(|&end| end != vertex).filter(|_| ends(edge).contains(&vertex)) else { continue };
            let Some((mate, _)) = junction_mate(&faces, face, rim.id) else { return Ok(false) };
            let (own, other) = (plane_normal(face)?, plane_normal(mate)?);
            let across = other.sub(own.scale(own.dot(other)));
            if tip(edge, far)?.sub(tip(edge, vertex)?).dot(across) < 0.0 {
                return Ok(true);
            }
        }
        Ok(false)
    };
    let mut reading = point.sub(foot).length();
    for &(_, edge) in &rims {
        let nearest = near.iter().any(|other| other.id == edge.id);
        if !nearest {
            let mut counts = false;
            for rim in &near {
                counts = counts || beside(edge, rim)?;
            }
            if !counts {
                continue;
            }
        }
        let Some(coedge) = face.loops.iter().flat_map(|l| &l.coedges).find(|coedge| coedge.edge_id == edge.id) else { return Ok(None) };
        let Some((mate, _)) = junction_mate(&faces, face, edge.id) else { return Ok(None) };
        if !mate.surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")? {
            return Ok(None);
        }
        let Some(station) = plane_junction(face, coedge, edge, mate)? else { return Ok(None) };
        if !station.is_convex() {
            if nearest {
                return Ok(None);
            }
            // A concave rim beside the one passed cuts nothing off out there.
            continue;
        }
        let at = edge.curve.evaluate(edge.t0).or_refuse(KernelStage::Refine, "evaluate")?;
        // Past this rim, not merely beside it: the neighbour's normal within
        // the face's plane points out over a convex rim.
        if station.mate_normal.sub(station.normal.scale(station.normal.dot(station.mate_normal))).dot(foot.sub(at)) > 0.0 {
            reading = reading.max(point.sub(at).dot(station.mate_normal));
        }
    }
    if point.sub(foot).dot(plane_normal(face)?) < -band {
        // Behind the face and past a convex rim its growth covers nothing: a
        // sharp corner's skin runs out past the planes of walls it does not
        // touch.
        return Ok(Some(f64::MAX));
    }
    Ok(Some(reading))
}

/// The foot of `point` on an affine patch carried on past its sides, and its
/// parameters there.
fn foot_in_plane(surface: &crate::NurbsSurface, point: Vec3) -> Result<Option<(Vec2, Vec3)>, KernelRefusal> {
    let [u0, u1] = surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [v0, v1] = surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    let at = |u, v| surface.evaluate(u, v).or_refuse(KernelStage::Refine, "evaluate");
    let origin = at(u0, v0)?;
    let (along_u, along_v) = (at(u1, v0)?.sub(origin), at(u0, v1)?.sub(origin));
    let normal = along_u.cross(along_v);
    let square = normal.dot(normal);
    if !(square > 0.0) {
        return Ok(None);
    }
    let relative = point.sub(origin);
    let s = relative.cross(along_v).dot(normal) / square;
    let t = along_u.cross(relative).dot(normal) / square;
    let foot = origin.add(along_u.scale(s)).add(along_v.scale(t));
    Ok(Some((Vec2 { x: u0 + (u1 - u0) * s, y: v0 + (v1 - v0) * t }, foot)))
}

/// How far a plane face's grown plane must run past its trim's parameter box to
/// hold the corners the growth gives it: each lies where the face's moved plane
/// meets those of its two neighbours at a source corner, d·tan(turn/2) out
/// along each side, which no single side's junction tells (the walls of a
/// prism are all square to its caps). `None` where the pads already hold them,
/// and where a neighbour is curved or not retained.
pub(super) fn corner_reach(source: &BrepSolid, face: &FaceRecord, retained: &[&FaceRecord], d: f64, pads: &crate::CarrierExtension) -> Result<Option<crate::CarrierExtension>, KernelRefusal> {
    if !enabled() || !face.surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")? {
        return Ok(None);
    }
    let edge_by_id = source.edges.iter().map(|edge| (edge.id, edge)).collect::<HashMap<_, _>>();
    let (mut low, mut high) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    let mut corners = Vec::new();
    for ring in &face.loops {
        let mut sides = Vec::with_capacity(ring.coedges.len());
        for coedge in &ring.coedges {
            let Some(edge) = edge_by_id.get(&coedge.edge_id) else { return Ok(None) };
            let Some((mate, _)) = junction_mate(retained, face, coedge.edge_id) else { return Ok(None) };
            if edge.degenerate || !mate.surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")? {
                return Ok(None);
            }
            let Some(station) = plane_junction(face, coedge, edge, mate)? else { return Ok(None) };
            let start = if coedge.forward { edge.t0 } else { edge.t1 };
            sides.push((edge.curve.evaluate(start).or_refuse(KernelStage::Refine, "evaluate")?, station.normal, station.mate_normal, station.is_convex()));
        }
        for (k, &(at, own, next, convex)) in sides.iter().enumerate() {
            let (_, _, before, convex_before) = sides[(k + sides.len() - 1) % sides.len()];
            let Some((uv, _)) = foot_in_plane(&face.surface, at)? else { return Ok(None) };
            (low, high) = ([low[0].min(uv.x), low[1].min(uv.y)], [high[0].max(uv.x), high[1].max(uv.y)]);
            if !convex || !convex_before {
                continue;
            }
            // The point x with x·own = x·before = x·next = d, from the corner.
            let volume = own.dot(before.cross(next));
            if volume.abs() <= 1e-9 {
                // The outline runs straight on: no corner.
                continue;
            }
            let out = before.cross(next).add(next.cross(own)).add(own.cross(before)).scale(d / volume);
            let Some((uv, _)) = foot_in_plane(&face.surface, at.add(out))? else { return Ok(None) };
            corners.push(uv);
        }
    }
    let [u0, u1] = face.surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [v0, v1] = face.surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    let at = |u, v| face.surface.evaluate(u, v).or_refuse(KernelStage::Refine, "evaluate");
    let origin = at(u0, v0)?;
    let units = [at(u1, v0)?.sub(origin).length() / (u1 - u0), at(u0, v1)?.sub(origin).length() / (v1 - v0)];
    let mut needed = [pads.u_min, pads.u_max, pads.v_min, pads.v_max];
    let mut short = false;
    for uv in corners {
        for (side, past) in [(low[0] - uv.x) * units[0], (uv.x - high[0]) * units[0], (low[1] - uv.y) * units[1], (uv.y - high[1]) * units[1]].into_iter().enumerate() {
            // A corner of square walls lies on the pad, and closes there. One
            // too slight to read as a corner has no pad at all.
            if past > needed[side] + 1e-6 * d {
                needed[side] = past * 1.25;
                short = true;
            }
        }
    }
    let [u_min, u_max, v_min, v_max] = needed;
    Ok(short.then_some(crate::CarrierExtension { u_min, u_max, v_min, v_max }))
}

/// The junction of two planes, `None` where they are one plane. However slight
/// the turn, both moved planes stop where they meet; the sampled stations drop
/// a turn under 5.7 degrees as smooth.
fn plane_junction(face: &FaceRecord, coedge: &CoedgeRecord, edge: &EdgeRecord, mate: &FaceRecord) -> Result<Option<JunctionStation>, KernelRefusal> {
    let (own, other) = (plane_normal(face)?, plane_normal(mate)?);
    let at = |t| edge.curve.evaluate(t).or_refuse(KernelStage::Refine, "evaluate");
    let along = at(edge.t1)?.sub(at(edge.t0)?);
    let tangent = if coedge.forward { along } else { along.scale(-1.0) };
    Ok((own.cross(other).length() > 1e-9).then_some(JunctionStation { normal: own, mate_normal: other, tangent }))
}

fn plane_normal(face: &FaceRecord) -> Result<Vec3, KernelRefusal> {
    let [u0, u1] = face.surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [v0, v1] = face.surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    super::smooth_sync::face_normal(face, 0.5 * (u0 + u1), 0.5 * (v0 + v1))
}
