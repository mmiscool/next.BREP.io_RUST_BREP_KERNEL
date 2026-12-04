//! Two whole balls whose pole axes both lie on their line of centres, with
//! their seams at one azimuth: union, intersection or difference. The two
//! spheres meet in a circle square to that line, which is a circle of
//! latitude of each ball, so each ball keeps the dome on one side of its own
//! latitude and the two domes share the one rim. (The kernel's boolean turns
//! a pair of balls into this position before the arrangement where it can;
//! a pair that arrives otherwise is declined.)
//!
//! Declined: spheres apart, nested, or within the margin of tangency; a rim
//! within the margin of a pole; seams that do not meet the rim at one point.
use super::ball_cut::{backwards, ranged_line, recognise, Ball};
use super::{Built, Decline};
use crate::boolean::BooleanOperation;
use crate::curve::parameter_line;
use crate::topology::{BrepSolid, CoedgeRecord, EdgeRecord, FaceRecord, LoopRecord, ShellRecord, VertexRecord};
use crate::{KernelTolerances, NurbsCurve, Vec3, Vec4};

const BUILD: Decline = "the pair's geometry does not build";

/// The latitude parameter at `level` along the ball's axis from its centre.
fn latitude(ball: &Ball, level: f64) -> Result<f64, Decline> {
    let surface = &ball.face.surface;
    let height = |v: f64| surface.evaluate(0.0, v).map(|point| point.sub(ball.centre).dot(ball.axis)).map_err(|_| BUILD);
    let (mut below, mut above) = (0.0_f64, 1.0_f64);
    for _ in 0..80 {
        let middle = 0.5 * (below + above);
        if height(middle)? < level { below = middle } else { above = middle }
    }
    let v = 0.5 * (below + above);
    if !(v > 1e-6 && v < 1.0 - 1e-6) || (height(v)? - level).abs() > 1e-12 * ball.radius {
        return Err("the rim is at a pole");
    }
    Ok(v)
}

/// One ball's dome: its face trimmed at latitude `v`, on the high or the low
/// side, with the seam piece and pole it keeps. `along` says whether the
/// ball's `u` runs the way the rim edge does. Ids are the ball's own plus
/// `shift`.
#[allow(clippy::too_many_arguments)]
fn dome(
    solid: &BrepSolid,
    ball: &Ball,
    v: f64,
    keep_high: bool,
    along: bool,
    same_sense: bool,
    (rim_vertex, rim_edge): (u64, u64),
    shift: u64,
) -> Result<(FaceRecord, [EdgeRecord; 2], VertexRecord), Decline> {
    let line = |u0: f64, v0: f64, u1: f64, v1: f64| parameter_line(u0, v0, u1, v1).map_err(|_| BUILD);
    let pole = if keep_high { ball.high_pole } else { ball.low_pole };
    let pole_vertex = if keep_high { ball.seam.end_vertex_id } else { ball.seam.start_vertex_id };
    let pole_point = solid.vertices.iter().find(|vertex| vertex.id == pole_vertex).ok_or(BUILD)?.point;
    let pole_edge = solid.edges.iter().find(|edge| edge.id == pole.edge_id).ok_or(BUILD)?;
    let pole_edge = EdgeRecord { id: pole_edge.id + shift, start_vertex_id: pole_vertex + shift, end_vertex_id: pole_vertex + shift, ..pole_edge.clone() };
    let (t0, t1) = if keep_high { (v, 1.0) } else { (0.0, v) };
    let seam = EdgeRecord {
        id: ball.seam.id + shift,
        t0,
        t1,
        start_vertex_id: if keep_high { rim_vertex } else { pole_vertex + shift },
        end_vertex_id: if keep_high { pole_vertex + shift } else { rim_vertex },
        name: ball.seam.name.as_ref().map(|name| if keep_high { format!("{name}_1") } else { name.clone() }),
        ..ball.seam.clone()
    };
    let seam_up = CoedgeRecord { id: 0, edge_id: seam.id, forward: true, pcurve: ranged_line((1.0, t0), (1.0, t1), t0, t1)? };
    let seam_down = CoedgeRecord {
        id: 0,
        edge_id: seam.id,
        forward: false,
        pcurve: backwards(&ranged_line((0.0, t0), (0.0, t1), t0, t1)?)?,
    };
    let pole = CoedgeRecord { edge_id: pole_edge.id, ..pole.clone() };
    // Round the high dome the rim is walked with u rising, round the low one
    // with u falling; the rim edge runs with u or against it.
    let rim = if keep_high {
        CoedgeRecord { id: 0, edge_id: rim_edge, forward: along, pcurve: line(0.0, v, 1.0, v)? }
    } else {
        CoedgeRecord { id: 0, edge_id: rim_edge, forward: !along, pcurve: line(1.0, v, 0.0, v)? }
    };
    let mut coedges = if keep_high { vec![seam_up, pole, seam_down, rim] } else { vec![pole, seam_up, rim, seam_down] };
    if !same_sense {
        // A face read from its other side: the loop runs the other way.
        coedges.reverse();
        for coedge in &mut coedges {
            coedge.forward = !coedge.forward;
            coedge.pcurve = backwards(&coedge.pcurve)?;
        }
    }
    let face = FaceRecord { same_sense, loops: vec![LoopRecord { id: 0, coedges }], ..ball.face.clone() };
    Ok((face, [seam, pole_edge], VertexRecord { id: pole_vertex + shift, point: pole_point }))
}

pub(super) fn combine(first: &BrepSolid, second: &BrepSolid, operation: BooleanOperation, policy: &KernelTolerances) -> Result<Built, Decline> {
    recognise(first)?;
    recognise(second)?;
    let (first, second) = super::super::prepared_operands(first, second, policy).map_err(|_| "operand preparation refuses")?;
    let (a, b) = (recognise(&first)?, recognise(&second)?);
    let between = b.centre.sub(a.centre);
    let distance = between.length();
    let scale = a.radius.max(b.radius);
    let margin = (1e3 * policy.sew_search).max(1e-3 * scale);
    if !(distance > (a.radius - b.radius).abs() + margin && distance < a.radius + b.radius - margin) {
        return Err("the spheres are apart, nested or within the margin of tangency");
    }
    let line = between.scale(1.0 / distance);
    let (a_along, b_along) = (a.axis.dot(line), b.axis.dot(line));
    if a_along.abs() < 1.0 - 1e-12 || b_along.abs() < 1.0 - 1e-12 {
        return Err("a ball's pole axis is not on the line of centres");
    }
    // The rim's plane, from the first centre along the line.
    let reach = (distance * distance + a.radius * a.radius - b.radius * b.radius) / (2.0 * distance);
    let (va, vb) = (latitude(&a, reach * a_along.signum())?, latitude(&b, (reach - distance) * b_along.signum())?);
    // Which side of the plane each ball keeps, along the line.
    let (a_far, b_far, b_sense) = match operation {
        BooleanOperation::Union => (false, true, true),
        BooleanOperation::Intersect => (true, false, true),
        BooleanOperation::Subtract => (false, false, false),
    };
    // The rim: the first ball's own circle of latitude, its common weight
    // divided out (see `ball_cut`).
    let surface = &a.face.surface;
    let circle = surface.iso_curve_v(va).map_err(|_| BUILD)?;
    let common = circle.control_points.first().map(|control| control.w).filter(|weight| *weight > 0.0).ok_or(BUILD)?;
    let controls = circle
        .control_points
        .iter()
        .map(|control| Vec4 { x: control.x / common, y: control.y / common, z: control.z / common, w: control.w / common })
        .collect();
    let circle = NurbsCurve::new(circle.degree, circle.knots.clone(), controls).map_err(|_| BUILD)?;
    // The second ball's latitude is the same circle from the same point,
    // run the same way when the axes agree and the other way when they are
    // opposed, parameter for parameter.
    let b_with = a_along * b_along > 0.0;
    let exact = 1e-10 * scale;
    for step in 0..=8 {
        let t = step as f64 / 8.0;
        let here: Vec3 = circle.evaluate(t).map_err(|_| BUILD)?;
        let there = b.face.surface.evaluate(if b_with { t } else { 1.0 - t }, vb).map_err(|_| BUILD)?;
        if here.sub(there).length() > exact {
            return Err("the seams do not meet the rim at one point");
        }
    }
    let start = surface.evaluate(0.0, va).map_err(|_| BUILD)?;
    let ids = |solid: &BrepSolid| solid.vertices.iter().map(|vertex| vertex.id).chain(solid.edges.iter().map(|edge| edge.id)).max().unwrap_or(0);
    let shift = ids(&first) + 1;
    let rim_id = shift + ids(&second) + 1;
    let rim = EdgeRecord {
        id: rim_id,
        curve: circle,
        t0: 0.0,
        t1: 1.0,
        start_vertex_id: rim_id,
        end_vertex_id: rim_id,
        degenerate: false,
        // A section edge is named after the two faces it is between (in the
        // order the two names sort).
        name: match (&a.face.name, &b.face.name) {
            (Some(a), Some(b)) => Some(if a <= b { format!("{a}|{b}") } else { format!("{b}|{a}") }),
            _ => None,
        },
    };
    let (face_a, edges_a, pole_a) = dome(&first, &a, va, a_far == (a_along > 0.0), true, true, (rim_id, rim_id), 0)?;
    let (face_b, edges_b, pole_b) = dome(&second, &b, vb, b_far == (b_along > 0.0), b_with, b_sense, (rim_id, rim_id), shift)?;
    let mut result = BrepSolid {
        vertices: vec![pole_a, pole_b, VertexRecord { id: rim_id, point: start }],
        edges: edges_a.into_iter().chain(edges_b).chain([rim]).collect(),
        shells: vec![ShellRecord { id: first.shells[0].id, faces: vec![face_a, face_b] }],
        ..first.clone()
    };
    super::renumber(&mut result);
    result.mass_properties_cache = Default::default();
    super::super::refresh_derived_genus(&mut result);
    let faces = &result.shells[0].faces;
    let touched = faces.iter().map(|face| face.id).collect();
    let operand_of = [(faces[0].id, 0), (faces[1].id, 1)].into_iter().collect();
    Ok(Built { solid: result, touched, operand_of })
}
