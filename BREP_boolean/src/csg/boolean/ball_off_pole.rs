//! `BREP_BALL_OFF_POLE` (default on): a face that goes round a pole of its ball's carrier, with no
//! edge there, gets the same ball with its poles and its seam off the face.
//!
//! Such a face has no closed trim in its carrier's chart. The imprint reads it over the box about
//! its trims, which leaves the pole out: a tool that meets the face only there was cut from nothing,
//! or taken away whole, without a word, and one that met the box was refused. STEP import turns such
//! balls as they come in; bodies already in documents, and the halves of a round knob, which its
//! thirteen directions do not serve, are met here, in the boolean's own copy of the operand.
//!
//! The axis is proposed by [`brep_topology::ball_axis_off_face`], which proves that the boundary
//! keeps off the new poles and the seam. Shown here before the face is taken: every new trim lies
//! wholly inside one chart and joins the next there; it stands within the resolution of its own edge
//! over its whole length ([`lift`]); no two cross; the face has the area its edges enclose, on the
//! side it was on; and the body is as valid and as closed as it was. No edge, vertex, id or name
//! changes. Any doubt leaves the operand as it came. Nothing is refused here, and a boolean that
//! refuses the turned operand is asked once more with the operand as it came.
//!
//! Only a face with one loop is taken: the sign of its area then tells its side, where a hole's
//! would be added to it. That the old pole lies in the face is read at 64 places to an edge, not
//! proven: a face that passes the pole closer than that may be turned without need, or left.

use super::trimmed::refitted;
use super::*;
use crate::topology::{CoedgeRecord, EdgeRecord, FaceRecord, LoopRecord};

#[path = "ball_lift.rs"]
mod lift;

/// Panels to each span of an edge when the area it encloses is read; half as many tell the error.
const PANELS: usize = 512;

thread_local! {
    static HELD_OFF: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    static DEPTH: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Says, where asked, why a face or a body that goes round a pole is left as it came.
fn left(why: impl FnOnce() -> String) {
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("ball off pole: left, {}", why());
    }
}

fn enabled() -> bool {
    crate::switch!("BREP_BALL_OFF_POLE", true) && !HELD_OFF.with(std::cell::Cell::get)
}


/// One boolean as its caller asked for it, with everything it asks for in turn. Once a turned ball
/// was refused in it, no ball is turned here again before the outermost one has answered.
pub(in crate::boolean) struct Scope(());

pub(in crate::boolean) fn scope() -> Scope {
    DEPTH.with(|depth| depth.set(depth.get() + 1));
    Scope(())
}

impl Drop for Scope {
    fn drop(&mut self) {
        let left = DEPTH.with(|depth| depth.replace(depth.get() - 1)) - 1;
        if left == 0 {
            HELD_OFF.with(|held| held.set(false));
        }
    }
}

/// `run` on turned operands, inside a [`Scope`]: no ball in it is turned here again. `None` where it
/// refuses: the operands as they came are then asked as they are today, by every way that has.
pub(in crate::boolean) fn asked<T>(run: impl FnOnce() -> Result<T, KernelRefusal>) -> Option<T> {
    let before = HELD_OFF.with(|held| held.replace(true));
    match run() {
        Ok(built) => {
            HELD_OFF.with(|held| held.set(before));
            Some(built)
        }
        Err(refusal) => {
            if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!("ball off pole: refused when turned, asked as it came: {}", refusal.message);
            }
            None
        }
    }
}

/// `solid` with every such face turned that a body of `others` may meet, or `None`.
pub(in crate::boolean) fn turned(solid: &BrepSolid, others: &[&BrepSolid]) -> Option<BrepSolid> {
    if !enabled() {
        return None;
    }
    let mut out: Option<BrepSolid> = None;
    let mut changed = Vec::new();
    let mut resolution = None;
    for (s, shell) in solid.shells.iter().enumerate() {
        for (f, face) in shell.faces.iter().enumerate() {
            let Some(crate::AnalyticSurface::Sphere { frame, radius }) = face.surface.analytic() else { continue };
            // A pole or a seam with an edge of its own closes the chart.
            let Some(loops) = plain_loops(solid, face).filter(|loops| loops.len() == 1) else { continue };
            let reach = Vec3::new(*radius, *radius, *radius);
            let ball = crate::Aabb { minimum: frame.origin.sub(reach), maximum: frame.origin.add(reach) };
            let r = match resolution {
                Some(r) => r,
                None => {
                    let bodies: Vec<&BrepSolid> = std::iter::once(solid).chain(others.iter().copied()).collect();
                    *resolution.insert(brep_topology::Resolution::of(&bodies)?.r)
                }
            };
            if !others.iter().any(|other| super::super::operand_bounds(other).intersects(ball, r)) {
                continue;
            }
            let Some(face) = turned_face(face, &loops, frame, *radius, r) else { continue };
            changed.push(face.id);
            out.get_or_insert_with(|| solid.clone()).shells[s].faces[f] = face;
        }
    }
    let mut out = out?;
    out.mass_properties_cache = Default::default();
    out.cells = Default::default();
    if !crate::heal::issues_sub_multiset(&out.validate(), &solid.validate()) {
        left(|| "the body is less valid".to_string());
        return None;
    }
    if crosses(&out, &changed) || !as_closed(solid, &out, &changed) {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("ball off pole: a ball face that goes round its pole is turned");
    }
    Some(out)
}

/// Both operands of a boolean, or `None` when neither is turned.
pub(in crate::boolean) fn turned_pair(first: &BrepSolid, second: &BrepSolid) -> Option<[BrepSolid; 2]> {
    if !enabled() {
        return None;
    }
    let (a, b) = (turned(first, &[second]), turned(second, &[first]));
    (a.is_some() || b.is_some()).then(|| [a.unwrap_or_else(|| first.clone()), b.unwrap_or_else(|| second.clone())])
}

/// The operands of an n-ary boolean, or `None` when none is turned.
pub(in crate::boolean) fn turned_all(operands: &[BrepSolid]) -> Option<Vec<BrepSolid>> {
    if !enabled() {
        return None;
    }
    let others = |index: usize| operands.iter().enumerate().filter(|&(other, _)| other != index).map(|(_, solid)| solid).collect::<Vec<_>>();
    let turned: Vec<Option<BrepSolid>> = operands.iter().enumerate().map(|(index, operand)| turned(operand, &others(index))).collect();
    turned.iter().any(Option::is_some).then(|| turned.into_iter().zip(operands).map(|(turned, operand)| turned.unwrap_or_else(|| operand.clone())).collect())
}

/// The loops of `face` with their edges; `None` where an edge has no length or is walked twice.
fn plain_loops<'a>(solid: &'a BrepSolid, face: &'a FaceRecord) -> Option<Vec<Vec<(&'a CoedgeRecord, &'a EdgeRecord)>>> {
    let mut seen = std::collections::HashSet::new();
    let mut with_edge = |coedge: &'a CoedgeRecord| {
        let edge = solid.edges.iter().find(|edge| edge.id == coedge.edge_id)?;
        (!edge.degenerate && seen.insert(edge.id)).then_some((coedge, edge))
    };
    face.loops.iter().map(|ring| ring.coedges.iter().map(&mut with_edge).collect()).collect()
}

fn turned_face(face: &FaceRecord, loops: &[Vec<(&CoedgeRecord, &EdgeRecord)>], frame: &crate::RevolutionFrame, radius: f64, r: f64) -> Option<FaceRecord> {
    let centre = frame.origin;
    let away = |surface: &crate::NurbsSurface| {
        let ([u0, u1], [v0, v1]) = (surface.domain_u().ok()?, surface.domain_v().ok()?);
        let (u, v) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        Some(surface.normal(u, v).ok()?.dot(surface.evaluate(u, v).ok()?.sub(centre)) > 0.0)
    };
    let was_away = away(&face.surface)?;
    let asked: Vec<Vec<(&EdgeRecord, bool)>> = loops.iter().map(|ring| ring.iter().map(|(coedge, edge)| (*edge, coedge.forward)).collect()).collect();
    let to = brep_topology::ball_axis_off_face(centre, [frame.x_axis, frame.y_axis, frame.axis], &asked, was_away == face.same_sense, r)?;
    let surface = crate::make_sphere_surface_framed(centre, radius, to.axis, Some(to.seam)).ok()?;
    if away(&surface)? != was_away {
        return None;
    }
    let rings = face.loops.iter().zip(loops).map(|(ring, kept)| Some(LoopRecord { id: ring.id, coedges: refitted(&surface, kept, r)? })).collect::<Option<Vec<_>>>()?;
    let turned = FaceRecord { surface, loops: rings, ..face.clone() };
    stands(&turned, loops, centre, radius, to, was_away == face.same_sense, r)?.then_some(turned)
}

/// Whether the turned `face` is shown to be the face its `loops` bound on the ball, on the side it
/// was on: `outward` is whether that side looks away from the centre.
fn stands(face: &FaceRecord, loops: &[Vec<(&CoedgeRecord, &EdgeRecord)>], centre: Vec3, radius: f64, to: brep_topology::BallAxis, outward: bool, r: f64) -> Option<bool> {
    let surface = &face.surface;
    let ([u0, u1], [v0, v1]) = (surface.domain_u().ok()?, surface.domain_v().ok()?);
    let mut rim = 0.0;
    for (ring, kept) in face.loops.iter().zip(loops) {
        for (k, (coedge, (_, edge))) in ring.coedges.iter().zip(kept).enumerate() {
            // Within the hull of its control points, a trim that keeps off the chart's sides
            // neither wraps nor touches a pole.
            let inside = |p: &crate::Vec4| p.w > 0.0 && p.x > u0 * p.w && p.x < u1 * p.w && p.y > v0 * p.w && p.y < v1 * p.w;
            if !coedge.pcurve.control_points.iter().all(inside) || !lift::stays_within(surface, &coedge.pcurve, edge, coedge.forward, centre, r) {
                left(|| format!("face {}: the trim of edge {} is not shown inside the chart and within {r:e} of its edge", face.id, edge.id));
                return Some(false);
            }
            let end = |coedge: &CoedgeRecord, last: bool| {
                let at = coedge.pcurve.evaluate(coedge.pcurve.domain().ok()?[usize::from(last)]).ok()?;
                surface.evaluate(at.x, at.y).ok()
            };
            // Both ends inside the chart, and one place on the ball: one place in the chart. Each
            // may stand off its edge's end by the resolution, and those ends off each other.
            if !(end(coedge, true)?.sub(end(&ring.coedges[(k + 1) % ring.coedges.len()], false)?).length() <= 3.0 * r) {
                left(|| format!("face {}: the trims of edge {} and the next do not meet", face.id, edge.id));
                return Some(false);
            }
            rim += crate::curve_arc_length(&edge.curve, edge.t0, edge.t1).ok()?;
        }
    }
    // Trims within `r` of their edges bound the edges' own area but for `r` along the rim.
    let (area, error) = enclosed(loops, centre, radius, to)?;
    let area = if outward { area } else { -area };
    let signed = crate::parameter_space_area(face).ok()?;
    let same_side = area > error && (if face.same_sense { signed } else { -signed }) > 0.0;
    let has = crate::face_area(face).ok()?;
    let stands = same_side && error <= 0.1 * r * rim && (has - area).abs() + error <= r * rim;
    if !stands {
        left(|| format!("face {}: its edges enclose {area} (read to {error:e}), it has {has}, {signed} in its chart; the bar is {:e}", face.id, r * rim));
    }
    Some(stands)
}

/// The area that the edges themselves enclose on the ball, left of them as seen from outside, and
/// an estimate of how far the reading is off, summed over the spans so that none makes up for another. The poles and the seam of `to` are off the face, so it is the
/// integral of `-sin(latitude) d(longitude)` with nothing to add; it is negative where they are not.
fn enclosed(loops: &[Vec<(&CoedgeRecord, &EdgeRecord)>], centre: Vec3, radius: f64, to: brep_topology::BallAxis) -> Option<(f64, f64)> {
    let across = to.axis.cross(to.seam);
    let (mut area, mut error) = (0.0, 0.0);
    for (coedge, edge) in loops.iter().flatten() {
        let (low, high) = (edge.t0.min(edge.t1), edge.t0.max(edge.t1));
        let mut places: Vec<f64> = edge.curve.knots.iter().copied().filter(|&knot| knot > low && knot < high).chain([low, high]).collect();
        places.sort_by(f64::total_cmp);
        places.dedup();
        let turn = |t: f64| {
            let (point, along) = edge.curve.deriv1(t).ok()?;
            let point = point.sub(centre);
            let (x, y, z) = (point.dot(to.seam), point.dot(across), point.dot(to.axis));
            Some(-z / point.length() * (x * along.dot(across) - y * along.dot(to.seam)) / (x * x + y * y))
        };
        let sign = if coedge.forward == (edge.t0 <= edge.t1) { 1.0 } else { -1.0 };
        for span in places.windows(2) {
            // Just inside the span: at a corner of the edge its own side is read.
            let at = |k: usize| turn((span[0] + (span[1] - span[0]) * k as f64 / PANELS as f64).clamp(span[0], span[1].next_down()));
            let read: Vec<f64> = (0..=PANELS).map(at).collect::<Option<_>>()?;
            let simpson = |step: usize| {
                let sum: f64 = (0..=PANELS / step).map(|k| read[k * step] * if k == 0 || k == PANELS / step { 1.0 } else if k % 2 == 1 { 4.0 } else { 2.0 }).sum();
                sum * (span[1] - span[0]) * step as f64 / PANELS as f64 / 3.0
            };
            let fine = simpson(1);
            area += sign * fine;
            error += (fine - simpson(2)).abs();
        }
    }
    let whole = radius * radius;
    (area.is_finite() && error.is_finite()).then_some((area * whole, error * whole))
}

/// Whether two trims of a changed face cross, or that cannot be read.
fn crosses(solid: &BrepSolid, changed: &[u64]) -> bool {
    let mut alone = solid.clone();
    alone.shells.iter_mut().for_each(|shell| shell.faces.retain(|face| changed.contains(&face.id)));
    alone.shells.retain(|shell| !shell.faces.is_empty());
    let report = brep_topology::soundness::loop_self_crossings(&alone);
    let crossed = report.loops < changed.len() || !report.crossings.is_empty() || !report.unreadable.is_empty();
    if crossed {
        left(|| format!("faces {changed:?}: {} loops read, {} crossings, unreadable {:?}", report.loops, report.crossings.len(), report.unreadable));
    }
    crossed
}

/// Every shell of `after` closes within its bar, or as well as it did but for a tenth of that bar,
/// read finely enough to tell: a body read from a file may stand over it from the start, as the
/// user's lid does. Shell sums can cancel, so each `changed` face is read by itself too: its trims
/// part from its edges, and from each other, within the floor of a fit or no more than they did.
fn as_closed(before: &BrepSolid, after: &BrepSolid, changed: &[u64]) -> bool {
    use brep_topology::soundness::{shell_vector_areas, ClosureReading::Measured};
    let (now, was) = (shell_vector_areas(after), shell_vector_areas(before));
    if !now.unreadable.is_empty() || now.shells.len() != after.shells.len() {
        left(|| format!("closure not read: {:?}", now.unreadable));
        return false;
    }
    let closed = now.shells.iter().all(|shell| {
        let Some(old) = was.shells.iter().find(|old| old.shell == shell.shell) else { return false };
        let Measured { residual, bar, .. } = shell.reading() else { return false };
        let kept = residual <= bar
            || matches!(old.reading(), Measured { residual: old_residual, .. } if residual <= old_residual + 0.1 * bar) && shell.quadrature_error.max(old.quadrature_error) <= 0.05 * bar;
        residual.is_finite() && kept && shell.face_areas.iter().filter(|face| changed.contains(&face.face)).all(|face| {
            let Some(old) = old.face_areas.iter().find(|old| old.face == face.face) else { return false };
            let trims = after.shells.iter().flat_map(|shell| &shell.faces).filter(|record| record.id == face.face).flat_map(|record| &record.loops).map(|ring| ring.coedges.len()).sum::<usize>();
            let gap = 2.0 * crate::PCURVE_REFINEMENT_TOLERANCE * trims as f64;
            face.residual() <= face.bar.max(old.residual()) && face.closure_gap <= gap.max(old.closure_gap)
        })
    });
    if !closed {
        let told = |report: &brep_topology::soundness::VectorAreaReport| {
            let faces = |shell: &brep_topology::soundness::ShellVectorArea| shell.face_areas.iter().filter(|face| changed.contains(&face.face)).map(|face| (face.face, face.residual(), face.bar, face.closure_gap)).collect::<Vec<_>>();
            report.shells.iter().map(|shell| format!("shell {} {:?} read to {:e}, faces (off, bar, gap) {:?}", shell.shell, shell.reading(), shell.quadrature_error, faces(shell))).collect::<Vec<_>>()
        };
        left(|| format!("closure before {:?}, after {:?}", told(&was), told(&now)));
    }
    closed
}

