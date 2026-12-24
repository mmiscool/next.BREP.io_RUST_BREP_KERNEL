//! Where a rail ends at a REFLEX corner of its mate.
//!
//! A bar leaves a round hub at a shallow angle and the bar's straight top edge
//! is blended. On the top face the hub's circle leaves the edge's end on the
//! far side of the edge from the rail, so the rail meets the circle's trimmed
//! part, if at all, only on the other side of the hub. The blend's end is on
//! the circle continued past the vertex, inside the bar: the hub keeps its
//! wall and the blend stops against it. The continuation is read on the
//! boundary's own exact curve; the parameter-space search extrapolates the
//! boundary's pcurve, which loses the crossing a few radii out.
use super::*;
use crate::{KernelRefusal, KernelStage, OrRefuse};

/// Sine of the smallest turn away from the rail read as reflex: a fitted
/// rail's direction carries noise under this.
const REFLEX_SINE: f64 = 1e-6;

/// Samples along a boundary, closest near the vertex, that find the side it
/// departs to.
const DEPARTURE_SAMPLES: usize = 64;

pub(crate) fn reflex_end_crossing_on() -> bool {
    crate::switch!("BREP_FILLET_REFLEX_END_CROSSING", true)
}

/// Whether `boundary` leaves `vertex` away from `across`, the unit direction
/// from the blended edge into the mate: its direction there says so, and the
/// first it departs from the edge's line by more than the model tolerance is
/// on that side. A fitted curve that leaves along the edge and bends into the
/// mate (an earlier round's end) can read either way on direction alone. Where
/// the end face runs on tangent from the mate there is no corner to end at.
fn turns_away(solid: &BrepSolid, boundary: &EdgeRecord, vertex: u64, across: Vec3) -> Result<bool, KernelRefusal> {
    let slope = super::super::network::tangent_away_from(boundary, vertex)?.dot(across);
    if slope >= -REFLEX_SINE {
        return Ok(false);
    }
    let Some(r) = crate::Resolution::of(&[solid]).map(|resolution| resolution.r) else {
        return Ok(true);
    };
    let (at, far) = if boundary.start_vertex_id == vertex { (boundary.t0, boundary.t1) } else { (boundary.t1, boundary.t0) };
    let from = boundary.curve.evaluate(at).or_refuse(KernelStage::Classify, "evaluate")?;
    if smooth_at(solid, boundary, from) {
        return Ok(false);
    }
    let mut departs = 0.0;
    for k in 1..=DEPARTURE_SAMPLES {
        let share = (k as f64 / DEPARTURE_SAMPLES as f64).powi(2);
        departs = boundary.curve.evaluate(at + share * (far - at)).or_refuse(KernelStage::Classify, "evaluate")?.sub(from).dot(across);
        if departs.abs() > r {
            break;
        }
    }
    Ok(departs < -r)
}

/// Whether the faces on the two sides of `edge` are tangent at its point `at`.
fn smooth_at(solid: &BrepSolid, edge: &EdgeRecord, at: Vec3) -> bool {
    let uses = |face: &&FaceRecord| face.loops.iter().flat_map(|loop_record| &loop_record.coedges).any(|coedge| coedge.edge_id == edge.id);
    let normals: Vec<Vec3> = solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .filter(uses)
        .filter_map(|face| {
            let foot = crate::blend::planar_chart::extended_foot(&face.surface, at).ok()?;
            crate::blend::stations::raw_normal(&face.surface, foot.0, foot.1).ok()
        })
        .collect();
    matches!(normals[..], [one, other] if one.cross(other).length() <= REFLEX_SINE)
}

/// Whether `vertex` is a reflex corner of the mate `rail` runs on, at an end of
/// a straight edge.
pub(super) fn reflex_at(solid: &BrepSolid, rail: &NurbsCurve, blended: &EdgeRecord, boundary: &EdgeRecord, vertex: u64) -> Result<bool, KernelRefusal> {
    if !reflex_end_crossing_on() || blended.curve.straight_segment(1e-9 * crate::solid_scale(solid)).is_none() {
        return Ok(false);
    }
    let along = super::super::network::tangent_away_from(blended, vertex)?;
    let t = if blended.start_vertex_id == vertex { blended.t0 } else { blended.t1 };
    let point = blended.curve.evaluate(t).or_refuse(KernelStage::Classify, "evaluate")?;
    let foot = crate::project_point_to_curve(rail, point).or_refuse(KernelStage::Classify, "project_point_to_curve")?;
    let offset = foot.point.sub(point);
    match offset.sub(along.scale(offset.dot(along))).normalized() {
        Ok(across) => turns_away(solid, boundary, vertex, across),
        Err(_) => Ok(false),
    }
}

/// Whether an end of the straight edge `edge_id` is a reflex corner of one of
/// its mates, each given with the direction from the edge into it. A cutter
/// would leave its flat end standing in the material there.
pub(crate) fn cutter_stopped(solid: &BrepSolid, edge_id: u64, mates: [(&FaceRecord, Vec3); 2]) -> bool {
    let Some(blended) = solid.edges.iter().find(|edge| edge.id == edge_id) else {
        return false;
    };
    [blended.start_vertex_id, blended.end_vertex_id].into_iter().any(|vertex| {
        mates.iter().any(|(face, across)| {
            boundary_edge_at_vertex(solid, face, vertex, edge_id)
                .ok()
                .and_then(|id| solid.edges.iter().find(|edge| edge.id == id))
                .and_then(|boundary| turns_away(solid, boundary, vertex, *across).ok())
                == Some(true)
        })
    })
}

/// Continues the boundaries of `mates` past the straight edge `edge_id`'s
/// reflex ends, so the blend has a curve to end on. An outline keeps only the
/// arc it uses once its own seam is merged away, and a whole circle stops at
/// its seam; the last span of either continues it exactly. Nothing moves:
/// points and parameters inside the old range are the same.
pub(crate) fn give_room(solid: &mut BrepSolid, edge_id: u64, mates: [(u64, Vec3); 2], setback: f64) -> Option<()> {
    let r = crate::Resolution::of(&[&*solid])?.r;
    let blended = solid.edges.iter().find(|edge| edge.id == edge_id)?;
    let mut longer: Vec<(u64, NurbsCurve)> = Vec::new();
    for vertex in [blended.start_vertex_id, blended.end_vertex_id] {
        for (face_id, across) in mates {
            let face = solid.shells.iter().flat_map(|shell| &shell.faces).find(|face| face.id == face_id)?;
            let Ok(boundary_id) = boundary_edge_at_vertex(solid, face, vertex, edge_id) else { continue };
            let Some(boundary) = solid.edges.iter().find(|edge| edge.id == boundary_id) else { continue };
            if !turns_away(solid, boundary, vertex, across).unwrap_or(false) {
                continue;
            }
            let end = solid.shells.iter().flat_map(|shell| &shell.faces).find(|other| {
                other.id != face_id && other.loops.iter().flat_map(|loop_record| &loop_record.coedges).any(|coedge| coedge.edge_id == boundary_id)
            });
            if let Some(curve) = end.and_then(|end| continued(boundary, vertex, across, 1.5 * setback, [face, end], r)) {
                longer.push((boundary_id, curve));
            }
        }
    }
    for (id, curve) in longer {
        solid.edges.iter_mut().find(|edge| edge.id == id)?.curve = curve;
    }
    Some(())
}

/// `boundary`'s curve continued past `vertex` until it lies `depth` in along
/// `across`. `None` where it already does, or where no continuation stays on
/// both `faces`.
fn continued(boundary: &EdgeRecord, vertex: u64, across: Vec3, depth: f64, faces: [&FaceRecord; 2], r: f64) -> Option<NurbsCurve> {
    let low = boundary.start_vertex_id == vertex;
    let at = if low { boundary.t0 } else { boundary.t1 };
    let from = boundary.curve.evaluate(at).ok()?;
    let samples = |curve: &NurbsCurve| -> Option<Vec<Vec3>> {
        let [c0, c1] = curve.domain().ok()?;
        let end = if low { c0 } else { c1 };
        (1..=DEPARTURE_SAMPLES).map(|k| curve.evaluate(at + (end - at) * k as f64 / DEPARTURE_SAMPLES as f64).ok()).collect()
    };
    let deep = |points: &[Vec3]| points.iter().any(|point| point.sub(from).dot(across) > depth);
    if deep(&samples(&boundary.curve)?) {
        return None;
    }
    let mut knots = boundary.curve.knots.clone();
    knots.dedup();
    let span = if low { knots[1] - knots[0] } else { knots[knots.len() - 1] - knots[knots.len() - 2] };
    [0.25, 0.5, 1.0, 2.0, 4.0].into_iter().find_map(|share| {
        let curve = boundary.curve.extend_natural(low, share * span).ok()?;
        let points = samples(&curve)?;
        let on_both = || {
            points.iter().all(|point| faces.iter().all(|face| crate::blend::planar_chart::extended_foot(&face.surface, *point).is_ok_and(|foot| foot.2 <= r)))
        };
        (deep(&points) && on_both()).then_some(curve)
    })
}

fn refused(what: &'static str, message: String) -> KernelRefusal {
    KernelRefusal::unsupported(KernelStage::Intersect, what, message)
}

/// [`support_crossing`] at a reflex corner: the crossing nearest `vertex`
/// along the boundary's own curve continued past it, never one inside its trim.
pub(super) fn continued_crossing(
    solid: &BrepSolid,
    rail: &NurbsCurve,
    boundary: &EdgeRecord,
    vertex: u64,
) -> Result<(f64, f64, Vec3, bool), KernelRefusal> {
    let [c0, c1] = boundary.curve.domain().or_refuse(KernelStage::Intersect, "domain")?;
    let [s0, s1] = rail.domain().or_refuse(KernelStage::Intersect, "domain")?;
    let margin = 1e-9 * (1.0 + (s1 - s0).abs());
    let ends = [c0, c1].map(|t| boundary.curve.evaluate(t));
    let closed = matches!(&ends, [Ok(a), Ok(b)] if a.sub(*b).length() <= 1e-9 * crate::solid_scale(solid));
    let period = c1 - c0;
    // Outward past the vertex is down from `t0` or up from `t1`.
    let (at, outward) = if boundary.start_vertex_id == vertex { (boundary.t0, -1.0) } else { (boundary.t1, 1.0) };
    let room = period - (boundary.t1 - boundary.t0).abs();
    for tolerance in support::support_crossing_tolerances(solid) {
        let hits = crate::intersect_curves(rail, &boundary.curve, tolerance).or_refuse(KernelStage::Intersect, "intersect_curves")?;
        let nearest = hits
            .into_iter()
            .filter(|hit| hit.s >= s0 - margin && hit.s <= s1 + margin && hit.t >= c0 && hit.t <= c1)
            .filter_map(|hit| {
                let mut past = outward * (hit.t - at);
                if past < 0.0 && closed {
                    past += period;
                }
                (past > 0.0 && past < room).then_some((past, hit))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0));
        if let Some((past, hit)) = nearest {
            let t = at + outward * past;
            if t < c0 || t > c1 {
                // The end would lie across the boundary's own seam.
                return Err(refused(
                    "reflex_end_across_seam",
                    format!("blend: the end past vertex {vertex} lies across the seam of boundary edge {}", boundary.id),
                ));
            }
            return Ok((hit.s, t, hit.point, tolerance > 1e-7));
        }
    }
    Err(refused(
        "reflex_end_crossing_none",
        format!("blend: the rail does not meet boundary edge {} continued past vertex {vertex}, a reflex corner", boundary.id),
    ))
}

/// A parameter-space landing inside the boundary's trim is the far crossing.
pub(super) fn check_landing(reflex: bool, past_trim: bool, boundary: &EdgeRecord, vertex: u64) -> Result<(), KernelRefusal> {
    if reflex && !past_trim {
        return Err(refused(
            "reflex_end_far_crossing",
            format!("blend: the rail meets boundary edge {} only beyond the reflex corner at vertex {vertex}", boundary.id),
        ));
    }
    Ok(())
}

type Transverse = (NurbsCurve, NurbsCurve, NurbsCurve);

/// How far the end curve stands off the blend, off the end face and off its
/// own trace on the end face.
fn miss(rows: &FittedRows, end_face: &FaceRecord, built: &Transverse, samples: usize) -> f64 {
    let mut worst = support::transverse_pcurve_miss(rows, built, samples).unwrap_or(f64::INFINITY);
    for k in 0..samples {
        let at = (k as f64 + 0.5) / samples as f64;
        let off = built.0.evaluate(at).ok().and_then(|p| crate::blend::planar_chart::extended_foot(&end_face.surface, p).ok());
        worst = worst.max(off.map_or(f64::INFINITY, |foot| foot.2));
        let trace = built.2.evaluate(at).ok().and_then(|uv| end_face.surface.evaluate_extended(uv.x, uv.y).ok());
        let apart = built.0.evaluate(at).ok().zip(trace).map(|(p, q)| p.sub(q).length());
        worst = worst.max(apart.unwrap_or(f64::INFINITY));
    }
    worst
}

/// Whether a built end curve stands off a surface it should lie on.
pub(super) fn stands_off(solid: &BrepSolid, rows: &FittedRows, end_face: &FaceRecord, built: &Transverse) -> bool {
    miss(rows, end_face, built, 1024) > crate::KernelTolerances::for_solid(solid, 1e-7).intersection_fit
}

/// The end curve of a blend at a reflex corner, held to both of its surfaces.
///
/// The end face is met at a glancing angle there, so the curve turns within a
/// sliver of the blend's width: sections even across the width miss the turn,
/// and a flat blend's pcurve agrees with the curve however far both stand off
/// the end face. The sections are spaced along the curve instead.
pub(super) fn fit_to_both(
    solid: &BrepSolid,
    rows: &FittedRows,
    end_face: &FaceRecord,
    cr_parameter: f64,
    cs_parameter: f64,
    exact_ends: [bool; 2],
    built: Transverse,
) -> Result<Transverse, KernelRefusal> {
    const SAMPLES: usize = 1024;
    const RESPACINGS: usize = 4;
    let bar = crate::pcurve::PCURVE_REFINEMENT_TOLERANCE;
    let mut worst = miss(rows, end_face, &built, SAMPLES);
    let mut best = built;
    let mut sections = 32;
    while worst > bar && sections <= 256 {
        let even = |k: usize| k as f64 / sections as f64;
        let mut spacing: Vec<f64> = (0..=sections).map(even).collect();
        for _ in 0..RESPACINGS {
            let Ok(next) = support::transverse_curve_sections(
                rows, end_face, cr_parameter, cs_parameter, exact_ends, [None; 2], sections, Some(&spacing),
            ) else {
                break;
            };
            let off = miss(rows, end_face, &next, SAMPLES);
            // Even steps along the curve, read back as places on the blend.
            let respaced: Option<Vec<f64>> = (0..=sections).map(|k| next.1.evaluate(even(k)).ok().map(|uv| uv.y)).collect();
            if off < worst {
                (worst, best) = (off, next);
            }
            match respaced {
                Some(mut at) if at.windows(2).all(|pair| pair[1] > pair[0]) => {
                    (at[0], at[sections]) = (0.0, 1.0);
                    spacing = at;
                }
                _ => break,
            }
        }
        sections *= 2;
    }
    if worst > crate::KernelTolerances::for_solid(solid, 1e-7).intersection_fit {
        return Err(KernelRefusal::non_convergence(
            KernelStage::Refine,
            "reflex_end_curve",
            format!("blend: the end curve on face {} stands {worst:.3e} off its surfaces", end_face.id),
        ));
    }
    Ok(best)
}
