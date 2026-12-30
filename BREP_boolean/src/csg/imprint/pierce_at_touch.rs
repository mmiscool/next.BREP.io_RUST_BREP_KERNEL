//! Where an edge touches a carrier at a section's end, the pierce is that end.
//!
//! An edge that leaves a carrier tangentially parts from it as `s² / 2R`, so the pierce solve is
//! satisfied anywhere within `sqrt(2R · floor)` of the touch: 1e-5 to 1e-4 on tori of radius 20
//! that share a tangent corner. Its answer there is an arbitrary point beside the corner. Taken
//! as a junction it cuts edge and section short of the corner, and the ends of the sections
//! around it snap to it. The section's end is the one point of that stretch placed by something
//! else. Such a pierce becomes that end before anything uses it, so the cut of the edge, the cut
//! of the section and the junction between them move together.
//!
//! A plain crossing is none of this: the solve places it, and it stays to the last bit. So does a
//! pierce within a tenth of a resolution of the end; an almost equal one in its place was enough
//! for a boolean beside it to refuse.
//!
//! On any doubt the pierce stays as it was read.
use super::*;
use crate::{CurveSurfaceIntersection, KernelRefusal, KernelStage, OrRefuse};

/// How far the edge may stand off the carrier and still count as touching it. The pierce solve
/// stops at `FP_FLOOR`, and the fitted edges of rings of radius 20 wobble by up to 5e-11. A true
/// crossing 30 resolutions from a corner of theirs bulges 1e-8 in between, well inside the
/// tolerance the solve accepts a pierce at, which therefore cannot tell the two apart. That bulge
/// shrinks with the part, so on a smaller one the bar does too.
fn touch_bar(resolution: f64) -> f64 {
    (100.0 * crate::tolerance::FP_FLOOR).min(1.4e-5 * resolution)
}

/// A pierce this near the end, in resolutions, stays as it was read: moving it places nothing better,
/// and a change in its last digits alone has cost a body.
const AS_READ: f64 = 0.1;

/// How far from the end, in resolutions, a crossing may stand and still be placed at it. It is read
/// on the edge as fitted, which the body is built on, and promises nothing of the exact shapes: of
/// about 3,600 moves on tipped rings some 200 had a second exact crossing past it on that side.
const ALLOWANCE: f64 = 10.0;
/// The nearer station at which the climb is read, in resolutions from the end.
const CLIMB: f64 = 200.0;
/// A plain crossing leaves the carrier in a straight line: at the station where it leaves the bar
/// its slope at the end accounts for its height, and half way there it stands half as high. An edge
/// is taken for one past this share of both. A touch fails the first. One that dips and crosses
/// again on that side can pass it, and stands near the carrier half way.
const SLOPED: f64 = 0.9;
/// Stations read between a pierce and the end.
const STATIONS: usize = 32;

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_IMPRINT_PIERCE_AT_TOUCH", false)
}

/// Moves each pierce of `edge` through `faces[1]` that a touch at one of the section's `ends`
/// left undetermined onto that end. `faces[0]` is the edge's own face, `finder` the tolerance
/// the pierces were accepted at.
pub(super) fn settle(
    pierces: &mut Vec<CurveSurfaceIntersection>,
    edge: &EdgeRecord,
    faces: [TaggedFace<'_>; 2],
    ends: [Vec3; 2],
    records: &HashMap<(u8, u64), &EdgeRecord>,
    finder: f64,
) {
    if pierces.is_empty() || !enabled() {
        return;
    }
    let Some(resolution) = super::loopback::working_resolution() else { return };
    let mut settled: Vec<CurveSurfaceIntersection> = Vec::with_capacity(pierces.len());
    let mut moved = false;
    for pierce in pierces.iter() {
        let end = ends.into_iter().find_map(|end| at_end(pierce, edge, faces, end, records, [finder, resolution]).ok().flatten());
        moved |= end.is_some();
        let pierce = end.unwrap_or(*pierce);
        // Several pierces of one touch become the same one.
        if !settled.iter().any(|other| other.t == pierce.t && other.point.sub(pierce.point).length() == 0.0) {
            settled.push(pierce);
        }
    }
    if moved {
        *pierces = settled;
    }
}

/// `pierce` moved to `end`, where the edge touches the carrier from the one to the other.
fn at_end(
    pierce: &CurveSurfaceIntersection,
    edge: &EdgeRecord,
    [own, other]: [TaggedFace<'_>; 2],
    end: Vec3,
    records: &HashMap<(u8, u64), &EdgeRecord>,
    [finder, resolution]: [f64; 2],
) -> Result<Option<CurveSurfaceIntersection>, KernelRefusal> {
    let bar = touch_bar(resolution);
    let (low, high) = (edge.t0.min(edge.t1), edge.t0.max(edge.t1));
    let distance = pierce.point.sub(end).length();
    if edge.degenerate || distance <= AS_READ * resolution || pierce.t < low || pierce.t > high {
        return Ok(None);
    }
    let on_edge = |t: f64| edge.curve.evaluate(t).or_refuse(KernelStage::Intersect, "pierce_at_touch");
    let onto = |face: &FaceRecord, point: Vec3| {
        crate::project_point_to_surface(&face.surface, point).or_refuse(KernelStage::Intersect, "pierce_at_touch")
    };
    // The end must be a point of the edge and of both carriers, not another loose reading.
    let foot = project_point_to_curve(&edge.curve, end).or_refuse(KernelStage::Intersect, "pierce_at_touch")?.u.clamp(low, high);
    if foot == pierce.t || on_edge(foot)?.sub(end).length() > finder {
        return Ok(None);
    }
    let seat = onto(other.face, end)?;
    if seat.distance > finder || onto(own.face, end)?.distance > finder {
        return Ok(None);
    }
    let off = |t: f64| -> Result<f64, KernelRefusal> { Ok(onto(other.face, on_edge(t)?)?.distance) };
    let mut between = 0.0f64;
    for i in 0..=STATIONS {
        between = between.max(off(pierce.t + (foot - pierce.t) * i as f64 / STATIONS as f64)?);
        if between > bar {
            return Ok(None);
        }
    }
    // An edge that never leaves the carrier lies on it: that is not a touch.
    let mut leaves = None;
    let mut beyond = pierce.t + (pierce.t - foot);
    while beyond > low && beyond < high {
        if off(beyond)? > bar {
            leaves = Some(beyond);
            break;
        }
        beyond += beyond - foot;
    }
    let limit = if beyond <= low { low } else { high };
    if leaves.is_none() && off(limit)? > bar {
        leaves = Some(limit);
    }
    let Some(leaves) = leaves else { return Ok(None) };
    // The bar alone passes a true crossing up to 36 resolutions away: such an edge dips off the
    // carrier by less than its fit wobbles. Where the crossing is shows in how the edge leaves the
    // end, and again in how it climbs past the pierce. Both must place it at the end.
    let past = on_edge(leaves)?.sub(end).length();
    let slope = slope_at(edge, foot, own.face, other.face, end)?;
    let height = off(leaves)?;
    let half_way = off(0.5 * (foot + leaves))?;
    // A NaN height declines here, a NaN slope at `by_slope` below.
    if !(slope * past <= SLOPED * height || 2.0 * half_way <= SLOPED * height) {
        return Ok(None);
    }
    let by_slope = slope * past * past / (height + slope * past);
    let Some([by_climb, farther]) = crossing_by_climb(edge, [foot, pierce.t], other.face, end, [bar, resolution])? else { return Ok(None) };
    if [by_slope, by_climb, farther].into_iter().any(|at| at.is_nan() || at > ALLOWANCE * resolution) {
        return Ok(None);
    }
    if corner_between(pierce.point, end, [own, other], records, finder)? {
        return Ok(None);
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!(
            "pierce at touch: edge {} of {:?} through {:?} moved {distance:.2e} ({:.1} r) to the section's end, edge at most {between:.1e} off between, past {bar:.1e} at {past:.2e}, a crossing at {:.1e} r by the slope there, {:.1e} r by the climb and {:.1e} r at most by the end's height, solve accepts {finder:.0e}; end {:.13e} {:.13e} {:.13e} pierce {:.13e} {:.13e} {:.13e}",
            edge.id, own.key(), other.key(), distance / resolution, by_slope / resolution, by_climb / resolution, farther / resolution,
            end.x, end.y, end.z, pierce.point.x, pierce.point.y, pierce.point.z,
        );
    }
    Ok(Some(CurveSurfaceIntersection { t: foot, u: seat.u, v: seat.v, point: end, gap: seat.distance, ..*pierce }))
}

/// The sine of the angle at which the edge leaves the carrier at `end`, zero where it touches: by
/// the edge's own tangent, or by the two faces, whose common tangent plane holds the edge. The
/// smaller, since a fitted tangent leans and faces may cross where the edge only touches.
fn slope_at(edge: &EdgeRecord, foot: f64, own: &FaceRecord, other: &FaceRecord, end: Vec3) -> Result<f64, KernelRefusal> {
    let normal = |face: &FaceRecord| -> Result<Vec3, KernelRefusal> {
        let at = crate::project_point_to_surface(&face.surface, end).or_refuse(KernelStage::Intersect, "pierce_at_touch")?;
        let (_, du, dv) = face.surface.deriv1(at.u, at.v).or_refuse(KernelStage::Intersect, "pierce_at_touch")?;
        Ok(du.cross(dv))
    };
    let (mine, carrier) = (normal(own)?, normal(other)?);
    let tangent = edge.curve.derivatives(foot, 1).or_refuse(KernelStage::Intersect, "pierce_at_touch")?[1];
    let by_edge = tangent.dot(carrier).abs() / (tangent.length() * carrier.length());
    let by_faces = mine.cross(carrier).length() / (mine.length() * carrier.length());
    // `min` passes over a NaN, which here must decline.
    Ok(if by_edge.is_nan() || by_faces.is_nan() { f64::NAN } else { by_edge.min(by_faces) })
}

/// Two readings of where the edge crosses the carrier past the end, on the pierce's side, without
/// the edge's tangent. An edge that crosses at `a` and `b` stands `c (x - a)(x - b)` off the carrier
/// at `x`. Far out its height over `x` at two stations reads the sum `a + b`; at the end itself its
/// height reads the product.
///
/// The first is the sum, with the edge's wobble added: the crossing itself where the end is the
/// other one, short of the farther where they stand on opposite sides. The second is the farther of
/// the two, from both, with what the solve cannot read added to each height. That allowance is a
/// length, so it says least of the smallest parts, and there the rule leaves most pierces alone. It
/// must: a fitted edge may bend at the end by 3e-7 of angle. On a ring of radius 0.1 that moved the
/// sum of crossings at 10.5 and -5.4 resolutions from 5.1 to -12, though the product stayed right.
///
/// Negative where the edge only climbs on that side. `None` where the edge ends before the stations.
fn crossing_by_climb(
    edge: &EdgeRecord,
    [foot, pierce]: [f64; 2],
    carrier: &FaceRecord,
    end: Vec3,
    [bar, resolution]: [f64; 2],
) -> Result<Option<[f64; 2]>, KernelRefusal> {
    let speed = edge.curve.derivatives(foot, 1).or_refuse(KernelStage::Intersect, "pierce_at_touch")?[1].length();
    let climb = |arc: f64| -> Result<Option<[f64; 2]>, KernelRefusal> {
        let t = foot + (pierce - foot).signum() * arc / speed;
        if !(t >= edge.t0.min(edge.t1) && t <= edge.t0.max(edge.t1)) {
            return Ok(None);
        }
        let point = edge.curve.evaluate(t).or_refuse(KernelStage::Intersect, "pierce_at_touch")?;
        let on = crate::project_point_to_surface(&carrier.surface, point).or_refuse(KernelStage::Intersect, "pierce_at_touch")?;
        let (at, du, dv) = carrier.surface.deriv1(on.u, on.v).or_refuse(KernelStage::Intersect, "pierce_at_touch")?;
        let along = point.sub(end).length();
        Ok(Some([along, point.sub(at).dot(du.cross(dv)) / (du.cross(dv).length() * along)]))
    };
    let (Some([near, low]), Some([far, high])) = (climb(CLIMB * resolution)?, climb(2.0 * CLIMB * resolution)?) else {
        return Ok(None);
    };
    let curving = (high - low) / (far - near);
    let sum = near - low / curving;
    // The two heights read the sum wrong by at most this for each unit they are off.
    let off_by = 2.5 / (near * curving.abs());
    let (wobble, unread) = ((0.5 * bar).max(crate::tolerance::FP_FLOOR), crate::tolerance::FP_FLOOR);
    let on_edge = edge.curve.evaluate(foot).or_refuse(KernelStage::Intersect, "pierce_at_touch")?;
    let height = crate::project_point_to_surface(&carrier.surface, on_edge).or_refuse(KernelStage::Intersect, "pierce_at_touch")?.distance;
    let (most, product) = (sum + unread * off_by, (height + unread) / curving.abs());
    Ok(Some([sum + wobble * off_by, 0.5 * (most + (most * most + 4.0 * product).sqrt())]))
}

/// Whether a corner of either face stands strictly between the two points.
fn corner_between(
    from: Vec3,
    to: Vec3,
    faces: [TaggedFace<'_>; 2],
    records: &HashMap<(u8, u64), &EdgeRecord>,
    finder: f64,
) -> Result<bool, KernelRefusal> {
    let along = to.sub(from);
    let length = along.length();
    for face in faces {
        for edge in face_edges(face, records)? {
            for t in [edge.t0, edge.t1] {
                let corner = edge.curve.evaluate(t).or_refuse(KernelStage::Intersect, "pierce_at_touch")?.sub(from);
                let reach = corner.dot(along) / length;
                if reach > finder && reach < length - finder && corner.sub(along.scale(reach / length)).length() <= finder {
                    return Ok(true);
                }
            }
        }
    }
    Ok(false)
}
