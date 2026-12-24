//! A section that leaves a trim edge tangentially crosses it once, at the corner it leaves from.
//!
//! Next to that corner the two separate only quadratically, so a fit true to well within the
//! resolution can still wobble across the edge. Read as a pierce, the wobble cuts the section
//! short of its corner: the stretch between is dropped as neither inside nor outside, and the
//! outline stays open. Such a split is no crossing where section and edge stay within the
//! resolution of each other the whole way from it, read both ways, to a corner they share. Where
//! they part by more in between, it is a crossing and stays. So does a split on any edge the
//! section does not leave so: a section riding an arc of a rim has real junctions along it. Only
//! with `settled_run_end`: a section still drawn off its corner must not be made whole.
use super::*;
use crate::{KernelRefusal, KernelStage, OrRefuse};

/// Stations read between a split and the section's end.
const STATIONS: usize = 16;

pub(super) fn switched_on() -> bool {
    crate::switch!("BREP_IMPRINT_TANGENT_DEPARTURE", false)
}

/// Drops from `splits` those a tangential departure's wobble made on a trim edge of either face.
/// On any failure to measure, none.
pub(super) fn keep_crossings(
    curve: &NurbsCurve,
    splits: &mut Vec<f64>,
    faces: [TaggedFace<'_>; 2],
    records: &HashMap<(u8, u64), &EdgeRecord>,
    resolution: f64,
) {
    if splits.is_empty() || !super::settled_run_end::enabled() {
        return;
    }
    let Ok(wobbles) = wobbles(curve, splits, faces, records, resolution) else { return };
    if !wobbles.is_empty() {
        super::settled_run_end::acted();
        if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
            eprintln!("tangent departure: {} split(s) dropped at {wobbles:?}", wobbles.len());
        }
        splits.retain(|split| !wobbles.contains(split));
    }
}

/// The splits a tangential departure's wobble made.
fn wobbles(
    curve: &NurbsCurve,
    splits: &[f64],
    faces: [TaggedFace<'_>; 2],
    records: &HashMap<(u8, u64), &EdgeRecord>,
    resolution: f64,
) -> Result<Vec<f64>, KernelRefusal> {
    let mut edges = face_edges(faces[0], records)?;
    edges.extend(face_edges(faces[1], records)?);
    edges.retain(|edge| !edge.degenerate);
    let mut wobbles = Vec::new();
    for &split in splits.iter() {
        // A split goes only if every edge it stands on is one the section leaves tangentially.
        let (mut stands, mut leaves_all) = (false, true);
        for edge in &edges {
            if on_edge(curve, edge, split, resolution)? {
                stands = true;
                leaves_all = leaves_all && departs(curve, edge, split, resolution)?;
            }
        }
        if stands && leaves_all {
            wobbles.push(split);
        }
    }
    Ok(wobbles)
}

fn at(curve: &NurbsCurve, parameter: f64) -> Result<Vec3, KernelRefusal> {
    curve.evaluate(parameter).or_refuse(KernelStage::Intersect, "tangent_departure")
}

/// Whether the section's point at `t` stands on the edge's trimmed stretch.
fn on_edge(section: &NurbsCurve, edge: &EdgeRecord, t: f64, resolution: f64) -> Result<bool, KernelRefusal> {
    let point = at(section, t)?;
    let u = project_point_to_curve(&edge.curve, point).or_refuse(KernelStage::Intersect, "tangent_departure")?.u;
    Ok(at(&edge.curve, u.clamp(edge.t0.min(edge.t1), edge.t0.max(edge.t1)))?.sub(point).length() <= resolution)
}

/// Whether section and edge stay together from `split` back to a corner they share, and part beyond.
fn departs(section: &NurbsCurve, edge: &EdgeRecord, split: f64, resolution: f64) -> Result<bool, KernelRefusal> {
    let on_section = |u: f64| -> Result<bool, KernelRefusal> {
        let projection = project_point_to_curve(section, at(&edge.curve, u)?).or_refuse(KernelStage::Intersect, "tangent_departure")?;
        Ok(projection.distance <= resolution)
    };
    let [start, end] = section.domain().or_refuse(KernelStage::Intersect, "tangent_departure")?;
    // The middle of either on the other: the one runs along the other, and does not leave it.
    if on_edge(section, edge, 0.5 * (start + end), resolution)? || on_section(0.5 * (edge.t0 + edge.t1))? {
        return Ok(false);
    }
    let station = |from: f64, to: f64, i: usize| from + (to - from) * i as f64 / STATIONS as f64;
    let foot = project_point_to_curve(&edge.curve, at(section, split)?).or_refuse(KernelStage::Intersect, "tangent_departure")?.u;
    for corner in [start, end] {
        if (split - corner).abs() >= 0.5 * (end - start) {
            continue;
        }
        let point = at(section, corner)?;
        for vertex in [edge.t0, edge.t1] {
            let mut together = at(&edge.curve, vertex)?.sub(point).length() <= resolution;
            for i in 0..STATIONS {
                together = together
                    && on_edge(section, edge, station(split, corner, i), resolution)?
                    && on_section(station(foot, vertex, i))?;
            }
            if together {
                return Ok(true);
            }
        }
    }
    Ok(false)
}
