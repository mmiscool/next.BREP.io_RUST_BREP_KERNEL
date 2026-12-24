//! A straight STEP edge can follow the middle of a ruled wall yet miss
//! its short end spans between the reconciliation probes. After the cap
//! check rejects that shell, retry with the exact plane sections. A failed
//! retry must leave the original refusal intact.
use super::*;

pub(super) fn recover<T>(
    failure: StepBodyError,
    retry: impl FnOnce() -> Result<T, StepBodyError>,
) -> Result<T, StepBodyError> {
    if crate::switch!("BREP_STEP_CHORD_SECTION", true)
        && failure.message().contains(": clamped_boundary face #")
    {
        let candidate = super::super::args::boundary(std::panic::AssertUnwindSafe(retry));
        if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
            eprintln!("STEP_CHORD_SECTION selected={}", candidate.is_ok());
        }
        if let Ok(result) = candidate {
            return Ok(result);
        }
    }
    Err(failure)
}

impl SolidBuilder<'_> {
    pub(super) fn repair_chords(&mut self, faces: &[PendingFace]) -> Result<(), String> {
        let scale = 1. + solid_like_scale(&self.vertices);
        let limit = seams::reconciliation_limit(scale);
        let knit = crate::KernelTolerances::for_scale(scale, IMPORT_IDENTITY_TOLERANCE).export_knit;
        let mut repaired = false;
        for face in faces {
            let wall = &face.surface;
            if wall.degree_u.min(wall.degree_v) != 1 || wall.degree_u.max(wall.degree_v) < 2 {
                continue;
            }
            let band =
                crate::KernelTolerances::for_scale(surface_scale(wall)?, IMPORT_IDENTITY_TOLERANCE)
                    .pcurve_consistency;
            for &(id, _) in face.bounds.iter().flat_map(|(edges, _)| edges) {
                let edge = self.edge_record(id);
                if edge.curve.degree != 1
                    || edge.curve.control_points.len() != 2
                    || self.reconciled_edges.contains(&id)
                    || self.corroborated_3d_master(edge, faces, knit)
                {
                    continue;
                }
                let Some(row) = clamped_boundary::shared_row(face, faces, edge) else {
                    continue;
                };
                let start = edge.curve.evaluate(edge.t0)?;
                let end = edge.curve.evaluate(edge.t1)?;
                if !missed_section(&row, start, end, band, limit)? {
                    continue;
                }
                let record = &mut self.edges[self.edge_index[&id]];
                [record.t0, record.t1] = row.domain()?;
                record.curve = row;
                self.reconciled_edges.insert(id);
                self.capture_stage(id, || {
                    format!("replaced chord by plane section on face #{}", face.face_ref)
                });
                repaired = true;
            }
        }
        if !repaired {
            return Err("no shared section for the missed chord".into());
        }
        Ok(())
    }
}

// shared_row already proved coincident ends, positive weights, containment
// on the bounded plane and a one-sided wall. Monotone control projections
// exclude a fold. Convexity bounds the entire section inside the permitted
// tube around the chord. A single out-of-band station proves a missed arc.
fn missed_section(
    row: &NurbsCurve,
    p: Vec3,
    q: Vec3,
    band: f64,
    limit: f64,
) -> Result<bool, String> {
    let axis = q.sub(p).normalized()?;
    let length = q.sub(p).length();
    let distance = |point: Vec3| {
        let d = point.sub(p);
        d.sub(axis.scale(d.dot(axis).clamp(0., length))).length()
    };
    let mut previous = f64::NEG_INFINITY;
    for control in &row.control_points {
        let x = control.point()?;
        let along = x.sub(p).dot(axis);
        if !(along >= previous && distance(x) <= limit) {
            return Ok(false);
        }
        previous = along;
    }
    for span in row.knots.windows(2).filter(|k| k[0] < k[1]) {
        for fraction in [0.25, 0.5, 0.75] {
            let t = span[0] + fraction * (span[1] - span[0]);
            if distance(row.evaluate(t)?) > band {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

