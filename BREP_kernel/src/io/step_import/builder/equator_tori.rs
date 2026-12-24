//! A torus face crossed by its carrier's outer equator. STEP measures the
//! tube's angle from there, and so does the carrier the importer builds, so
//! an edge that crosses the equator is cut in two at the seam, on this face
//! and on its neighbour: a fillet comes in with an edge more than the file
//! has. A face that covers only part of the tube needs no seam round it. It
//! is given the arc of the tube it covers, the carrier our own fillets have
//! and the writer states as a `TOROIDAL_SURFACE` again.

use super::*;
use std::f64::consts::{PI, TAU};

/// Room left between the face and the ends of its arc, in radians.
const MARGIN: f64 = 0.1;

pub(in crate::step_import) fn enabled() -> bool {
    switch!("BREP_STEP_KEEP_SEAM_EDGES", false)
}

impl<'a> SolidBuilder<'a> {
    /// Only a face with one patch loop, one that winds round neither the hole
    /// nor the tube, any others being holes in it, is known to stay within
    /// the tube angles of that loop. Every other face is left as it was.
    pub(super) fn open_tori_at_their_equator(&mut self, faces: &mut [PendingFace]) -> Result<(), String> {
        if !enabled() {
            return Ok(());
        }
        for face in faces.iter_mut() {
            let Some(crate::AnalyticSurface::Torus { frame, major_radius, minor_radius }) = face.surface.analytic().cloned() else {
                continue;
            };
            if major_radius <= minor_radius * (1.0 + 1e-6) {
                continue;
            }
            let mut cut = false;
            'edges: for (specs, _) in &face.bounds {
                for &(edge_id, _) in specs {
                    let edge = self.edge_record(edge_id);
                    if !edge.degenerate && seam_crossing_parameter(&face.surface, edge, false)?.is_some() {
                        cut = true;
                        break 'edges;
                    }
                }
            }
            if !cut {
                continue;
            }
            let angles = |point: Vec3| {
                let delta = point.sub(frame.origin);
                let height = delta.dot(frame.axis);
                let radial = delta.sub(frame.axis.scale(height));
                (radial.dot(frame.y_axis).atan2(radial.dot(frame.x_axis)), height.atan2(radial.length() - major_radius))
            };
            let short_way = |step: f64| step - TAU * (step / TAU).round();
            let mut patch: Option<(f64, f64)> = None;
            let mut known = true;
            for (specs, _) in &face.bounds {
                let mut unrolled: Vec<(f64, f64)> = Vec::new();
                for &(edge_id, forward) in specs {
                    let edge = self.edge_record(edge_id);
                    for index in 0..64 {
                        let fraction = index as f64 / 64.0;
                        let t = if forward { edge.t0 + (edge.t1 - edge.t0) * fraction } else { edge.t1 - (edge.t1 - edge.t0) * fraction };
                        let at = angles(edge.curve.evaluate(t)?);
                        unrolled.push(match unrolled.last() {
                            None => at,
                            Some(last) => (last.0 + short_way(at.0 - last.0), last.1 + short_way(at.1 - last.1)),
                        });
                    }
                }
                let (Some(&from), Some(&last)) = (unrolled.first(), unrolled.last()) else {
                    known = false;
                    break;
                };
                let to = (last.0 + short_way(from.0 - last.0), last.1 + short_way(from.1 - last.1));
                unrolled.push(to);
                let area = 0.5
                    * unrolled
                        .windows(2)
                        .map(|pair| (pair[0].0 - from.0) * (pair[1].1 - from.1) - (pair[1].0 - from.0) * (pair[0].1 - from.1))
                        .sum::<f64>();
                if (to.0 - from.0).abs() > PI || (to.1 - from.1).abs() > PI || area.abs() < 1e-9 {
                    known = false;
                    break;
                }
                if (area > 0.0) == face.same_sense {
                    let range = unrolled.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), at| (low.min(at.1), high.max(at.1)));
                    if patch.replace(range).is_some() {
                        known = false;
                        break;
                    }
                }
            }
            let (true, Some((low, high))) = (known, patch) else {
                continue;
            };
            let free = TAU - (high - low);
            if free < 4e-3 {
                continue;
            }
            let margin = MARGIN.min(0.25 * free);
            let center = frame.origin.add(frame.x_axis.scale(major_radius));
            let tube = crate::make_arc(center, frame.x_axis, frame.axis, minor_radius, low - margin, high + margin)?;
            face.surface = crate::make_revolution(frame.origin, frame.axis, &tube, TAU)?;
        }
        Ok(())
    }
}
