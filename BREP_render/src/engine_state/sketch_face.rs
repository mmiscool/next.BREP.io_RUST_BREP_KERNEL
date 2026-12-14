//! The editor's view of a sketch on a curved face (owner 2026-12-07): the
//! face's boundary and holes drawn in the unrolled chart as fixed reference
//! lines (snappable, never in the solve), the seam and the next copy of the
//! chart across it on a closed face, and the sketch mapped onto the face
//! live as it is drawn.
//!
//! The chart comes from the kernel's run of the sketch
//! ([`brep_kernel::feature_pipeline::FaceChart`]); the map is rebuilt from
//! its carrier and anchor, so the preview is the kernel's map exactly.

use super::*;
use crate::sketch::tessellate::geometry_polyline_uv;
use crate::sketch::{PlaneFrame, SketchDoc};
use brep_kernel::{ChartPeriod, FaceMap};

/// The overlay group of the face's boundary in the chart.
pub(crate) const OVERLAY_FACE_BOUNDARY: &str = "sketch-face-boundary";
/// The overlay group of the sketch mapped onto the face.
pub(crate) const OVERLAY_FACE_PREVIEW: &str = "sketch-face-preview";

/// Boundary and holes: a quiet steel, like other reference geometry.
const BOUNDARY_COLOR: [f32; 3] = [0.56, 0.64, 0.72];
/// The seam of a closed face: where the chart is cut open.
const SEAM_COLOR: [f32; 3] = [0.88, 0.63, 0.25];
/// The chart's next copy across the seam (the same face again).
const GHOST_COLOR: [f32; 3] = [0.31, 0.36, 0.42];
/// The live sketch on the face.
const PREVIEW_COLOR: [f32; 3] = [0.25, 0.82, 1.0];

/// What the editor keeps of the chart while the sketch is open.
pub(crate) struct FaceSketchView {
    map: FaceMap,
    boundary: Vec<Vec<[f64; 2]>>,
    seams: Vec<Vec<[f64; 2]>>,
}

impl FaceSketchView {
    pub(crate) fn new(chart: &brep_kernel::feature_pipeline::FaceChart) -> Result<Self, String> {
        let map = FaceMap::new(&chart.surface, chart.same_sense, &chart.anchor)?;
        Ok(Self { map, boundary: chart.boundary.clone(), seams: chart.seams.clone() })
    }

    /// The whole periods that take `p` to the copy of the chart nearest `target`.
    fn turns_toward(&self, p: [f64; 2], target: [f64; 2]) -> f64 {
        match self.map.period() {
            Some(ChartPeriod::Translate(period)) if period > 0.0 => ((target[0] - p[0]) / period).round(),
            Some(ChartPeriod::Rotate { center, angle }) if angle > 0.0 => {
                let polar = |q: [f64; 2]| (q[1] - center[1]).atan2(q[0] - center[0]);
                ((polar(target) - polar(p)) / angle).round()
            }
            _ => 0.0,
        }
    }

    /// A model edge's world polyline read into the chart, to link it: each
    /// point mapped by the chart, unwrapped so the edge is one continuous line
    /// across the chart's cut, then moved as one by whole periods so its middle
    /// sits nearest `near` (the copy an existing link's points are on), or the
    /// chart origin. The kernel reads the edge the same way when it moves the
    /// linked points (`sketch/face.rs`, `chart_samples`). An edge that does not
    /// lie on the face's surface cannot be drawn in the chart: refused, saying so.
    pub(crate) fn chart_polyline(&self, world: &[[f64; 3]], near: Option<(f64, f64)>) -> Result<Vec<(f64, f64)>, String> {
        let tolerance = 1e-5 * self.map.scale().max(1.0);
        let mut chart: Vec<[f64; 2]> = Vec::with_capacity(world.len());
        for w in world {
            let p = brep_kernel::Vec3::new(w[0], w[1], w[2]);
            let mut q = self.map.to_chart(p)?;
            if self.map.to_face(q[0], q[1])?.sub(p).length() > tolerance {
                return Err("This edge does not lie on the face's surface, so it cannot be drawn in the face's chart: link an edge of this face, or one on the same cylinder, cone or extrusion".to_string());
            }
            if let Some(&previous) = chart.last() {
                q = self.shifted(q, self.turns_toward(q, previous));
            }
            chart.push(q);
        }
        let count = chart.len().max(1) as f64;
        let middle = chart.iter().fold([0.0, 0.0], |m, p| [m[0] + p[0] / count, m[1] + p[1] / count]);
        let target = near.map_or([0.0, 0.0], |(u, v)| [u, v]);
        let turns = self.turns_toward(middle, target);
        Ok(chart.into_iter().map(|p| self.shifted(p, turns)).map(|p| (p[0], p[1])).collect())
    }

    /// The chart is cut open along a seam: the face is a full turn.
    fn closed(&self) -> bool {
        !self.seams.is_empty()
    }

    /// `p` moved by `turns` periods of the chart.
    fn shifted(&self, p: [f64; 2], turns: f64) -> [f64; 2] {
        match self.map.period() {
            Some(ChartPeriod::Translate(period)) => [p[0] + turns * period, p[1]],
            Some(ChartPeriod::Rotate { center, angle }) => {
                let (sin, cos) = (turns * angle).sin_cos();
                let (dx, dy) = (p[0] - center[0], p[1] - center[1]);
                [center[0] + cos * dx - sin * dy, center[1] + sin * dx + cos * dy]
            }
            None => p,
        }
    }

    /// Every reference polyline with its color: the boundary, the seam and,
    /// on a closed face, the chart's copies one period either side.
    fn reference_lines(&self) -> Vec<(Vec<[f64; 2]>, [f32; 3])> {
        let mut lines: Vec<(Vec<[f64; 2]>, [f32; 3])> = Vec::new();
        for run in &self.boundary {
            lines.push((run.clone(), BOUNDARY_COLOR));
        }
        for seam in &self.seams {
            lines.push((seam.clone(), SEAM_COLOR));
        }
        if self.closed() {
            for turns in [-1.0, 1.0] {
                for run in &self.boundary {
                    lines.push((run.iter().map(|&p| self.shifted(p, turns)).collect(), GHOST_COLOR));
                }
            }
        }
        lines
    }

    /// The `sketch-face-boundary` overlay group, drawn on the sketch's plane.
    pub(crate) fn boundary_overlay_json(&self, plane: &PlaneFrame) -> String {
        let (mut positions, mut colors) = (Vec::<f32>::new(), Vec::<f32>::new());
        for (line, color) in self.reference_lines() {
            for pair in line.windows(2) {
                for [u, v] in [pair[0], pair[1]] {
                    let p = plane.to_world(u, v);
                    positions.extend([p[0] as f32, p[1] as f32, p[2] as f32]);
                    colors.extend(color);
                }
            }
        }
        group_json(OVERLAY_FACE_BOUNDARY, 9990, positions, colors)
    }

    /// The `sketch-face-preview` overlay group: every model geometry of `doc`
    /// mapped onto the face, lifted a hair off it along its normal.
    pub(crate) fn preview_overlay_json(&self, doc: &SketchDoc) -> String {
        let (mut positions, mut colors) = (Vec::<f32>::new(), Vec::<f32>::new());
        let step = self.map.scale() / 48.0;
        let lift = 1e-3 * self.map.scale();
        for geometry in doc.geometries.iter().filter(|geometry| !geometry.construction()) {
            let polyline = geometry_polyline_uv(geometry, doc);
            let mut on_face: Vec<[f64; 3]> = Vec::new();
            for pair in polyline.windows(2) {
                let (a, b) = (pair[0], pair[1]);
                let pieces = (((b[0] - a[0]).hypot(b[1] - a[1]) / step).ceil() as usize).clamp(1, 256);
                for k in usize::from(!on_face.is_empty())..=pieces {
                    let f = k as f64 / pieces as f64;
                    let (x, y) = (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f);
                    let (Ok(p), Ok(n)) = (self.map.to_face(x, y), self.map.normal(x, y)) else { continue };
                    let q = p.add(n.scale(lift));
                    on_face.push([q.x, q.y, q.z]);
                }
            }
            for pair in on_face.windows(2) {
                for p in pair {
                    positions.extend([p[0] as f32, p[1] as f32, p[2] as f32]);
                    colors.extend(PREVIEW_COLOR);
                }
            }
        }
        group_json(OVERLAY_FACE_PREVIEW, 9991, positions, colors)
    }

    /// `(u, v)` snapped onto the face's boundary within `radius`: a corner
    /// (a run's or a seam's end) first, else the nearest point on a line.
    /// `None` when nothing is that close.
    pub(crate) fn snap(&self, u: f64, v: f64, radius: f64) -> Option<(f64, f64)> {
        let lines = self.reference_lines();
        let corners = lines.iter().filter_map(|(line, _)| Some([*line.first()?, *line.last()?])).flatten();
        let near = |p: &[f64; 2]| (p[0] - u).hypot(p[1] - v);
        if let Some(corner) = corners.filter(|p| near(p) <= radius).min_by(|a, b| near(a).total_cmp(&near(b))) {
            return Some((corner[0], corner[1]));
        }
        let mut best: Option<([f64; 2], f64)> = None;
        for (line, _) in &lines {
            for pair in line.windows(2) {
                let (a, b) = (pair[0], pair[1]);
                let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
                let length2 = dx * dx + dy * dy;
                let t = if length2 > 0.0 { (((u - a[0]) * dx + (v - a[1]) * dy) / length2).clamp(0.0, 1.0) } else { 0.0 };
                let foot = [a[0] + t * dx, a[1] + t * dy];
                let distance = near(&foot);
                if distance <= radius && best.map_or(true, |(_, d)| distance < d) {
                    best = Some((foot, distance));
                }
            }
        }
        best.map(|(p, _)| (p[0], p[1]))
    }
}

fn group_json(name: &str, order: u32, positions: Vec<f32>, colors: Vec<f32>) -> String {
    serde_json::json!({ "groups": [{
        "name": name,
        "renderOrder": order,
        "lines": { "positions": positions, "colors": colors },
    }] })
    .to_string()
}

impl EngineState {
    /// Push the face view's two overlay groups (empty when the open sketch is
    /// not on a curved face, which clears any stale ones).
    pub(super) fn refresh_face_sketch_overlay(&mut self) {
        let (boundary, preview) = match self.sketch_edit.as_ref().and_then(|edit| Some((edit, edit.face_view.as_deref()?))) {
            Some((edit, view)) => (view.boundary_overlay_json(&edit.session.plane), view.preview_overlay_json(&edit.session.doc)),
            None => (
                format!("{{\"groups\":[{{\"name\":\"{OVERLAY_FACE_BOUNDARY}\"}}]}}"),
                format!("{{\"groups\":[{{\"name\":\"{OVERLAY_FACE_PREVIEW}\"}}]}}"),
            ),
        };
        let _ = self.set_overlay_json(&boundary);
        let _ = self.set_overlay_json(&preview);
    }

    /// A draw click's `(u, v)` snapped to the face's boundary, unless a
    /// sketch point is already within `radius` (that point wins, so a shared
    /// vertex still coincides). The boundary is never added to the sketch:
    /// the snap only places the point there.
    pub(super) fn sketch_face_snap(&self, u: f64, v: f64, radius: f64) -> (f64, f64) {
        let Some(edit) = self.sketch_edit.as_ref() else { return (u, v) };
        let Some(view) = edit.face_view.as_deref() else { return (u, v) };
        if edit.session.doc.points.iter().any(|p| (p.x - u).hypot(p.y - v) <= radius) {
            return (u, v);
        }
        view.snap(u, v, radius).unwrap_or((u, v))
    }
}
