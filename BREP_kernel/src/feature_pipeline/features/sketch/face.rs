//! A sketch on a curved face, drawn in the face's unrolled
//! chart.
//!
//! Dispatch is on `persistentData.faceMap`, never on the face being curved:
//! the app writes `{"mode": "unrolled"}` when it creates a sketch on a
//! non-planar face, and the editor adds the chart's `anchor` (and the `kind`
//! it was drawn on) at commit. A sketch without `faceMap` takes the planar
//! path byte for byte, including an older sketch on a cylinder face, which
//! [`common::face_frame`] reads as its tangent plane.
//!
//! The sketch's 2D geometry is in chart coordinates (true lengths on the
//! face). The pipeline publishes the chart's tangent frame under the sketch
//! id (where the editor opens), every solved point mapped onto the face, one
//! certified 3D curve on the face per model geometry (`{id}:G{gid}`), and
//! the longest open chain as the sketch path. It publishes NO planar profile:
//! a closed loop on a curved face is not flat.

use super::*;
use super::geometry::{ellipse_point, Loop, SegKind, Segment};
use brep_geometry::{CurveOnFace, FaceMap, FaceMapAnchor};

/// `persistentData.faceMap` when the sketch is drawn on a face's chart.
pub(super) fn request<'a>(ctx: &'a FeatureContext) -> Option<&'a Value> {
    ctx.persistent.get("faceMap").filter(|value| value.is_object())
}

fn vec3_of(value: Option<&Value>) -> Option<Vec3> {
    let array = value?.as_array()?;
    if array.len() != 3 {
        return None;
    }
    Some(Vec3::new(array[0].as_f64()?, array[1].as_f64()?, array[2].as_f64()?))
}

/// The stored anchor, `{"origin": [x,y,z], "up": [x,y,z]}`.
fn stored_anchor(request: &Value) -> Option<FaceMapAnchor> {
    let anchor = request.get("anchor")?;
    Some(FaceMapAnchor { origin: vec3_of(anchor.get("origin"))?, up: vec3_of(anchor.get("up"))? })
}

/// The face's resolved map, or the reference name that did not resolve.
pub(super) enum Resolved {
    Map(Box<FaceMap>, crate::feature_pipeline::FaceRef, Box<crate::feature_pipeline::FaceChart>),
    Unresolved(String),
}

/// Resolve the chart from the `sketchPlane` face and the stored anchor. A
/// fresh sketch (no anchor yet) is anchored at the middle of the face's
/// parameter box, with chart +y on the ruling direction picked by
/// [`FaceMapAnchor::default_up`].
pub(super) fn resolve(ctx: &FeatureContext, request: &Value) -> Result<Resolved, String> {
    let Some(name) = common::first_reference_name(ctx.param("sketchPlane")) else {
        return Err("sketch on a curved face: no face is picked as the sketch plane".into());
    };
    let Some(face) = ctx.scene.resolve_face(&name) else {
        return Ok(Resolved::Unresolved(name));
    };
    let anchor = stored_anchor(request);
    let (map, chart) = crate::with_registered_solid_str(face.handle, |solid| {
        let record = solid
            .shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .find(|candidate| candidate.id == face.face_id)
            .ok_or_else(|| format!("face {} not found on solid", face.face_id))?;
        let anchor = match anchor {
            Some(anchor) => anchor,
            None => {
                let origin = face_middle(record)?;
                // Build once to learn the ruling direction, then apply the
                // creation rule for the sign of chart +y.
                let probe = FaceMap::new(&record.surface, record.same_sense, &FaceMapAnchor { origin, up: Vec3::new(0.0, 1.0, 0.0) })?;
                FaceMapAnchor { origin, up: FaceMapAnchor::default_up(probe.anchor()?.up) }
            }
        };
        let map = FaceMap::new(&record.surface, record.same_sense, &anchor)?;
        let chart = face_chart(solid, record, &map)?;
        Ok((map, chart))
    })
    .map_err(|error| {
        if error.contains("cannot be unrolled") {
            format!("sketch on a curved face: {error}. To sketch tangent to it, place a Plane with Tangent to face and sketch on that plane")
        } else {
            format!("sketch on a curved face: {error}")
        }
    })?;
    if let Some(kind) = request.get("kind").and_then(Value::as_str) {
        if kind != map.kind().as_str() {
            return Err(format!(
                "sketch on a curved face: it was drawn on a {kind} face, but the face '{name}' is now a {}",
                map.kind().as_str()
            ));
        }
    }
    Ok(Resolved::Map(Box::new(map), face, Box::new(chart)))
}

/// Chart samples per boundary edge (a ruling line needs two; the rest are
/// arcs and splines, drawn as polylines in the editor).
const EDGE_SAMPLES: usize = 48;

/// `p` moved by `turns` whole periods of `map`'s chart.
fn moved(map: &FaceMap, p: [f64; 2], turns: f64) -> [f64; 2] {
    if turns == 0.0 {
        return p;
    }
    match map.period() {
        Some(brep_geometry::ChartPeriod::Translate(period)) => [p[0] + turns * period, p[1]],
        Some(brep_geometry::ChartPeriod::Rotate { center, angle }) => {
            let (sin, cos) = (turns * angle).sin_cos();
            let (dx, dy) = (p[0] - center[0], p[1] - center[1]);
            [center[0] + cos * dx - sin * dy, center[1] + sin * dx + cos * dy]
        }
        None => p,
    }
}

/// The whole periods that take `p` to the copy of the chart nearest `target`.
fn turns_toward(map: &FaceMap, p: [f64; 2], target: [f64; 2]) -> f64 {
    match map.period() {
        Some(brep_geometry::ChartPeriod::Translate(period)) if period > 0.0 => ((target[0] - p[0]) / period).round(),
        Some(brep_geometry::ChartPeriod::Rotate { center, angle }) if angle > 0.0 => {
            let polar = |q: [f64; 2]| (q[1] - center[1]).atan2(q[0] - center[0]);
            ((polar(target) - polar(p)) / angle).round()
        }
        _ => 0.0,
    }
}

/// `p` moved by whole periods of `map`'s chart to the copy nearest `previous`,
/// so a boundary walked across the chart's cut stays one continuous line.
fn nearest_copy(map: &FaceMap, previous: [f64; 2], p: [f64; 2]) -> [f64; 2] {
    moved(map, p, turns_toward(map, p, previous))
}

/// Samples per model edge read into the chart: enough to unwrap it (each step
/// far shorter than a period) and to pick the copy a point of it lands on.
const LINK_SAMPLES: usize = 64;

/// `curve` read into `map`'s chart: `LINK_SAMPLES + 1` points along its
/// parameter, unwrapped so it is one continuous line across the chart's cut,
/// then moved as one by whole periods so their middle sits nearest `near`
/// (the copy a link's saved points were drawn on), or nearest the chart
/// origin.
pub(super) fn chart_samples(map: &FaceMap, curve: &NurbsCurve, near: Option<[f64; 2]>) -> Result<Vec<[f64; 2]>, String> {
    let [a, b] = curve.domain()?;
    let mut samples: Vec<[f64; 2]> = Vec::with_capacity(LINK_SAMPLES + 1);
    for k in 0..=LINK_SAMPLES {
        let mut p = map.to_chart(curve.evaluate(a + (b - a) * k as f64 / LINK_SAMPLES as f64)?)?;
        if let Some(&previous) = samples.last() {
            p = nearest_copy(map, previous, p);
        }
        samples.push(p);
    }
    let count = samples.len() as f64;
    let middle = samples.iter().fold([0.0, 0.0], |m, p| [m[0] + p[0] / count, m[1] + p[1] / count]);
    let turns = turns_toward(map, middle, near.unwrap_or([0.0, 0.0]));
    Ok(samples.into_iter().map(|p| moved(map, p, turns)).collect())
}

/// The chart point of `curve` at `f ∈ [0, 1]` of its parameter, exact, on
/// the copy of the chart its [`chart_samples`] lie on.
pub(super) fn chart_at(map: &FaceMap, curve: &NurbsCurve, samples: &[[f64; 2]], f: f64) -> Result<[f64; 2], String> {
    let [a, b] = curve.domain()?;
    let guide = samples[((f.clamp(0.0, 1.0) * (samples.len() - 1) as f64).round() as usize).min(samples.len() - 1)];
    Ok(nearest_copy(map, guide, map.to_chart(curve.evaluate(a + (b - a) * f)?)?))
}

/// Whether `curve` lies on `map`'s carrier: each of its chart samples maps
/// back onto the point it was read from, within `1e-5` of the face's scale
/// (an edge Split Face cut, the face's own rim, a hole's edge). An edge off
/// the carrier (the top of a raised letter, another body's edge) does not.
pub(super) fn on_carrier(map: &FaceMap, curve: &NurbsCurve) -> Result<bool, String> {
    let [a, b] = curve.domain()?;
    let tolerance = 1e-5 * map.scale().max(1.0);
    for k in 0..=32 {
        let p = curve.evaluate(a + (b - a) * k as f64 / 32.0)?;
        let [x, y] = map.to_chart(p)?;
        if map.to_face(x, y)?.sub(p).length() > tolerance {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The face's boundary in `map`'s chart, for the editor ([`crate::feature_pipeline::FaceChart`]).
/// Each loop is walked once and unwrapped continuously; a seam coedge (its
/// edge used twice by this face) ends the current run and is listed apart.
fn face_chart(solid: &crate::BrepSolid, record: &crate::FaceRecord, map: &FaceMap) -> Result<crate::feature_pipeline::FaceChart, String> {
    let mut uses: std::collections::HashMap<u64, usize> = std::collections::HashMap::new();
    for coedge in record.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
        *uses.entry(coedge.edge_id).or_default() += 1;
    }
    let (mut boundary, mut seams) = (Vec::new(), Vec::new());
    for loop_record in &record.loops {
        let count = loop_record.coedges.len();
        // Start right after a seam, so no run is split at the loop's start.
        let start = loop_record.coedges.iter().position(|c| uses[&c.edge_id] > 1).map_or(0, |i| (i + 1) % count.max(1));
        let mut run: Vec<[f64; 2]> = Vec::new();
        let mut previous: Option<[f64; 2]> = None;
        for k in 0..count {
            let coedge = &loop_record.coedges[(start + k) % count];
            let edge = solid
                .edges
                .iter()
                .find(|edge| edge.id == coedge.edge_id)
                .ok_or_else(|| format!("face boundary: edge {} not found", coedge.edge_id))?;
            let mut samples = Vec::with_capacity(EDGE_SAMPLES + 1);
            for i in 0..=EDGE_SAMPLES {
                let f = i as f64 / EDGE_SAMPLES as f64;
                let f = if coedge.forward { f } else { 1.0 - f };
                let mut p = map.to_chart(edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * f)?)?;
                if let Some(previous) = previous {
                    p = nearest_copy(map, previous, p);
                }
                previous = Some(p);
                samples.push(p);
            }
            if uses[&coedge.edge_id] > 1 {
                if run.len() > 1 {
                    boundary.push(std::mem::take(&mut run));
                }
                run.clear();
                seams.push(samples);
            } else {
                if run.last().is_some() {
                    samples.remove(0);
                }
                run.extend(samples);
            }
        }
        if run.len() > 1 {
            boundary.push(run);
        }
    }
    let anchor = map.anchor()?;
    Ok(crate::feature_pipeline::FaceChart { surface: record.surface.clone(), same_sense: record.same_sense, anchor, boundary, seams })
}

/// The point at the middle of the face's trim box in its surface parameters.
fn face_middle(record: &crate::FaceRecord) -> Result<Vec3, String> {
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    for loop_record in &record.loops {
        for coedge in &loop_record.coedges {
            let [a, b] = coedge.pcurve.domain()?;
            for k in 0..=8 {
                let p = coedge.pcurve.evaluate(a + (b - a) * k as f64 / 8.0)?;
                lo = [lo[0].min(p.x), lo[1].min(p.y)];
                hi = [hi[0].max(p.x), hi[1].max(p.y)];
            }
        }
    }
    let (u, v) = if lo[0] <= hi[0] && lo[1] <= hi[1] {
        (0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1]))
    } else {
        let [u0, u1] = record.surface.domain_u()?;
        let [v0, v1] = record.surface.domain_v()?;
        (0.5 * (u0 + u1), 0.5 * (v0 + v1))
    };
    record.surface.evaluate(u, v)
}

/// The full `persistentData` to fold back when the stored `faceMap` lacks
/// the chart's `kind` or `anchor` (a sketch's first run after creation): the
/// chart is then fixed where it was first resolved, and a later change of
/// the face's kind is reported instead of silently remapped. `None` when the
/// record is already complete, so a committed sketch never rewrites itself.
pub(super) fn completed_record(ctx: &FeatureContext, map: &FaceMap) -> Result<Option<Value>, String> {
    let Some(request) = request(ctx) else { return Ok(None) };
    if request.get("kind").is_some() && request.get("anchor").is_some() {
        return Ok(None);
    }
    let anchor = map.anchor()?;
    let mut record = request.clone();
    record["kind"] = Value::from(map.kind().as_str());
    if record.get("anchor").is_none() {
        record["anchor"] = serde_json::json!({
            "origin": [anchor.origin.x, anchor.origin.y, anchor.origin.z],
            "up": [anchor.up.x, anchor.up.y, anchor.up.z],
        });
    }
    let mut persistent = if ctx.persistent.is_object() { ctx.persistent.clone() } else { serde_json::json!({}) };
    persistent["faceMap"] = record;
    Ok(Some(persistent))
}

/// Refuse a mapped curve that leaves the face: the chart covers the whole
/// carrier (every turn of a cylinder, the cone beyond the face's rims), but
/// a sketch on a face publishes curves ON the face. 33 samples per curve are
/// classified against the face's trims; a sample on the boundary counts as
/// on the face.
pub(super) fn check_on_face<'a>(
    face: crate::feature_pipeline::FaceRef,
    name: Option<&str>,
    band: Option<&super::face_band::Band<'_>>,
    curves: impl IntoIterator<Item = (&'a NurbsCurve, &'a Segment, bool)>,
) -> Result<(), String> {
    crate::with_registered_solid_str(face.handle, |solid| {
        let record = solid
            .shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .find(|candidate| candidate.id == face.face_id)
            .ok_or_else(|| format!("face {} not found on solid", face.face_id))?;
        for (curve, segment, reversed) in curves {
            let [a, b] = curve.domain()?;
            for k in 0..=32 {
                let t = k as f64 / 32.0;
                let point = curve.evaluate(a + (b - a) * t)?;
                let foot = crate::project_point_to_surface(&record.surface, point)?;
                let (at, du, dv) = record.surface.deriv1(foot.u, foot.v)?;
                // A point past the end of a bounded carrier projects onto its
                // edge, where the trims read "on the boundary": its distance
                // from that foot is what says it left.
                let gap = at.sub(point).length();
                let beyond = gap > 1e-6 * at.length().max(1.0)
                    || band.is_some_and(|check| {
                        check.past_end(&record.surface, gap, segment, if reversed { 1. - t } else { t })
                    });
                let band = crate::tolerance::surface_uv_tolerance(1e-6, du.length(), dv.length());
                let class = crate::classification::parameter_point_in_face(
                    record,
                    crate::arrangement::Vec2 { x: foot.u, y: foot.v },
                    band,
                )?;
                if beyond || matches!(class, crate::PolygonClass::Outside) {
                    return Err(format!(
                        "sketch on a curved face: {} runs off the face (at {:.4}, {:.4}, {:.4}); keep model geometry on the face, or make it construction",
                        name.unwrap_or("a geometry"),
                        point.x,
                        point.y,
                        point.z
                    ));
                }
            }
        }
        Ok(())
    })
}

/// The chart frame the editor opens on: where the unrolled sheet touches
/// the face. `z_axis` is the outward normal.
pub(super) fn frame(map: &FaceMap) -> Result<Frame, String> {
    let chart = map.tangent_frame()?;
    Ok(Frame { origin: chart.origin, x_axis: chart.x_axis, y_axis: chart.y_axis, z_axis: chart.normal })
}

/// The mapping tolerance: the certified distance of every mapped curve from
/// the exact image on the face.
pub(super) fn tolerance(map: &FaceMap) -> f64 {
    1e-7 * map.scale().max(1.0)
}

/// A point of `segment` in the chart at `t ∈ [0, 1]`, `a → b`.
pub(super) fn chart_point(segment: &Segment, t: f64) -> [f64; 2] {
    match &segment.kind {
        SegKind::Line => [segment.a[0] + (segment.b[0] - segment.a[0]) * t, segment.a[1] + (segment.b[1] - segment.a[1]) * t],
        SegKind::Arc { center, radius, start_angle, sweep } => {
            let angle = start_angle + sweep * t;
            [center[0] + radius * angle.cos(), center[1] + radius * angle.sin()]
        }
        SegKind::Bezier { controls } => {
            let spans = (controls.len() - 1) / 3;
            let scaled = (t * spans as f64).clamp(0.0, spans as f64);
            let span = (scaled.floor() as usize).min(spans - 1);
            let s = scaled - span as f64;
            let p = &controls[span * 3..span * 3 + 4];
            let b = [(1.0 - s).powi(3), 3.0 * s * (1.0 - s).powi(2), 3.0 * s * s * (1.0 - s), s.powi(3)];
            [
                b[0] * p[0][0] + b[1] * p[1][0] + b[2] * p[2][0] + b[3] * p[3][0],
                b[0] * p[0][1] + b[1] * p[1][1] + b[2] * p[2][1] + b[3] * p[3][1],
            ]
        }
        SegKind::EllipseHalf { center, major, minor, upper } => {
            let start = if *upper { PI } else { 0.0 };
            ellipse_point(*center, *major, *minor, start + PI * t)
        }
        SegKind::EllipseArc { center, major, minor, start, sweep } => ellipse_point(*center, *major, *minor, start + sweep * t),
    }
}

/// The certified 3D curve of `segment` on the face, oriented `a → b`
/// (`b → a` when `reversed`).
pub(super) fn segment_curve(map: &FaceMap, segment: &Segment, reversed: bool) -> Result<NurbsCurve, String> {
    let tolerance = tolerance(map);
    let mapped: CurveOnFace = match segment.kind {
        SegKind::Line if reversed => map.map_line(segment.b, segment.a, tolerance)?,
        SegKind::Line => map.map_line(segment.a, segment.b, tolerance)?,
        _ if reversed => map.map_curve(&|t| chart_point(segment, 1.0 - t), tolerance)?,
        _ => map.map_curve(&|t| chart_point(segment, t), tolerance)?,
    };
    Ok(mapped.curve)
}

/// Refuse a closed loop wider than one period of the chart.
pub(super) fn check_loop(map: &FaceMap, entries: &[(&Segment, bool)]) -> Result<(), String> {
    let mut samples = Vec::new();
    for (segment, reversed) in entries {
        for k in 0..32 {
            let t = k as f64 / 32.0;
            samples.push(chart_point(segment, if *reversed { 1.0 - t } else { t }));
        }
    }
    map.check_closed_loop(&samples).map_err(|error| format!("sketch on a curved face: {error}"))
}

/// [`check_loop`] for an assembled [`Loop`].
pub(super) fn check_assembled_loop(map: &FaceMap, loop_data: &Loop) -> Result<(), String> {
    let entries: Vec<(&Segment, bool)> = loop_data.entries.iter().map(|(segment, reversed)| (segment, *reversed)).collect();
    check_loop(map, &entries)
}

/// The chart point `(x, y)` on the face.
pub(super) fn point(map: &FaceMap, x: f64, y: f64) -> Result<Vec3, String> {
    map.to_face(x, y).map_err(|error| format!("sketch on a curved face: {error}"))
}
