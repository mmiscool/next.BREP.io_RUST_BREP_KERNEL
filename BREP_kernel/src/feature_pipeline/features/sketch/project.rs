use super::*;

// ---------------------------------------------------------------------------
// Projected reference geometry — the in-context PROJECT lane
// ---------------------------------------------------------------------------

/// Resolve the sketch's optional `projectedEdges` reference_selection: each
/// name is a resident model edge — NAMESPACED COMPONENT edges included — whose
/// curve is orthographically projected onto the sketch plane and published as
/// a read-only reference PATH under `{sketchId}:REF:{edge name}`.
///
/// - Resolution is LIVE against the scene each run, so the projection follows
///   a component re-pose exactly like the plane attach (no baked geometry);
///   the reference name in `inputParams` also makes the cache's consumed-set
///   walk re-dirty this sketch whenever the source edge's producer re-runs.
/// - The published names are `{id}:`-prefixed, so the consumed-sketch purge in
///   `SceneMap::apply` removes them with the sketch; and their FIRST segment
///   is the sketch id, so they are never component-owned — downstream
///   consumers of the projected path are correctly unfenced (derived sketch
///   geometry, not component geometry).
/// - A miss is an `unresolved` entry (contract rule 1), never an error.
pub(super) fn projected_reference_paths(
    ctx: &FeatureContext,
    frame: &Frame,
    unresolved: &mut Vec<String>,
) -> Result<Vec<(String, Vec<NurbsCurve>)>, String> {
    let names = common::reference_names(ctx.param("projectedEdges"));
    if names.is_empty() {
        return Ok(Vec::new());
    }
    let normal = frame.z_axis.normalized()?;
    let mut paths = Vec::with_capacity(names.len());
    for name in names {
        let Some(edge) = ctx.scene.resolve_edge(&name) else {
            unresolved.push(name);
            continue;
        };
        // The edge curve trimmed to the edge, matching the edge-as-path
        // convention (`common::resolve_path` resolves through the same
        // `common::edge_curve`): projecting the untrimmed record curve would
        // publish a reference LONGER than the edge the user picked.
        let curve = common::edge_curve(edge)
            .map_err(|error| format!("sketch: projected {error}"))?;
        let projected = project_curve(&curve, frame.origin, normal)?;
        paths.push((format!("{}:REF:{name}", ctx.id), vec![projected]));
    }
    Ok(paths)
}

/// The `projectedEdges` of a sketch on a curved face: an edge lying on the
/// face's carrier (its own rim, a hole's edge, an edge Split Face cut, any edge
/// on the same cylinder, cone or extrusion) is published as itself, the
/// reference path `{sketchId}:REF:{edge name}`, which is already on the face;
/// its chart image is what the linked points follow. An edge off the carrier
/// cannot be drawn in the chart and is reported `unresolved`, like a missing
/// one; the editor refuses to link it and says why.
pub(super) fn face_reference_paths(
    ctx: &FeatureContext,
    map: &brep_geometry::FaceMap,
    unresolved: &mut Vec<String>,
) -> Result<Vec<(String, Vec<NurbsCurve>)>, String> {
    let names = common::reference_names(ctx.param("projectedEdges"));
    let mut paths = Vec::with_capacity(names.len());
    for name in names {
        let Some(edge) = ctx.scene.resolve_edge(&name) else {
            unresolved.push(name);
            continue;
        };
        let curve = common::edge_curve(edge).map_err(|error| format!("sketch: projected {error}"))?;
        if !super::face::on_carrier(map, &curve)? {
            unresolved.push(name);
            continue;
        }
        paths.push((format!("{}:REF:{name}", ctx.id), vec![curve]));
    }
    Ok(paths)
}

/// Project one curve onto the plane `(origin, n̂)`: every control point
/// `p → p − ((p−origin)·n̂)·n̂`, weights/knots/degree kept. Orthographic
/// projection is an AFFINE map, so the control-point image is exact for
/// rational curves too. An edge running along the plane normal degenerates to
/// a point-curve — published as-is (still a valid reference anchor).
fn project_curve(curve: &NurbsCurve, origin: Vec3, normal: Vec3) -> Result<NurbsCurve, String> {
    let mut control_points = Vec::with_capacity(curve.control_points.len());
    for cp in &curve.control_points {
        let point = cp.point()?;
        let signed = point.sub(origin).dot(normal);
        control_points.push(Vec4::from_point(point.sub(normal.scale(signed)), cp.w));
    }
    NurbsCurve::new(curve.degree, curve.knots.clone(), control_points)
}

// ---------------------------------------------------------------------------
// Linked reference POINTS follow their edge (owner bug F1, 2026-12-07)
// ---------------------------------------------------------------------------

/// Move the points of every linked edge (`persistentData.externalRefs`) onto
/// that edge as it is NOW, before the solve, and hold them there.
///
/// The editor materializes a picked edge as construction points + geometry
/// (`kind` line / circle / arc / polyline, `pointIds` in that kind's order) and
/// re-links them only when the sketch is opened. A model change made without
/// opening the sketch (an expression edit) used to leave those points where the
/// edge had been, so everything constrained to them stayed behind.
///
/// - Only an entry whose edge is listed in `projectedEdges` and resolved this run
///   (its `{id}:REF:{edge}` path is in `projected`) is moved. A listed edge that
///   no longer resolves (a BROKEN link) is already reported `unresolved` by
///   [`projected_reference_paths`]; its points keep their last coordinates and
///   are held there.
/// - An entry already on its edge (every point within `tolerance` of where it
///   would go) is left byte-for-byte as saved, so an up-to-date document solves
///   exactly as before.
/// - Each moved-or-checked point without a `⏚` gets one, in the SOLVE REQUEST
///   only (never saved): a resolved reference is held where its edge is even
///   when the user deleted its ground.
/// - The saved document is not rewritten; every regenerate re-solves from it, and
///   the editor re-links on open.
pub(super) fn follow_linked_edges(
    ctx: &FeatureContext,
    sketch: &mut Value,
    frame: &Frame,
    projected: &[(String, Vec<NurbsCurve>)],
    face: Option<&brep_geometry::FaceMap>,
) -> Result<(), String> {
    let Some(refs) = ctx.persistent.get("externalRefs").and_then(Value::as_array) else {
        return Ok(());
    };
    let listed = common::reference_names(ctx.param("projectedEdges"));
    let mut held: Vec<Value> = Vec::new();
    for entry in refs {
        let Some(edge) = entry.get("edgeName").and_then(Value::as_str) else { continue };
        let Some(point_ids) = entry.get("pointIds").and_then(Value::as_array) else { continue };
        let kind = entry.get("kind").and_then(Value::as_str).unwrap_or("");
        let path_name = format!("{}:REF:{edge}", ctx.id);
        let Some((_, curves)) = projected.iter().find(|(name, _)| *name == path_name) else {
            // A BROKEN link (listed, its edge gone): its points stay where they
            // were saved, held so a constraint of the user's cannot pull them away
            // (the editor offers Relink or Release; saved grounds may be missing in
            // an older document).
            if listed.iter().any(|name| name == edge) {
                held.extend(point_ids.iter().filter(|id| stored_point(sketch, id).is_some()).cloned());
            }
            continue;
        };
        let Some(curve) = curves.first() else { continue };
        let stored: Vec<Option<[f64; 2]>> = point_ids.iter().map(|id| stored_point(sketch, id)).collect();
        if stored.iter().any(Option::is_none) {
            continue;
        }
        let stored: Vec<[f64; 2]> = stored.into_iter().flatten().collect();
        // On a face, the edge read into the chart on the copy its saved points
        // were drawn on (a link made across the seam stays where it was).
        let samples = match face {
            Some(map) => {
                let count = stored.len() as f64;
                let middle = stored.iter().fold([0.0, 0.0], |m, p| [m[0] + p[0] / count, m[1] + p[1] / count]);
                Some(super::face::chart_samples(map, curve, Some(middle))?)
            }
            None => None,
        };
        let [t0, t1] = curve.domain()?;
        let at = |f: f64| -> Result<[f64; 2], String> {
            match (face, &samples) {
                (Some(map), Some(samples)) => super::face::chart_at(map, curve, samples, f),
                _ => {
                    let p = curve.evaluate(t0 + (t1 - t0) * f)?.sub(frame.origin);
                    Ok([p.dot(frame.x_axis), p.dot(frame.y_axis)])
                }
            }
        };
        let Some(target) = link_target(kind, &stored, &at)? else { continue };
        let extent = target.iter().chain(stored.iter()).fold(0.0_f64, |m, p| m.max(p[0].abs()).max(p[1].abs()));
        let tolerance = 1e-6 * extent.max(1.0);
        let current = target.iter().zip(&stored).all(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1]) <= tolerance)
            || (kind == "polyline" && polyline_on_curve(&stored, &at, tolerance)?);
        if !current {
            for (id, p) in point_ids.iter().zip(&target) {
                set_point(sketch, id, *p);
            }
        }
        held.extend(point_ids.iter().cloned());
    }
    hold_points(sketch, &held);
    Ok(())
}

/// Where a link of `kind` puts its points on the edge `at(f)`, `f ∈ [0, 1]`,
/// keeping the saved points' orientation. `None` for an unknown kind or a point
/// count that does not fit it (the editor rebuilds such a link on open).
fn link_target(
    kind: &str,
    stored: &[[f64; 2]],
    at: &dyn Fn(f64) -> Result<[f64; 2], String>,
) -> Result<Option<Vec<[f64; 2]>>, String> {
    let sub = |a: [f64; 2], b: [f64; 2]| [a[0] - b[0], a[1] - b[1]];
    let dot = |a: [f64; 2], b: [f64; 2]| a[0] * b[0] + a[1] * b[1];
    Ok(match (kind, stored.len()) {
        ("line", 2) => {
            let (a, b) = (at(0.0)?, at(1.0)?);
            // The saved direction decides which end is which: matching ends by
            // distance would swap them exactly when the edge moved far.
            Some(if dot(sub(b, a), sub(stored[1], stored[0])) >= 0.0 { vec![a, b] } else { vec![b, a] })
        }
        ("circle", 2) => {
            let Some(center) = circumcenter(at(0.0)?, at(1.0 / 3.0)?, at(2.0 / 3.0)?) else { return Ok(None) };
            let radius = sub(at(0.0)?, center);
            let radius = radius[0].hypot(radius[1]);
            // The rim point keeps its angle about the center.
            let d = sub(stored[1], stored[0]);
            let length = d[0].hypot(d[1]);
            let rim = if length > 0.0 { [center[0] + radius * d[0] / length, center[1] + radius * d[1] / length] } else { at(0.0)? };
            Some(vec![center, rim])
        }
        ("arc", 3) => {
            let (start, middle, end) = (at(0.0)?, at(0.5)?, at(1.0)?);
            let Some(center) = circumcenter(start, middle, end) else { return Ok(None) };
            // The editor's convention: counter-clockwise from start to end.
            let (s, m) = (sub(start, center), sub(middle, center));
            Some(if s[0] * m[1] - s[1] * m[0] >= 0.0 { vec![center, start, end] } else { vec![center, end, start] })
        }
        ("polyline", n) if n >= 2 => {
            let mut samples = Vec::with_capacity(n);
            for k in 0..n {
                samples.push(at(k as f64 / (n - 1) as f64)?);
            }
            if dot(sub(samples[n - 1], samples[0]), sub(stored[n - 1], stored[0])) < 0.0 {
                samples.reverse();
            }
            Some(samples)
        }
        _ => None,
    })
}

/// A polyline link is current when its ends are the edge's ends and every point
/// lies on the edge (its points came from the display tessellation, not from
/// even parameter steps, so they are compared with the curve, not with samples).
fn polyline_on_curve(
    stored: &[[f64; 2]],
    at: &dyn Fn(f64) -> Result<[f64; 2], String>,
    tolerance: f64,
) -> Result<bool, String> {
    // 512 chords through the even samples; the odd samples measure how far
    // the curve bows off those chords, which is added to the allowance.
    const STEPS: usize = 1024;
    let mut dense = Vec::with_capacity(STEPS + 1);
    for k in 0..=STEPS {
        dense.push(at(k as f64 / STEPS as f64)?);
    }
    let near = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]) <= tolerance;
    let (first, last) = (stored[0], stored[stored.len() - 1]);
    let ends = (near(first, dense[0]) && near(last, dense[STEPS])) || (near(first, dense[STEPS]) && near(last, dense[0]));
    let chords: Vec<([f64; 2], [f64; 2])> = (0..STEPS / 2).map(|k| (dense[2 * k], dense[2 * k + 2])).collect();
    let sag = (0..STEPS / 2).map(|k| segment_distance(dense[2 * k + 1], chords[k].0, chords[k].1)).fold(0.0_f64, f64::max);
    Ok(ends && stored.iter().all(|&p| chords.iter().any(|&(a, b)| segment_distance(p, a, b) <= tolerance + sag)))
}

fn segment_distance(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let length2 = dx * dx + dy * dy;
    let t = if length2 > 0.0 { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2).clamp(0.0, 1.0) } else { 0.0 };
    (p[0] - a[0] - t * dx).hypot(p[1] - a[1] - t * dy)
}

fn circumcenter(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> Option<[f64; 2]> {
    let d = 2.0 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]));
    if d.abs() < 1e-300 {
        return None;
    }
    let (a2, b2, c2) = (a[0] * a[0] + a[1] * a[1], b[0] * b[0] + b[1] * b[1], c[0] * c[0] + c[1] * c[1]);
    Some([
        (a2 * (b[1] - c[1]) + b2 * (c[1] - a[1]) + c2 * (a[1] - b[1])) / d,
        (a2 * (c[0] - b[0]) + b2 * (a[0] - c[0]) + c2 * (b[0] - a[0])) / d,
    ])
}

/// Sketch ids are numbers or strings; a saved number may be written `6` or `6.0`.
fn same_id(a: &Value, b: &Value) -> bool {
    a == b || matches!((a.as_f64(), b.as_f64()), (Some(x), Some(y)) if x == y)
}

fn stored_point(sketch: &Value, id: &Value) -> Option<[f64; 2]> {
    let point = sketch.get("points")?.as_array()?.iter().find(|p| p.get("id").is_some_and(|pid| same_id(pid, id)))?;
    Some([point.get("x")?.as_f64()?, point.get("y")?.as_f64()?])
}

fn set_point(sketch: &mut Value, id: &Value, p: [f64; 2]) {
    let Some(points) = sketch.get_mut("points").and_then(Value::as_array_mut) else { return };
    if let Some(point) = points.iter_mut().find(|point| point.get("id").is_some_and(|pid| same_id(pid, id))) {
        point["x"] = Value::from(p[0]);
        point["y"] = Value::from(p[1]);
    }
}

/// A `⏚` for each of `ids` that has none, in the solve request only.
fn hold_points(sketch: &mut Value, ids: &[Value]) {
    if ids.is_empty() {
        return;
    }
    let Some(object) = sketch.as_object_mut() else { return };
    let constraints = object.entry("constraints").or_insert_with(|| Value::Array(Vec::new()));
    let Some(constraints) = constraints.as_array_mut() else { return };
    for id in ids {
        let grounded = constraints.iter().any(|c| {
            c.get("type").and_then(Value::as_str) == Some("⏚")
                && c.get("points").and_then(Value::as_array).is_some_and(|ps| ps.iter().any(|p| same_id(p, id)))
        });
        if !grounded {
            let key = id.as_str().map(str::to_string).unwrap_or_else(|| id.to_string());
            constraints.push(serde_json::json!({ "id": format!("linked-edge-hold:{key}"), "type": "⏚", "points": [id] }));
        }
    }
}
