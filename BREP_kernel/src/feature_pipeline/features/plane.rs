//! P — Plane. Ported from the retired `PlaneFeature`.
//!
//! Produces no solid; it registers ONE named scene FRAME under `${id}` (the
//! selectable mesh name is the featureID) so a later sketch
//! can resolve its plane by name, fully headless. The frame is:
//!   - a `datum`/`face` reference's (origin, normal); or
//!   - the `orientation` (XY/XZ/YZ) base normal;
//! offset along the normal by `offset_distance`, then run through the worldUp
//! convention ([`Frame::from_origin_normal`]) — the same basis a sketch would
//! derive when it references this plane.
//!
//! `placement = "Tangent to face"` (owner 2026-12-07): the `datum` is a face of
//! any kind (cylinder, cone, sphere, torus, freeform) and the plane touches it
//! at a position on it: the foot of `position_point` (a vertex or a named
//! point) when one is picked, else the fractions `position_u` / `position_v`
//! (0..1, expressions allowed) across the face's trim box in its surface
//! parameters. The normal is the face's outward normal there; the offset moves
//! the plane along it. A position whose foot is off the face refuses. This is
//! the deliberate way to sketch tangent to a curved face: a sketch placed
//! directly on a curved face is drawn on its unrolled chart instead.

use crate::feature_pipeline::features::common;
use crate::feature_pipeline::{FeatureContext, FeatureResult, Frame};
use crate::Vec3;
use serde_json::Value;

pub fn execute(ctx: &FeatureContext) -> FeatureResult {
    match build(ctx) {
        Ok(result) => result,
        Err(error) => ctx.fail(error),
    }
}

fn build(ctx: &FeatureContext) -> Result<FeatureResult, String> {
    let offset = match ctx.param("offset_distance") {
        Some(Value::Null) | None => 0.0,
        Some(_) => ctx.number("offset_distance")?,
    };

    if is_tangent_placement(ctx.param("placement")) {
        return tangent_to_face(ctx, offset);
    }

    // A `datum` reference (a datum/construction PLANE or a FACE) takes priority
    // over `orientation`, matching `PlaneFeature.createPlaneMesh` (`datum ? … : …`).
    // The shared plane resolver treats a datum plane and a planar face identically.
    let (mut origin, normal) = match common::first_reference_name(ctx.param("datum")) {
        Some(name) => match common::resolve_plane_reference(ctx, &name) {
            Some(plane_ref) => {
                let frame = plane_ref.frame()?;
                (frame.origin, frame.z_axis)
            }
            None => {
                // Unresolved reference — register no frame; the caller repairs later.
                let mut result =
                    FeatureResult::pass_through(ctx.id.clone(), ctx.feature_type.clone());
                result.unresolved.push(name);
                return Ok(result);
            }
        },
        None => (Vec3::new(0.0, 0.0, 0.0), orientation_normal(ctx.param("orientation"))),
    };

    let unit = normal.normalized()?;
    origin = origin.add(unit.scale(offset));
    let frame = Frame::from_origin_normal(origin, normal)?;

    let mut result = FeatureResult::pass_through(ctx.id.clone(), ctx.feature_type.clone());
    result.frames.push((ctx.id.clone(), frame));
    Ok(result)
}

/// The `placement` option that selects the tangent-to-face mode.
pub const TANGENT_TO_FACE: &str = "Tangent to face";

fn is_tangent_placement(param: Option<&Value>) -> bool {
    param.and_then(Value::as_str).map(str::trim) == Some(TANGENT_TO_FACE)
}

/// The plane tangent to the `datum` face at the chosen position.
fn tangent_to_face(ctx: &FeatureContext, offset: f64) -> Result<FeatureResult, String> {
    let Some(name) = common::first_reference_name(ctx.param("datum")) else {
        return Err("plane tangent to a face: pick the face as the datum".into());
    };
    let Some(face) = ctx.scene.resolve_face(&name) else {
        let mut result = FeatureResult::pass_through(ctx.id.clone(), ctx.feature_type.clone());
        result.unresolved.push(name);
        return Ok(result);
    };
    let picked = match ctx.param("position_point").and_then(common::reference_name) {
        Some(point_name) => match resolve_position_point(ctx, &point_name) {
            Some(point) => Some(point),
            None => {
                let mut result = FeatureResult::pass_through(ctx.id.clone(), ctx.feature_type.clone());
                result.unresolved.push(point_name);
                return Ok(result);
            }
        },
        None => None,
    };
    let fraction = |key: &str| -> Result<f64, String> {
        match ctx.param(key) {
            Some(Value::Null) | None => Ok(0.5),
            Some(_) => ctx.number(key),
        }
    };
    let (fu, fv) = (fraction("position_u")?, fraction("position_v")?);
    let (point, normal) = crate::with_registered_solid_str(face.handle, |solid| {
        let record = solid
            .shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .find(|candidate| candidate.id == face.face_id)
            .ok_or_else(|| format!("face {} not found on solid", face.face_id))?;
        let surface = &record.surface;
        let (u, v) = match picked {
            Some(point) => {
                let foot = crate::project_point_to_surface(surface, point)?;
                (foot.u, foot.v)
            }
            None => {
                let [lo, hi] = trim_box(record)?;
                (lo[0] + fu * (hi[0] - lo[0]), lo[1] + fv * (hi[1] - lo[1]))
            }
        };
        let (at, du, dv) = surface.deriv1(u, v)?;
        // A picked point's foot must be a true perpendicular foot: one past the
        // surface's edge projects onto that edge, which is off the face.
        if let Some(point) = picked {
            let offset = point.sub(at);
            let distance = offset.length();
            if distance > 1e-9 * (1.0 + point.length()) {
                for tangent in [du, dv] {
                    let length = tangent.length();
                    if length > 0.0 && (offset.dot(tangent) / (distance * length)).abs() > 1e-6 {
                        return Err(format!(
                            "plane tangent to a face: the position's foot is outside the face '{name}'"
                        ));
                    }
                }
            }
        }
        let band = crate::tolerance::surface_uv_tolerance(1e-7, du.length(), dv.length());
        let class = crate::classification::parameter_point_in_face(record, crate::arrangement::Vec2 { x: u, y: v }, band)?;
        if matches!(class, crate::PolygonClass::Outside) {
            return Err(format!(
                "plane tangent to a face: the position (u {u:.6}, v {v:.6}) is outside the face '{name}'"
            ));
        }
        let mut normal = surface.normal(u, v)?;
        if !record.same_sense {
            normal = normal.scale(-1.0);
        }
        Ok((surface.evaluate(u, v)?, normal))
    })?;
    let unit = normal.normalized()?;
    let frame = Frame::from_origin_normal(point.add(unit.scale(offset)), unit)?;
    let mut result = FeatureResult::pass_through(ctx.id.clone(), ctx.feature_type.clone());
    result.frames.push((ctx.id.clone(), frame));
    Ok(result)
}

/// A picked position: a named scene point (a sketch point) or a solid vertex
/// (`Solid@x,y,z`).
fn resolve_position_point(ctx: &FeatureContext, name: &str) -> Option<Vec3> {
    if let Some(point) = ctx.scene.resolve_point(name) {
        return Some(point);
    }
    let (_, coords) = name.split_once('@')?;
    let mut parts = coords.split(',').map(str::trim);
    let mut next = || -> Option<f64> { parts.next()?.parse::<f64>().ok() };
    Some(Vec3::new(next()?, next()?, next()?))
}

/// The bounding box of a face's trim loops in its surface parameters (the
/// surface domain when the face has no loops).
fn trim_box(record: &crate::FaceRecord) -> Result<[[f64; 2]; 2], String> {
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    for loop_record in &record.loops {
        for coedge in &loop_record.coedges {
            let [a, b] = coedge.pcurve.domain()?;
            for k in 0..=16 {
                let p = coedge.pcurve.evaluate(a + (b - a) * k as f64 / 16.0)?;
                lo = [lo[0].min(p.x), lo[1].min(p.y)];
                hi = [hi[0].max(p.x), hi[1].max(p.y)];
            }
        }
    }
    if lo[0] <= hi[0] && lo[1] <= hi[1] {
        return Ok([lo, hi]);
    }
    let [u0, u1] = record.surface.domain_u()?;
    let [v0, v1] = record.surface.domain_v()?;
    Ok([[u0, v0], [u1, v1]])
}

/// The base plane normal for an `orientation` (matching `#basisFromOrientation`:
/// XY→+Z, XZ (`rotX π/2`)→−Y, YZ (`rotY π/2`)→+X).
fn orientation_normal(param: Option<&Value>) -> Vec3 {
    match param
        .and_then(|v| v.as_str())
        .map(|text| text.trim().to_uppercase())
        .as_deref()
    {
        Some("XZ") => Vec3::new(0.0, -1.0, 0.0),
        Some("YZ") => Vec3::new(1.0, 0.0, 0.0),
        _ => Vec3::new(0.0, 0.0, 1.0),
    }
}


/// Context-bar applicability ([`crate::feature_pipeline::context_offer`]):
/// a selected FACE or datum/construction PLANE can seat the plane (`datum`) — the
/// build path resolves both (an offset plane FROM a datum plane), so the offer
/// must appear for a plane selection too, not just a face.
pub fn context_applicable(probe: &crate::feature_pipeline::SelectionProbe) -> bool {
    probe.faces > 0 || probe.planes > 0
}

pub fn schema() -> serde_json::Value {
    serde_json::json!({
    "type": "P",
    "shortName": "P",
    "longName": "Plane",
    "ribbonPath": "Home/Reference/Plane",
    "commandSize": "Large",
    "displayBuilder": true,
    "inputParamsSchema": {
        "id": {
            "type": "string",
            "default_value": null,
            "hint": "unique identifier for the plane feature"
        },
        "datum": {
            "type": "reference_selection",
            "selectionFilter": [
                "PLANE",
                "FACE"
            ],
            "multiple": false,
            "default_value": null,
            "hint": "Optional reference plane or face; with Tangent to face, the face the plane touches"
        },
        "placement": {
            "help": "Tangent to face: the plane touches the datum face at a position on it.",
            "type": "options",
            "options": [
                "Offset from reference",
                "Tangent to face"
            ],
            "default_value": "Offset from reference",
            "hint": "Offset from reference: parallel to the datum plane or planar face. Tangent to face: touches a curved face at a position on it"
        },
        "position_point": {
            "help": "Optional: the plane touches the face nearest this point.",
            "appliesWhen": { "field": "placement", "is": [TANGENT_TO_FACE] },
            "type": "reference_selection",
            "selectionFilter": [
                "VERTEX"
            ],
            "multiple": false,
            "default_value": null,
            "label": "Position",
            "hint": "Tangent to face: an optional vertex or point; the plane touches the face at its foot on it"
        },
        "position_u": {
            "help": "0 to 1 across the face (used when no position is picked).",
            "appliesWhen": [{ "field": "placement", "is": [TANGENT_TO_FACE] }, { "field": "position_point", "empty": true }],
            "type": "number",
            "default_value": 0.5,
            "hint": "Tangent to face, with no position picked: 0..1 across the face in its first surface parameter"
        },
        "position_v": {
            "help": "0 to 1 along the face (used when no position is picked).",
            "appliesWhen": [{ "field": "placement", "is": [TANGENT_TO_FACE] }, { "field": "position_point", "empty": true }],
            "type": "number",
            "default_value": 0.5,
            "hint": "Tangent to face, with no position picked: 0..1 across the face in its second surface parameter"
        },
        "orientation": {
            "appliesWhen": [{ "field": "datum", "empty": true }, { "field": "placement", "isNot": [TANGENT_TO_FACE] }],
            "type": "options",
            "options": [
                "XY",
                "XZ",
                "YZ"
            ],
            "default_value": "XY",
            "hint": "Plane orientation"
        },
        "offset_distance": {
            "type": "number",
            "default_value": 0,
            "hint": "Plane offset distance"
        }
    }
})
}

