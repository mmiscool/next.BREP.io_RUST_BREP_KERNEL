//! HULL — Hull: the convex hull of solids with flat faces, the smallest
//! convex solid holding them all.
//!
//! - `inputParams.solids` — the operands (solid names). They are consumed:
//!   the hull takes the first operand's name, as a Boolean's result does.
//! - `inputParams.emptyOperands` — `"empty-set"` reads an operand an earlier
//!   feature left empty as nothing (the OpenSCAD import writes it); with every
//!   operand empty the hull is empty too.
//!
//! The hull is exact for operands whose faces are all flat: its corners are
//! the operands' extreme corners, its faces the flat facets they span
//! ([`crate::convex_hull_brep`]). Balls of one radius are exact too: their
//! hull is the hull of their centres grown by the radius
//! ([`crate::grown_convex_brep`]), so eight on a box's corners make a box
//! with round edges and corners. Any other operand with a curved face is
//! refused by name (`hull_curved_operand`), as are corners that span no
//! volume. Face `i` is named `${id}_F[i]`.
//!
//! The OpenSCAD import writes this feature for `hull()`; no workbench offers
//! it until it takes curved operands.

use crate::feature_pipeline::features::common;
use crate::feature_pipeline::{FeatureContext, FeatureRefusal, FeatureResult};
use crate::{AnalyticSurface, KernelRefusal, KernelStage, Vec3};

pub fn execute(ctx: &FeatureContext) -> FeatureResult {
    match build(ctx) {
        Ok(result) => result,
        Err(error) => ctx.fail(error),
    }
}

fn build(ctx: &FeatureContext) -> Result<FeatureResult, FeatureRefusal> {
    let mut result = FeatureResult::empty(ctx.id.clone(), ctx.feature_type.clone());
    let names = common::reference_name_array(ctx.param("solids"));
    let Some(name) = names.first().cloned() else { return Ok(result) };
    let resolved = common::resolve_solid_names(ctx.scene, &names, &mut result.unresolved);
    if common::empty_operands_as_empty_set(ctx)? {
        common::drop_emptied(ctx, &mut result.unresolved);
    }
    if !result.unresolved.is_empty() {
        result.note_did_nothing(&names);
        return Ok(result);
    }
    // Balls of one radius: the hull of their centres grown by it. Any doubt
    // (another operand, another radius, a refusal) leaves it to the flat hull.
    let balls: Option<Vec<(Vec3, f64)>> = resolved.iter().map(|(_, handle)| ball(*handle)).collect();
    let grown = balls.filter(|b| !b.is_empty() && b.iter().all(|(_, r)| same_radius(*r, b[0].1))).and_then(|b| {
        let centres: Vec<Vec3> = b.iter().map(|(c, _)| *c).collect();
        crate::grown_convex_brep(&centres, b[0].1).ok()
    });
    let mut solid = match grown {
        Some(solid) => solid,
        None => {
            let mut points = Vec::new();
            for (operand, handle) in &resolved {
                points.extend(flat_corners(*handle, operand)?);
            }
            if resolved.is_empty() {
                return Ok(result);
            }
            crate::convex_hull_brep(&points)?
        }
    };
    result.removed = resolved.into_iter().map(|(operand, _)| operand).collect();
    for (i, face) in solid.shells.iter_mut().flat_map(|s| s.faces.iter_mut()).enumerate() {
        face.name = Some(format!("{}_F[{i}]", ctx.id));
    }
    result.added.push(common::register_added(solid, &name));
    Ok(result)
}

/// The corners of an operand whose faces are all flat (its edges then all
/// straight); an operand with a curved face is refused by name.
fn flat_corners(handle: u32, operand: &str) -> Result<Vec<Vec3>, FeatureRefusal> {
    flat_solid(handle, operand, "hull_curved_operand", "a hull (other than of balls of one radius)").map(|(corners, _)| corners)
}

/// Two radii that are one within rounding.
fn same_radius(a: f64, b: f64) -> bool {
    (a - b).abs() <= 64.0 * f64::EPSILON * a.abs().max(b.abs())
}

/// A ball: an operand whose faces all lie on one exact sphere and which holds
/// that whole ball (not a cap of it). Its centre and radius.
pub(crate) fn ball(handle: u32) -> Option<(Vec3, f64)> {
    crate::with_registered_solid_str(handle, |solid| {
        let mut found: Option<(Vec3, f64)> = None;
        for face in solid.shells.iter().flat_map(|s| &s.faces) {
            let Some(AnalyticSurface::Sphere { frame, radius }) = face.surface.analytic() else { return Ok(None) };
            match found {
                None => found = Some((frame.origin, *radius)),
                Some((c, r)) if same_radius(r, *radius) && c.sub(frame.origin).length() <= 64.0 * f64::EPSILON * (c.length() + r) => {}
                Some(_) => return Ok(None),
            }
        }
        let Some((c, r)) = found else { return Ok(None) };
        let whole = 4.0 / 3.0 * std::f64::consts::PI * r.powi(3);
        let volume = crate::solid_mass_properties(solid).map_err(|e| e.to_string())?.volume.abs();
        Ok(((volume - whole).abs() <= 1e-9 * whole).then_some((c, r)))
    })
    .ok()
    .flatten()
}

/// An operand whose faces are all flat: its corners and each face's plane (a
/// point on it and its normal, either way round). An operand with a curved
/// face is refused as `what`, naming `built` (what is built of flat-faced
/// solids only).
pub(crate) fn flat_solid(
    handle: u32,
    operand: &str,
    what: &'static str,
    built: &str,
) -> Result<(Vec<Vec3>, Vec<(Vec3, Vec3)>), FeatureRefusal> {
    let found = crate::with_registered_solid_str(handle, |solid| Ok(flat_parts(solid)))?;
    found.ok_or_else(|| {
        KernelRefusal::input(KernelStage::Collect, what, format!("`{operand}` has a curved face; {built} is built of flat-faced solids only")).into()
    })
}

/// A solid whose faces are all flat: its corners and each face's plane (a
/// point on it and its normal, either way round). `None` if a face is curved.
pub(crate) fn flat_parts(solid: &crate::BrepSolid) -> Option<(Vec<Vec3>, Vec<(Vec3, Vec3)>)> {
    let mut planes = Vec::new();
    for face in solid.shells.iter().flat_map(|s| &s.faces) {
        match face.surface.analytic() {
            Some(AnalyticSurface::Plane { origin, u_dir, v_dir, .. }) => planes.push((*origin, u_dir.cross(*v_dir))),
            _ => planes.push(flat_net(&face.surface)?),
        }
    }
    Some((solid.vertices.iter().map(|v| v.point).collect(), planes))
}

/// A surface not recognized as a plane is one all the same when its control
/// points lie in one plane (a rational patch stays within its control net's
/// plane): a loft between parallel straight edges, say. That plane, as a
/// point and a normal; none for a curved net.
fn flat_net(surface: &crate::NurbsSurface) -> Option<(Vec3, Vec3)> {
    let points: Vec<Vec3> = surface.control_points.iter().flatten().map(|p| p.point()).collect::<Result<_, _>>().ok()?;
    let first = *points.first()?;
    let size = points.iter().fold(0.0f64, |m, p| m.max(p.sub(first).length()));
    let reach = points.iter().fold(0.0f64, |m, p| m.max(p.x.abs()).max(p.y.abs()).max(p.z.abs()));
    if !(size > 0.0) {
        return None;
    }
    // The normal: the largest cross product of two spans from the first point.
    let mut normal = Vec3::new(0.0, 0.0, 0.0);
    for a in &points {
        for b in &points {
            let n = a.sub(first).cross(b.sub(first));
            if n.length() > normal.length() {
                normal = n;
            }
        }
    }
    if !(normal.length() > 1e-12 * size * size) {
        return None;
    }
    let n = normal.scale(1.0 / normal.length());
    let flat = 1e-12 * size + 64.0 * f64::EPSILON * reach;
    points.iter().all(|p| n.dot(p.sub(first)).abs() <= flat).then_some((first, n))
}

/// `emptyOperands` is written by the import and never drawn.
pub fn hidden_params(_values: &serde_json::Value) -> Vec<&'static str> {
    vec!["emptyOperands"]
}

/// Context-bar applicability ([`crate::feature_pipeline::context_offer`]):
/// never offered (import-only).
pub fn context_applicable(_probe: &crate::feature_pipeline::SelectionProbe) -> bool {
    false
}

pub fn schema() -> serde_json::Value {
    serde_json::json!({
    "type": "HULL",
    "shortName": "HULL",
    "longName": "Hull",
    "ribbonPath": "Home/Modeling/Hull",
    "commandSize": "Compact",
    "displayBuilder": false,
    "inputParamsSchema": {
        "id": {
            "type": "string",
            "default_value": null,
            "hint": "Unique identifier for the feature"
        },
        "solids": {
            "type": "reference_selection",
            "selectionFilter": ["SOLID"],
            "multiple": true,
            "default_value": [],
            "hint": "Solids with flat faces to wrap in their convex hull"
        },
        "emptyOperands": common::empty_operands_schema()
    }
})
}

