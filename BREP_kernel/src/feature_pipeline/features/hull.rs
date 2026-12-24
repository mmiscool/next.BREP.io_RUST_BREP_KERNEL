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
//! ([`crate::convex_hull_brep`]). An operand with a curved face is refused by
//! name (`hull_curved_operand`), as are corners that span no volume. Face `i`
//! is named `${id}_F[i]`.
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
        return Ok(result);
    }
    let mut points = Vec::new();
    for (operand, handle) in &resolved {
        points.extend(flat_corners(*handle, operand)?);
    }
    result.removed = resolved.into_iter().map(|(operand, _)| operand).collect();
    if result.removed.is_empty() {
        return Ok(result);
    }
    let mut solid = crate::convex_hull_brep(&points)?;
    for (i, face) in solid.shells.iter_mut().flat_map(|s| s.faces.iter_mut()).enumerate() {
        face.name = Some(format!("{}_F[{i}]", ctx.id));
    }
    result.added.push(common::register_added(solid, &name));
    Ok(result)
}

/// The corners of an operand whose faces are all flat (its edges then all
/// straight); an operand with a curved face is refused by name.
fn flat_corners(handle: u32, operand: &str) -> Result<Vec<Vec3>, FeatureRefusal> {
    flat_solid(handle, operand, "hull_curved_operand", "a hull").map(|(corners, _)| corners)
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
    let found = crate::with_registered_solid_str(handle, |solid| {
        let mut planes = Vec::new();
        for face in solid.shells.iter().flat_map(|s| &s.faces) {
            match face.surface.analytic() {
                Some(AnalyticSurface::Plane { origin, u_dir, v_dir, .. }) => planes.push((*origin, u_dir.cross(*v_dir))),
                _ => match flat_net(&face.surface) {
                    Some(plane) => planes.push(plane),
                    None => return Ok(None),
                },
            }
        }
        Ok(Some((solid.vertices.iter().map(|v| v.point).collect::<Vec<Vec3>>(), planes)))
    })?;
    found.ok_or_else(|| {
        KernelRefusal::input(KernelStage::Collect, what, format!("`{operand}` has a curved face; {built} is built of flat-faced solids only")).into()
    })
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

