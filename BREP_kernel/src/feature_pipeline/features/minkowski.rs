//! MINKOWSKI — Minkowski sum: every point of one solid added to every point
//! of the others, so a box summed with a small cube grows by that cube on
//! every side.
//!
//! - `inputParams.solids` — the operands (solid names). They are consumed:
//!   the sum takes the first operand's name, as a Boolean's result does.
//! - `inputParams.emptyOperands` — `"empty-set"` reads an operand an earlier
//!   feature left empty as nothing, left out of the sum (the OpenSCAD import
//!   writes it); with every operand empty the sum is empty too.
//!
//! Exact for convex operands with flat faces: the sum of convex polyhedra is
//! the convex hull of their corners' sums ([`crate::convex_hull_brep`]).
//! Balls among them are exact too: the flat operands' sum, moved by the balls'
//! centres, grown by the sum of their radii ([`crate::grown_convex_brep`]), so
//! a box summed with a ball has round edges and corners. One flat operand
//! that is not convex is exact too: it is cut into convex pieces by the
//! planes of its faces ([`super::minkowski_pieces`]), each piece is summed
//! with the rest (balls too), and the sums are joined (the sum of a union is the union of
//! the sums). Any other operand with a curved face is refused by name
//! (`minkowski_curved_operand`), and so are two that are not convex, or one
//! whose pieces do not sum and join (`minkowski_nonconvex_operand`). With one
//! operand left the sum is that operand, unchanged. Face `i` of a sum is named
//! `${id}_F[i]`.
//!
//! The OpenSCAD import writes this feature for `minkowski()`; no workbench
//! offers it until it takes curved and non-convex operands.

use crate::feature_pipeline::features::{common, hull, minkowski_pieces};
use crate::feature_pipeline::{FeatureContext, FeatureRefusal, FeatureResult};
use crate::{KernelRefusal, KernelStage, Vec3};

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
    result.removed = resolved.iter().map(|(operand, _)| operand.clone()).collect();
    let solid = match resolved.as_slice() {
        [] => return Ok(result),
        // One operand: the sum is that operand.
        [(_, handle)] => crate::with_registered_solid_str(*handle, |solid| Ok(solid.clone()))?,
        _ => {
            let mut solid = match grown(&resolved).or_else(|| minkowski_pieces::pieces_sum(&resolved)) {
                Some(solid) => solid,
                None => {
                    let mut sum: Vec<Vec3> = vec![Vec3::new(0.0, 0.0, 0.0)];
                    // The balls last: where nothing was built, the operand
                    // that is not convex is named, not the ball beside it.
                    let (balls, others): (Vec<_>, Vec<_>) = resolved.iter().partition(|(_, handle)| hull::ball(*handle).is_some());
                    for (operand, handle) in others.into_iter().chain(balls) {
                        sum = summed(&sum, &convex_corners(*handle, operand)?);
                    }
                    crate::convex_hull_brep(&sum)?
                }
            };
            for (i, face) in solid.shells.iter_mut().flat_map(|s| s.faces.iter_mut()).enumerate() {
                face.name = Some(format!("{}_F[{i}]", ctx.id));
            }
            solid
        }
    };
    result.added.push(common::register_added(solid, &name));
    Ok(result)
}

/// The sum where at least one operand is a ball and every other is convex
/// with flat faces: the flat ones' sum, moved by the balls' centres, grown by
/// the sum of their radii. `None` on any doubt, for the code that refuses
/// curved operands by name.
fn grown(resolved: &[(String, u32)]) -> Option<crate::BrepSolid> {
    let mut sum: Vec<Vec3> = vec![Vec3::new(0.0, 0.0, 0.0)];
    let (mut shift, mut radius) = (Vec3::new(0.0, 0.0, 0.0), 0.0);
    for (operand, handle) in resolved {
        if let Some((centre, r)) = hull::ball(*handle) {
            shift = shift.add(centre);
            radius += r;
            continue;
        }
        sum = summed(&sum, &convex_corners(*handle, operand).ok()?);
    }
    if radius == 0.0 {
        return None;
    }
    let moved: Vec<Vec3> = sum.iter().map(|p| p.add(shift)).collect();
    crate::grown_convex_brep(&moved, radius).ok()
}

/// Every sum of a corner of `a` and a corner of `b`; only the extreme ones
/// (those of the sums' hull) where the hull is found.
pub(crate) fn summed(a: &[Vec3], b: &[Vec3]) -> Vec<Vec3> {
    let sums: Vec<Vec3> = a.iter().flat_map(|p| b.iter().map(move |q| p.add(*q))).collect();
    crate::convex_hull_corners(&sums).unwrap_or(sums)
}

/// The corners of a convex operand with flat faces: every corner on one side
/// of every face's plane. A curved or non-convex operand is refused by name.
pub(crate) fn convex_corners(handle: u32, operand: &str) -> Result<Vec<Vec3>, FeatureRefusal> {
    let (corners, planes) = hull::flat_solid(handle, operand, "minkowski_curved_operand", "a Minkowski sum (other than with balls)")?;
    if separating(&corners, &planes).is_some() {
        return Err(KernelRefusal::input(
            KernelStage::Collect,
            "minkowski_nonconvex_operand",
            format!("`{operand}` is not convex; a Minkowski sum is built of convex solids and balls, and of one flat solid that is not convex where its convex pieces (at most {}) sum and join", minkowski_pieces::MOST_PIECES),
        )
        .into());
    }
    Ok(corners)
}

/// A face plane with corners clearly on both sides (the solid is then not
/// convex), as a point and a normal; `None` for a convex solid.
pub(crate) fn separating(corners: &[Vec3], planes: &[(Vec3, Vec3)]) -> Option<(Vec3, Vec3)> {
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for p in corners {
        for (k, v) in [p.x, p.y, p.z].into_iter().enumerate() {
            lo[k] = lo[k].min(v);
            hi[k] = hi[k].max(v);
        }
    }
    let size = ((hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)).sqrt();
    let largest = lo.iter().chain(&hi).fold(0.0f64, |m, v| m.max(v.abs()));
    let eps = (1e-9 * size).max(64.0 * f64::EPSILON * largest);
    planes.iter().find_map(|(origin, normal)| {
        let n = normal.scale(1.0 / normal.length().max(f64::MIN_POSITIVE));
        let (below, above) = corners.iter().map(|p| n.dot(p.sub(*origin))).fold((0.0f64, 0.0f64), |(b, a), h| (b.min(h), a.max(h)));
        (below < -eps && above > eps).then_some((*origin, n))
    })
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
    "type": "MINKOWSKI",
    "shortName": "MINKOWSKI",
    "longName": "Minkowski Sum",
    "ribbonPath": "Home/Modeling/Minkowski Sum",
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
            "hint": "Convex solids with flat faces to sum"
        },
        "emptyOperands": common::empty_operands_schema()
    }
})
}

