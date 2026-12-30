//! P.PH — Primitive Polyhedron: a closed solid from its corners and its flat
//! polygon faces.
//!
//! - `inputParams.points` — the corners, `[[x, y, z], ...]`.
//! - `inputParams.faces` — the faces, `[[i, j, k, ...], ...]`: each a loop of
//!   corner indices running counter-clockwise seen from outside, flat.
//! - `inputParams.holes` — optional, the holes in faces, `[[f, [i, j, k, ...]], ...]`:
//!   the face's index and a loop in its plane running clockwise.
//! - `transform` and `boolean` as every primitive has them.
//!
//! `points` and `faces` are written by the import that makes the feature (the
//! OpenSCAD import's `polyhedron()` and twisted extrusions); no form draws them, so the schema
//! exposes only `id`, `transform` and `boolean`, and no workbench offers the
//! feature as a command.
//!
//! The solid is [`crate::make_pierced_polyhedron_brep`]'s; its refusals (faces that do
//! not close, a face that is not flat or has no area, an index past the
//! points, closed parts other than one outer shell holding voids) are the
//! feature's. Face `i` is named
//! `${id}_F[i]`, in the order of `faces`.

use crate::feature_pipeline::features::{common, transform_bake};
use crate::feature_pipeline::{FeatureContext, FeatureResult};
use crate::{make_pierced_polyhedron_brep, Vec3};
use std::collections::HashMap;

pub fn execute(ctx: &FeatureContext) -> FeatureResult {
    match build(ctx) {
        Ok(result) => result,
        Err(error) => ctx.fail(error),
    }
}

fn build(ctx: &FeatureContext) -> Result<FeatureResult, crate::feature_pipeline::FeatureRefusal> {
    let points = read_points(ctx)?;
    let faces = read_faces(ctx)?;
    let holes = read_holes(ctx)?;
    let mut solid = make_pierced_polyhedron_brep(&points, &faces, &holes)?;
    // The builder's shells are the closed parts, numbered by their first
    // face, each holding its faces in the order given.
    // (One with holes is one part.)
    let order = if holes.is_empty() { faces_by_part(&faces) } else { (0..faces.len()).collect() };
    let built: Vec<_> = solid.shells.iter_mut().flat_map(|shell| shell.faces.iter_mut()).collect();
    if built.len() != order.len() {
        return Err(format!("polyhedron builder produced {} faces, expected {}", built.len(), order.len()).into());
    }
    for (face, index) in built.into_iter().zip(order) {
        face.name = Some(format!("{}_F[{index}]", ctx.id));
    }
    let solid = transform_bake::apply(ctx, solid)?;
    Ok(common::finalize_solid(ctx, solid, &ctx.id))
}

/// The face indices part by part (faces reaching one another across edges),
/// parts numbered by their first face, each part's faces in the order given.
fn faces_by_part(faces: &[Vec<usize>]) -> Vec<usize> {
    let mut by_edge: HashMap<(usize, usize), usize> = HashMap::new();
    for (f, face) in faces.iter().enumerate() {
        for k in 0..face.len() {
            by_edge.insert((face[k], face[(k + 1) % face.len()]), f);
        }
    }
    let mut part = vec![usize::MAX; faces.len()];
    let mut parts = 0;
    for start in 0..faces.len() {
        if part[start] != usize::MAX {
            continue;
        }
        part[start] = parts;
        let mut stack = vec![start];
        while let Some(f) = stack.pop() {
            let face = &faces[f];
            for k in 0..face.len() {
                if let Some(&other) = by_edge.get(&(face[(k + 1) % face.len()], face[k])) {
                    if part[other] == usize::MAX {
                        part[other] = parts;
                        stack.push(other);
                    }
                }
            }
        }
        parts += 1;
    }
    let mut order: Vec<usize> = (0..faces.len()).collect();
    order.sort_by_key(|&f| part[f]);
    order
}

fn read_points(ctx: &FeatureContext) -> Result<Vec<Vec3>, String> {
    let items = ctx.param("points").and_then(serde_json::Value::as_array).ok_or("param `points` must be a list of [x, y, z]")?;
    items
        .iter()
        .enumerate()
        .map(|(index, point)| {
            let xyz: Option<Vec<f64>> = point.as_array().filter(|c| c.len() == 3).map(|c| c.iter().filter_map(serde_json::Value::as_f64).collect());
            match xyz {
                Some(c) if c.len() == 3 && c.iter().all(|v| v.is_finite()) => Ok(Vec3::new(c[0], c[1], c[2])),
                _ => Err(format!("param `points`: point {index} is not three finite numbers")),
            }
        })
        .collect()
}

fn read_faces(ctx: &FeatureContext) -> Result<Vec<Vec<usize>>, String> {
    let items = ctx.param("faces").and_then(serde_json::Value::as_array).ok_or("param `faces` must be a list of index loops")?;
    items
        .iter()
        .enumerate()
        .map(|(index, face)| {
            let loop_: Option<Vec<usize>> =
                face.as_array().map(|ids| ids.iter().filter_map(|i| i.as_u64().map(|i| i as usize)).collect());
            match (loop_, face.as_array().map(Vec::len)) {
                (Some(ids), Some(n)) if ids.len() == n => Ok(ids),
                _ => Err(format!("param `faces`: face {index} is not a list of corner indices")),
            }
        })
        .collect()
}

fn read_holes(ctx: &FeatureContext) -> Result<Vec<(usize, Vec<usize>)>, String> {
    let Some(holes) = ctx.param("holes") else { return Ok(Vec::new()) };
    serde_json::from_value(holes.clone()).map_err(|_| "param `holes` must be a list of [face, corner indices]".to_string())
}

/// Context-bar applicability ([`crate::feature_pipeline::context_offer`]):
/// never offered from a selection (no reference inputs).
pub fn context_applicable(_probe: &crate::feature_pipeline::SelectionProbe) -> bool {
    false
}

pub fn schema() -> serde_json::Value {
    serde_json::json!({
    "type": "P.PH",
    "shortName": "P.PH",
    "longName": "Primitive Polyhedron",
    "ribbonPath": "Home/Primitives/Polyhedron",
    "commandSize": "Compact",
    "displayBuilder": false,
    "inputParamsSchema": {
        "id": {
            "type": "string",
            "default_value": null,
            "hint": "Unique identifier for the feature"
        },
        "transform": common::primitive_transform_schema(),
        "boolean": common::optional_boolean_schema()
    }
})
}

