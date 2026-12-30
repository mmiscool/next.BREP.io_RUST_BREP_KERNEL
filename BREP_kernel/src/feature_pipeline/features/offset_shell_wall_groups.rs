//! The Offset Shell feature's walls with their own thickness.
//!
//! `distance` is the thickness of every wall. `wallGroups` says how many groups of walls differ,
//! and each group is a faces field (`wallFaces1`..) and a thickness (`wallThickness1`..). A group's
//! thickness is a plain size: its walls go to the side `distance` says. A document saved before
//! the choice existed has no groups.

use crate::feature_pipeline::features::common;
use crate::feature_pipeline::{FeatureContext, FeatureRefusal, FeatureResult};

const NONE: &str = "None";
/// The form's section for these fields: a group's walls beside their thickness. Fields of a section
/// are not filled from the selection, which is the openings.
const SECTION: &str = "Wall thickness";
const COUNTS: [&str; 5] = [NONE, "1 group", "2 groups", "3 groups", "4 groups"];

fn refuse(slug: &'static str, message: String) -> FeatureRefusal {
    crate::KernelRefusal::input(crate::KernelStage::Collect, slug, format!("offset_shell: {message}")).into()
}

/// How many groups of walls the choice `wallGroups` asks for.
fn group_count(choice: Option<&serde_json::Value>) -> Result<usize, FeatureRefusal> {
    match choice.and_then(serde_json::Value::as_str).map(str::trim) {
        None | Some("") => Ok(0),
        Some(text) => COUNTS
            .iter()
            .position(|name| name.eq_ignore_ascii_case(text))
            .ok_or_else(|| refuse("offset_shell_wall_groups", format!("wallGroups is `{text}`; it is one of {}", COUNTS.join(", ")))),
    }
}

/// The names of the walls of an Offset Shell that do not have the thickness `distance`.
pub fn shell_walls_with_own_thickness(params: &serde_json::Value) -> Vec<String> {
    let count = group_count(params.get("wallGroups")).unwrap_or(0);
    (1..=count).flat_map(|group| common::unique_reference_names(params.get(format!("wallFaces{group}")))).collect()
}

/// The walls of `solid` that have their own thickness, signed as `distance` is. A name that
/// resolves to nothing is left in `result.unresolved` for the caller to repair.
pub(super) fn chosen(ctx: &FeatureContext, solid: u32, openings: &[u64], distance: f64, result: &mut FeatureResult) -> Result<Vec<(u64, f64)>, FeatureRefusal> {
    let mut walls: Vec<(u64, f64)> = Vec::new();
    let count = group_count(ctx.param("wallGroups"))?;
    for group in 1..=count {
        let thickness = ctx.number(&format!("wallThickness{group}")).unwrap_or(f64::NAN);
        if !(thickness.is_finite() && thickness > 0.0) {
            return Err(refuse("offset_shell_wall_thickness", format!("the thickness of wall group {group} must be greater than 0; its walls go to the side the distance says")));
        }
        let names = common::unique_reference_names(ctx.param(&format!("wallFaces{group}")));
        if names.is_empty() {
            return Err(refuse("offset_shell_wall_group_empty", format!("choose the walls of group {group}, or use fewer groups")));
        }
        for name in names {
            let faces = ctx.scene.resolve_face_group(&name);
            if faces.is_empty() {
                result.unresolved.push(name);
                continue;
            }
            for face in faces {
                if face.handle != solid {
                    return Err(refuse("offset_shell_wall_off_solid", format!("the wall `{name}` is not on the solid being shelled")));
                }
                if openings.contains(&face.face_id) {
                    return Err(refuse("offset_shell_wall_is_opening", format!("`{name}` is an opening, so it cannot also be a wall of group {group}")));
                }
                let wall = (face.face_id, thickness.copysign(distance));
                match walls.iter().find(|(id, _)| *id == wall.0) {
                    Some(known) if known.1 != wall.1 => {
                        return Err(refuse("offset_shell_wall_twice", format!("the wall `{name}` is in two groups with different thicknesses")));
                    }
                    Some(_) => {}
                    None => walls.push(wall),
                }
            }
        }
    }
    Ok(walls)
}

/// Adds the groups' fields to the feature's parameters.
pub(super) fn add_to_schema(params: &mut serde_json::Value) {
    params["wallGroups"] = serde_json::json!({
        "type": "options",
        "options": COUNTS,
        "default_value": NONE,
        "group": SECTION,
        "label": "Walls with their own thickness",
        "hint": "How many groups of walls are thicker or thinner than the distance. Each group has its faces and one thickness; every other wall keeps the distance."
    });
    for group in 1..COUNTS.len() {
        let applies = serde_json::json!({ "field": "wallGroups", "is": COUNTS[group..] });
        params[format!("wallFaces{group}")] = serde_json::json!({
            "type": "reference_selection",
            "selectionFilter": ["FACE"],
            "timestampDependency": "parentSolid",
            "multiple": true,
            "default_value": [],
            "label": format!("Walls of group {group}"),
            "hint": "The outer faces of these walls. Walls that join smoothly need one thickness, so choose them together.",
            "group": SECTION,
            "appliesWhen": applies
        });
        params[format!("wallThickness{group}")] = serde_json::json!({
            "type": "number",
            "default_value": 2,
            "label": format!("Thickness of group {group}"),
            "hint": "How thick these walls are, greater than 0. They go to the side the distance says: inside the solid when it is positive, outside when it is negative.",
            "group": SECTION,
            "appliesWhen": applies
        });
    }
}

