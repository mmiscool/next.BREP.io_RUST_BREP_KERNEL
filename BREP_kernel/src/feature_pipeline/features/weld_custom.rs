//! An authored classification of one existing filler body.
use super::{common, fit};
use crate::feature_pipeline::{
    pmi::resolve::solid_bbox_center, FeatureContext, FeatureResult, SceneMap, ScenePoint,
};
use crate::Vec3;
use serde_json::{json, Value};

pub(crate) fn schema() -> Value {
    json!({
        "type": "WELD.CUSTOM", "shortName": "CUSTOM", "longName": "Custom weld filler",
        "ribbonPath": "Welding/Edge and surface/Custom weld filler", "commandSize": "Compact", "displayBuilder": true,
        "inputParamsSchema": {
            "id": {"type": "string", "default_value": null},
            "filler": {"type": "reference_selection", "selectionFilter": ["SOLID"], "multiple": false,
                "label": "Filler body", "default_value": null,
                "hint": "Pick one existing solid modeled as weld filler. The weld list measures it as custom filler, with no weld path."}
        }
    })
}

pub(crate) fn filler_name(
    scene: &SceneMap,
    value: Option<&Value>,
) -> Result<Option<(String, u32)>, String> {
    let names = common::reference_names(value);
    let name = match names.as_slice() {
        [] => return Ok(None),
        [name] => name,
        _ => return Err("Select exactly one custom filler solid".into()),
    };
    let handle = scene.resolve_solid(name)
        .filter(|_| scene.solids.contains_key(name))
        .ok_or_else(|| format!("Custom filler solid '{name}' is missing"))?;
    Ok(Some((name.clone(), handle)))
}

fn anchor(handle: u32) -> Result<Vec3, String> {
    crate::with_registered_solid_str(handle, |solid| {
        if !solid.kind.is_solid()
            || solid.shells.is_empty()
            || !crate::solid_euler(solid).is_closed_manifold()
        {
            return Err("Custom filler must be a closed solid".into());
        }
        if fit::is_weld_bead(solid) {
            return Err("Pick a custom filler solid outside the generated weld beads".into());
        }
        Ok(())
    })?;
    solid_bbox_center(handle)
}

pub(crate) fn live_anchor(scene: &SceneMap, value: Option<&Value>) -> Result<Vec3, String> {
    let (_, handle) = filler_name(scene, value)?.ok_or("Select a custom filler solid")?;
    anchor(handle)
}

pub(crate) fn execute(ctx: &FeatureContext<'_>) -> FeatureResult {
    let mut result = FeatureResult::empty(&ctx.id, &ctx.feature_type);
    let (name, handle) = match filler_name(ctx.scene, ctx.param("filler")) {
        Ok(Some(body)) => body,
        Ok(None) => return result,
        Err(reason) => return ctx.fail(reason),
    };
    let point = match anchor(handle) {
        Ok(point) => point,
        Err(reason) => return ctx.fail(reason),
    };
    result
        .points
        .push((format!("{}:Callout", ctx.id), ScenePoint::model(point)));
    result.weld_custom_filler = Some(name);
    result.weld_path_limit = Some("Custom weld filler has no verified weld path".into());
    result
}
