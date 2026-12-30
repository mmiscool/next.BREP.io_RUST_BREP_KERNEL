//! Finite assembly machining after solve and preparation. The selected
//! occurrence bodies and weld deposits are replaced only in this scene.
use super::common;
use crate::feature_pipeline::{component, FeatureContext, FeatureResult};
use crate::Vec3;
use serde_json::{json, Value};

pub fn schema() -> Value {
    json!({
        "type":"WELDMENT.CUT","shortName":"WCUT","longName":"Weldment bore",
        "ribbonPath":"Welding/Finishing/Weldment bore","commandSize":"Compact","displayBuilder":true,
        "inputParamsSchema":{
            "id":{"type":"string","default_value":null},
            "members":{"type":"reference_selection","label":"Occurrence solids","selectionFilter":["SOLID"],"multiple":true,"default_value":null,
                "hint":"Pick every occurrence solid to cut in the solved assembly. Keep all cuts together at the end of history."},
            "deposits":{"type":"reference_selection","label":"Weld deposits","selectionFilter":["SOLID"],"multiple":true,"default_value":null,
                "hint":"Select each deposited body to cut. Internal resistance nuggets are excluded."},
            "tool":{"type":"options","label":"Cut type","options":["BORE","DATUM","PROFILE"],"default_value":"BORE"},
            "datum":{"appliesWhen":{"field":"tool","is":["DATUM"]},"type":"reference_selection","label":"Bore datum","selectionFilter":["PLANE","EDGE"],"multiple":false,"default_value":null,
                "hint":"DATUM starts at a datum plane origin along its normal or at a sketch line start along its axis."},
            "profile":{"appliesWhen":{"field":"tool","is":["PROFILE"]},"type":"reference_selection","label":"Pocket sketch","selectionFilter":["SKETCH"],"multiple":false,"default_value":null,
                "hint":"PROFILE cuts from a closed, single-loop sketch along its normal."},
            "reverse":{"type":"boolean","label":"Reverse tool","default_value":false},
            "axis":{"appliesWhen":{"field":"tool","is":["BORE"]},"type":"options","label":"Direction","options":["+Z","-Z","+Y","-Y","+X","-X"],"default_value":"+Z"},
            "x":{"appliesWhen":{"field":"tool","is":["BORE"]},"type":"number","label":"Start X","default_value":0},
            "y":{"appliesWhen":{"field":"tool","is":["BORE"]},"type":"number","label":"Start Y","default_value":0},
            "z":{"appliesWhen":{"field":"tool","is":["BORE"]},"type":"number","label":"Start Z","default_value":0},
            "diameter":{"appliesWhen":{"field":"tool","is":["BORE", "DATUM"]},"type":"number","label":"Diameter","default_value":4},
            "depth":{"type":"number","label":"Depth","default_value":10}
        }
    })
}

pub fn execute(ctx: &FeatureContext) -> FeatureResult {
    run(ctx, &[])
}

pub(crate) fn with_deposits(
    descriptor: &crate::feature_pipeline::FeatureDescriptor,
    env: &crate::Env,
    scene: &crate::feature_pipeline::SceneMap,
    prior: &[FeatureResult],
) -> FeatureResult {
    let ctx = FeatureContext {
        id: crate::feature_pipeline::extract_id(&descriptor.input_params),
        feature_type: descriptor.feature_type.clone(),
        params: &descriptor.input_params,
        persistent: &descriptor.persistent_data,
        env, scene, later_inputs: None, rim_halves: false, rejoin_references: None,
    };
    let mut result = run(&ctx, prior);
    scene.canonical_removed(&mut result);
    result
}

fn run(ctx: &FeatureContext, prior: &[FeatureResult]) -> FeatureResult {
    build(ctx, prior).unwrap_or_else(|message|ctx.fail(format!("Weldment bore: {message}")))
}

fn cutter(ctx: &FeatureContext) -> Result<crate::BrepSolid, String> {
    let number = |key: &str, default: f64| -> Result<f64, String> {
        let v = common::optional_number(ctx,key)?.unwrap_or(default);
        if !v.is_finite() { return Err(format!("invalid {key}")); }
        Ok(v)
    };
    let depth = number("depth",10.)?;
    if depth <= 0. { return Err("diameter and depth must be positive".into()); }
    let sign = match ctx.param("reverse") {
        None | Some(Value::Bool(false)) => 1.,
        Some(Value::Bool(true)) => -1.,
        _ => return Err("invalid reverse setting".into()),
    };
    let single = |key: &str| {
        let names = common::unique_reference_names(ctx.param(key));
        if names.len() != 1 { return Err(format!("select one {key}")); }
        Ok(names[0].clone())
    };
    let (origin, axis) = match ctx.param("tool").map_or(Some("BORE"), Value::as_str) {
        Some("PROFILE") => {
            let name = common::normalize_profile_alias(single("profile")?);
            let profile = ctx.scene.resolve_profile(&name).ok_or_else(||format!("missing sketch {name}"))?;
            let [region] = profile.regions.as_slice() else { return Err("select one closed region".into()) };
            let [boundary] = region.as_slice() else { return Err("select one loop without holes".into()) };
            let tool = crate::extrude_profile_brep_per_curve(&boundary.curves, profile.z_axis.scale(sign), depth)
                .map_err(|e|format!("cannot extrude {name}: {e}"))?;
            if tool.shells.len()!=1 || !tool.validate().is_empty() {
                return Err(format!("invalid cutting profile {name}"));
            }
            return Ok(tool);
        }
        Some("DATUM") => {
            let name = single("datum")?;
            if let Some(axis) = ctx.scene.resolve_axis(&name) {
                (axis.point, axis.direction.normalized()?)
            } else {
                let frame = ctx.scene.resolve_frame(&name).ok_or_else(||format!("missing axis or plane {name}"))?;
                (frame.origin, frame.z_axis.normalized()?)
            }
        }
        Some("BORE") => {
            let origin = Vec3::new(number("x",0.)?,number("y",0.)?,number("z",0.)?);
            let axis = match ctx.param("axis").map_or(Some("+Z"),Value::as_str) {
                Some("+Z") => Vec3::new(0.,0.,1.),
                Some("-Z") => Vec3::new(0.,0.,-1.),
                Some("+Y") => Vec3::new(0.,1.,0.),
                Some("-Y") => Vec3::new(0.,-1.,0.),
                Some("+X") => Vec3::new(1.,0.,0.),
                Some("-X") => Vec3::new(-1.,0.,0.),
                _ => return Err("choose an assembly axis".into()),
            };
            (origin, axis)
        }
        _ => return Err("unknown cut type".into()),
    };
    let diameter = number("diameter",4.)?;
    if diameter<=0. { return Err("diameter and depth must be positive".into()); }
    Ok(crate::make_cylinder_brep(origin,axis.scale(sign),diameter*0.5,depth)?)
}

fn build(ctx: &FeatureContext, prior: &[FeatureResult]) -> Result<FeatureResult, String> {
    let tool = cutter(ctx)?;
    let mut members = common::unique_reference_names(ctx.param("members"));
    let occurrences = members.len();
    let deposits = common::unique_reference_names(ctx.param("deposits"));
    for name in &deposits {
        let owned = prior.iter().rev().find(|row| row.added.iter().any(|a| &a.name == name)
            && row.feature_type != "WELDMENT.CUT").is_some_and(|row|
            super::weld::is_weld_type(&row.feature_type) && row.error.is_none()
            && !matches!(row.feature_type.as_str(),"WELD.SPOT" | "WELD.RSEAM")
            && !row.removed.contains(name)
            && (name == &row.id || name.strip_prefix(&row.id).is_some_and(|s|s.starts_with(":Bead"))));
        if !owned || ctx.scene.owning_component(name).is_some() || members.contains(name) {
            return Err(format!("select a deposited weld body instead of {name}"));
        }
    }
    members.extend(deposits);
    if members.is_empty() { return Err("pick occurrence solids".into()); }
    let mut removal = Vec::new();
    let mut cuts = Vec::new();
    for (i,name) in members.iter().enumerate() {
        if i < occurrences && !ctx.scene.owning_component(name).is_some_and(|owner| owner.solids.contains(name)) {
            return Err(format!("pick an occurrence solid instead of {name}"));
        }
        let handle = ctx.scene.solids.get(name).ok_or_else(||format!("missing occurrence solid {name}"))?;
        let body = crate::registered_solid_clone(*handle)?;
        let volume = brep_topology::solid_mass_properties(&body)?.volume.abs();
        let mut tool = tool.clone();
        for (j,face) in tool.shells.iter_mut().flat_map(|s| &mut s.faces).enumerate() {
            face.name = Some(format!("{}:Bore{}_{}",ctx.id,i+1,j+1));
        }
        let overlap = common::intersect_solid(body.clone(),tool.clone())
            .map_err(|e|format!("cannot confirm the cutter enters {name}: {e}"))?;
        let removed = brep_topology::solid_mass_properties(&overlap)?.volume.abs();
        let cut = common::subtract_solid(body,tool).map_err(|e|format!("cannot bore {name}: {e}"))?;
        let remaining = brep_topology::solid_mass_properties(&cut)?.volume.abs();
        if cut.shells.len()!=1 || !cut.validate().is_empty() || !(remaining>0. && remaining<volume && volume.is_finite())
            || !(removed>0. && removed.is_finite()) || (volume-remaining-removed).abs()>1e-7*removed {
            return Err(format!("the cutter must remove material and leave one valid solid in {name}"));
        }
        removal.push(format!("{name} removed {:.6} mm³, remaining {:.6} mm³", volume-remaining, remaining));
        cuts.push(cut);
    }
    // Register only once all the cuts have succeeded.
    let mut result = FeatureResult::empty(&ctx.id,&ctx.feature_type);
    result.notes = removal;
    for (name,cut) in members.into_iter().zip(cuts) {
        result.added.push(component::register_context_member(cut,&name));
        result.removed.push(name);
    }
    Ok(result)
}
