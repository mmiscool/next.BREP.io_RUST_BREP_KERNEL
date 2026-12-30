//! Members carried along a centreline with circular bends.
use super::frame_sides::Sides;
use super::{common, weld};
use crate::feature_pipeline::{FeatureContext, FeatureResult};
use crate::feature_pipeline::Frame;
use crate::{make_arc, NurbsCurve, Vec3};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::f64::consts::{FRAC_PI_2, PI};

#[path = "member_bend_chain.rs"]
mod chain;

#[path = "member_bend_company.rs"]
mod company;

/// Model dimensions for one bend, in the direction of its source arc.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct MemberBend {
    pub id: String,
    pub path: String,
    #[serde(flatten)]
    pub profile: MemberBendProfile,
    pub radius_mm: f64,
    pub angle_deg: f64,
    pub centerline_length_mm: f64,
    pub volume_mm3: f64,
    pub start_mm: [f64; 3],
    pub end_mm: [f64; 3],
    pub center_mm: [f64; 3],
    pub axis: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stations: Option<MemberBendStations>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub end_trim: Option<MemberBendEndTrim>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock_plan: Option<MemberBendStockPlan>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub company_frame: Option<CompanyBendFrame>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct MemberBendStations {
    pub bend_number: usize,
    pub start_mm: f64,
    pub end_mm: f64,
    pub total_length_mm: f64,
}

/// Finished member length and inward trim offsets along the directed centreline.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct MemberBendEndTrim {
    pub finished_length_mm: f64,
    pub start_offset_mm: f64,
    pub end_offset_mm: f64,
}

/// Shop allowance and planned blank length for the whole member.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct MemberBendStockPlan {
    pub allowance_mm: f64,
    pub planned_blank_length_mm: f64,
    pub finished_length_mm: f64,
}

/// Outside profile dimensions, with roll in the directed bend frame.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(untagged, rename_all_fields = "camelCase")]
pub enum MemberBendSection {
    Round { diameter_mm: f64 },
    Rectangular { width_mm: f64, height_mm: f64, roll_deg: f64 },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(untagged, rename_all_fields = "camelCase")]
pub enum MemberBendProfile {
    Hollow {
        #[serde(flatten)]
        section: MemberBendSection,
        wall_mm: f64,
    },
    Company {
        company_section: CompanyBendSection,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct CompanyBendSection {
    pub code: String,
    pub revision: String,
    pub insertion: String,
    pub roll_deg: f64,
}

/// How the authored section orientation is carried along a spatial Company path.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum CompanyFrameRule {
    RotationMinimizing,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct CompanyBendFrame {
    pub rule: CompanyFrameRule,
    /// Smaller angle between the previous and current bend planes. The first bend has zero.
    pub plane_change_deg: f64,
    /// Local section axes in model coordinates at bend entry, including the authored roll.
    pub entry_u: [f64; 3],
    pub entry_v: [f64; 3],
}

pub fn schema() -> Value {
    json!({
        "type": "FRAME.BEND", "shortName": "FBEND", "longName": "Bent member",
        "ribbonPath": "Welding/Frames/Bent member", "commandSize": "Compact", "displayBuilder": true,
        "inputParamsSchema": {
            "id": {"type":"string", "default_value":null},
            "path": {
                "type":"reference_selection", "label":"Centreline",
                "selectionFilter":["EDGE","SKETCH"], "multiple":true, "acceptSingle":true, "default_value":null,
                "hint":"Pick an open circular arc up to 180 degrees or a tangent-connected chain of lines and arcs. Bends can lie in different planes."
            },
            "section":{"type":"options", "label":"Section", "options":["ROUND","RECTANGULAR","COMPANY"], "default_value":"ROUND"},
            "diameter":{"type":"number", "label":"Outside diameter", "default_value":20,
                "appliesWhen":{"field":"section","is":["ROUND"]}},
            "width":{"type":"number", "label":"Outside width", "default_value":20,
                "appliesWhen":{"field":"section","is":["RECTANGULAR"]}},
            "height":{"type":"number", "label":"Outside height", "default_value":12,
                "appliesWhen":{"field":"section","is":["RECTANGULAR"]}},
            "sectionData":{"type":"string", "label":"Section JSON", "default_value":"",
                "hint":"Paste a version 1 company section with a polygon, round, or box profile.",
                "appliesWhen":{"field":"section","is":["COMPANY"]}},
            "insertion":{"type":"string", "label":"Insertion datum", "default_value":"Center",
                "hint":"Use Center, Centroid, or a datum named in the company section.",
                "appliesWhen":{"field":"section","is":["COMPANY"]}},
            "orientationRef":{
                "type":"reference_selection", "label":"Orientation datum",
                "selectionFilter":["PLANE","EDGE"], "multiple":false, "default_value":null,
                "hint":"Optional. Pick a datum plane or straight edge. Its direction sets the section height at zero roll.",
                "appliesWhen":{"field":"section","is":["RECTANGULAR"]}
            },
            "roll":{"type":"number", "label":"Section roll", "default_value":0,
                "hint":"Initial roll in degrees about the travel tangent. With no orientation datum, zero sets the width in the plane of the first bend.",
                "appliesWhen":{"field":"section","is":["RECTANGULAR","COMPANY"]}},
            "wall":{"type":"number", "label":"Wall thickness", "default_value":2,
                "appliesWhen":{"field":"section","is":["ROUND","RECTANGULAR"]}},
            "startTrimPlane":{
                "type":"reference_selection", "label":"Start trim plane",
                "selectionFilter":["PLANE"], "multiple":false, "default_value":null,
                "hint":"Optional. The whole cut must lie inside the first straight span of the centreline."
            },
            "endTrimPlane":{
                "type":"reference_selection", "label":"End trim plane",
                "selectionFilter":["PLANE"], "multiple":false, "default_value":null,
                "hint":"Optional. The whole cut must lie inside the last straight span of the centreline."
            },
            "stockAllowance":{
                "type":"number", "label":"Shop allowance (mm)", "default_value":"",
                "hint":"Optional extra length for the blank, added to the authored centreline. Enter a nonnegative length or leave blank."
            }
        }
    })
}

pub fn execute(ctx: &FeatureContext) -> FeatureResult {
    build(ctx).unwrap_or_else(|error| ctx.fail(format!("bent member: {error}")))
}

fn build(ctx: &FeatureContext) -> Result<FeatureResult, String> {
    if !ctx.scene.components.is_empty() {
        return Err("open the part to create a bent member".into());
    }
    let names = common::reference_names(ctx.param("path"));
    for name in &names {
        if let (Some(published), Some(geometry)) = (
            ctx.scene.resolve_path_segment_names(name),
            ctx.scene.resolve_sketch_geometry_paths(name),
        ) {
            // A 3D sketch can publish its longest chain alongside other model
            // segments. A whole-sketch pick must account for those segments.
            if geometry.iter().any(|(key, _)| {
                !published.iter().flatten().any(|segment| segment.as_str() == *key)
            }) {
                return Err(format!("{name} contains other segments; pick the edges of one connected centreline"));
            }
        }
    }
    let section_name = ctx.param("section").map_or(Some("ROUND"), Value::as_str);
    if section_name == Some("COMPANY") {
        let name = if names.is_empty() { "(no selection)".into() } else { names.join(", ") };
        let path = common::resolve_path_chain(ctx, &names)
            .map_err(|error| format!("company centreline '{name}': {error}"))?;
        return company::build(ctx, &name, path);
    }
    let path = common::resolve_path_chain(ctx, &names)?;
    let wall = common::optional_number(ctx, "wall")?.unwrap_or(2.0);
    let end_planes = [trim_plane(ctx, "startTrimPlane", "start")?, trim_plane(ctx, "endTrimPlane", "end")?];
    let allowance = shop_allowance(ctx)?;
    let (section, orientation) = match section_name {
        Some("ROUND") => {
            let diameter_mm = common::optional_number(ctx, "diameter")?.unwrap_or(20.0);
            if !diameter_mm.is_finite() || !wall.is_finite() || !(wall > 0.0 && wall < diameter_mm * 0.5) {
                return Err("wall thickness must be positive and less than half the outside diameter".into());
            }
            if end_planes.iter().all(Option::is_none) {
                if let [segment] = path.as_slice() {
                    return single_arc(ctx, &names[0], &segment.curve, diameter_mm, wall, allowance);
                }
            }
            (MemberBendSection::Round { diameter_mm }, None)
        }
        Some("RECTANGULAR") => {
            let width_mm = common::optional_number(ctx, "width")?.unwrap_or(20.0);
            let height_mm = common::optional_number(ctx, "height")?.unwrap_or(12.0);
            let roll_deg = common::optional_number(ctx, "roll")?.unwrap_or(0.0);
            if !width_mm.is_finite() || !height_mm.is_finite() || !roll_deg.is_finite()
                || !wall.is_finite() || !(wall > 0.0 && wall < width_mm.min(height_mm) * 0.5)
            {
                return Err("set finite dimensions and roll, with a wall thinner than half the smaller side".into());
            }
            (MemberBendSection::Rectangular { width_mm, height_mm, roll_deg }, orientation_direction(ctx)?)
        }
        Some(name) => return Err(format!("section '{name}' is unsupported; choose ROUND, RECTANGULAR or COMPANY")),
        None => return Err("choose a round, rectangular or company section".into()),
    };
    chain::build(ctx, path, section, wall, orientation, end_planes, allowance)
}

fn shop_allowance(ctx: &FeatureContext) -> Result<Option<f64>, String> {
    match ctx.param("stockAllowance") {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(text)) if text.trim().is_empty() => Ok(None),
        Some(_) => {
            let allowance = ctx.number("stockAllowance")?;
            if !allowance.is_finite() || allowance < 0.0 {
                return Err("shop allowance must be a finite nonnegative length".into());
            }
            Ok(Some(allowance))
        }
    }
}

fn stock_plan(allowance: Option<f64>, authored_length: f64, finished_length_mm: f64) -> Result<Option<MemberBendStockPlan>, String> {
    allowance.map(|allowance_mm| {
        let planned_blank_length_mm = authored_length + allowance_mm;
        if !planned_blank_length_mm.is_finite() {
            return Err("planned blank length must be finite".into());
        }
        Ok(MemberBendStockPlan { allowance_mm, planned_blank_length_mm, finished_length_mm })
    }).transpose()
}

struct NamedTrimPlane {
    name: String,
    frame: Frame,
}

fn named_trim_plane(ctx: &FeatureContext, key: &str, end: &str) -> Result<Option<NamedTrimPlane>, String> {
    common::first_reference_name(ctx.param(key)).map(|name| {
        let frame = ctx.scene.resolve_frame(&name)
            .ok_or_else(|| format!("{end} trim reference '{name}' must resolve to a plane"))?;
        Ok(NamedTrimPlane { name, frame })
    }).transpose()
}

fn trim_plane(ctx: &FeatureContext, key: &str, end: &str) -> Result<Option<Frame>, String> {
    Ok(named_trim_plane(ctx, key, end)?.map(|plane| plane.frame))
}

fn orientation_direction(ctx: &FeatureContext) -> Result<Option<Vec3>, String> {
    let Some(name) = common::first_reference_name(ctx.param("orientationRef")) else {
        return Ok(None);
    };
    if let Some(axis) = ctx.scene.resolve_axis(&name) {
        return Ok(Some(axis.direction));
    }
    if let Some(frame) = ctx.scene.resolve_frame(&name) {
        return Ok(Some(frame.z_axis));
    }
    let curve = ctx.scene.resolve_edge(&name).map(common::edge_curve).transpose()?
        .or_else(|| match ctx.scene.resolve_path(&name).map(Vec::as_slice) {
            Some([curve]) => Some(curve.clone()),
            _ => None,
        });
    let curve = curve.filter(|c| c.degree == 1 && c.control_points.len() == 2)
        .ok_or_else(|| format!("orientation reference '{name}' must resolve to a datum plane or straight axis"))?;
    let [start, end] = curve.domain()?;
    Ok(Some(curve.evaluate(end)?.sub(curve.evaluate(start)?).normalized()?))
}

fn single_arc(
    ctx: &FeatureContext,
    path: &str,
    curve: &NurbsCurve,
    diameter: f64,
    wall: f64,
    allowance: Option<f64>,
) -> Result<FeatureResult, String> {
    let arc = crate::step::recognize_circular_arc(curve)
        .ok_or("the centreline must be an exact circular arc")?;
    if !(arc.sweep > 0.0 && arc.sweep <= PI + 1e-12) {
        return Err("use an open arc through at most 180 degrees".into());
    }
    let outer_radius = diameter * 0.5;
    if arc.radius <= outer_radius {
        return Err("centreline radius must exceed the outside radius".into());
    }

    let [t0, t1] = curve.domain()?;
    let start = curve.evaluate(t0)?;
    let end = curve.evaluate(t1)?;
    // A single circle keeps the section square to the arc everywhere. The
    // section axes are the start radial and the fixed bend-plane normal.
    let circle = |radius| section_circle(start, arc.x_axis, arc.axis, radius);
    let mut body = crate::revolve_profile_with_holes(&circle(outer_radius)?,
        &[circle(outer_radius - wall)?], arc.center, arc.axis, arc.sweep)
        .map_err(|error| error.to_string())?;
    let length = arc.radius * arc.sweep;
    let stock_plan = stock_plan(allowance, length, length)?;
    let expected = PI * wall * (diameter - wall) * length;
    let bends = name_bend(&mut body, &ctx.id, &Sides::round(true), path);
    let mut result = finish_body(ctx, body, expected, bends)?;
    result.member_bend = Some(MemberBend {
        id: ctx.id.clone(), path: path.into(),
        profile: MemberBendProfile::Hollow {
            section: MemberBendSection::Round { diameter_mm: diameter }, wall_mm: wall,
        },
        radius_mm: arc.radius, angle_deg: arc.sweep.to_degrees(), centerline_length_mm: length,
        volume_mm3: expected, start_mm: xyz(start), end_mm: xyz(end),
        center_mm: xyz(arc.center), axis: xyz(arc.axis), stations: None, end_trim: None, stock_plan,
        company_frame: None,
    });
    Ok(result)
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn section_circle(start: Vec3, across: Vec3, normal: Vec3, radius: f64) -> Result<Vec<NurbsCurve>, String> {
    (0..4).map(|i| make_arc(start, across, normal, radius,
        f64::from(i) * FRAC_PI_2, f64::from(i + 1) * FRAC_PI_2)).collect()
}

/// The names of the faces each bend sweeps, by its path edge.
type BendFaces = std::collections::BTreeMap<String, Vec<String>>;

/// Name a body that is one bend along `path`; every face of it is the bend's.
fn name_bend(body: &mut crate::BrepSolid, id: &str, sides: &Sides, path: &str) -> BendFaces {
    sides.name(body, id, Some(path), id);
    let names = body.shells.iter().flat_map(|shell| &shell.faces).filter_map(|face| face.name.clone());
    BendFaces::from([(path.to_owned(), names.collect())])
}

fn finish_body(
    ctx: &FeatureContext,
    body: crate::BrepSolid,
    expected: f64,
    bends: BendFaces,
) -> Result<FeatureResult, String> {
    finish_body_checked(ctx, body, expected,
        "the pipe must form one valid shell with the expected annular volume", bends)
}

fn finish_body_checked(
    ctx: &FeatureContext, mut body: crate::BrepSolid, expected: f64, invalid_message: &str,
    bends: BendFaces,
) -> Result<FeatureResult, String> {
    let measured = brep_topology::solid_mass_properties(&body)?.volume.abs();
    if body.shells.len() != 1 || !body.validate().is_empty() || !measured.is_finite()
        || !expected.is_finite() || expected <= 0.0 || (measured - expected).abs() > 1e-7 * expected
    {
        return Err(invalid_message.into());
    }
    weld::member_clear(ctx.scene, &body, &ctx.id)?;
    let mut result = FeatureResult::empty(&ctx.id, &ctx.feature_type);
    // A side whose surface comes in several faces is numbered here rather than
    // on registering, so that the bend's list holds the names the body keeps.
    let before: Vec<Option<String>> = body.shells[0].faces.iter().map(|face| face.name.clone()).collect();
    common::ensure_unique_face_names(&mut body);
    for (path, names) in bends {
        let faces = body.shells[0].faces.iter().zip(&before)
            .filter(|(_, before)| before.as_ref().is_some_and(|before| names.contains(before)))
            .filter_map(|(face, _)| face.name.clone());
        result.member_bend_faces.entry(path).or_default().extend(faces);
    }
    result.added.push(common::register_added(body, &ctx.id));
    Ok(result)
}

