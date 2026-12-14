//! Non-body link caches hold value geometry only. All names published by
//! the restored feature belong to the receiver, including profile edges.
use super::{library, text, Pose, SceneMap, Value};
use super::super::{features::common, Axis, FeatureResult, Frame, ScenePoint, SketchProfile};
use crate::{NurbsCurve, Vec3};
use brep_topology::transform_topology::transform_curve;
use serde::{Deserialize, Serialize};

#[derive(Default, Serialize, Deserialize)]
struct References {
    profiles: Vec<(String, SketchProfile)>,
    frames: Vec<(String, Frame)>,
    axes: Vec<(String, Axis)>,
    points: Vec<(String, ScenePoint)>,
    paths: Vec<(String, Vec<NurbsCurve>)>,
    segments: Vec<(String, Vec<Option<String>>)>,
}

pub(super) fn restore(result: &mut FeatureResult, snapshot: &str) -> Result<(), String> {
    let data: References = serde_json::from_str(snapshot).map_err(|e| format!("Invalid LINK cache: {e}"))?;
    result.profiles = data.profiles;
    result.frames = data.frames;
    result.axes = data.axes;
    result.points = data.points;
    result.paths = data.paths;
    result.path_segment_names = data.segments;
    Ok(())
}

fn curves(path: &[NurbsCurve], pose: Pose) -> Result<Vec<NurbsCurve>, String> {
    path.iter().map(|c| transform_curve(c, pose)).collect()
}

pub(super) fn capture(document: &Value, p: &Value, pose: Pose) -> Result<String, String> {
    library::inspect_part(document, |scene| extract(scene, p, pose))
}

fn extract(scene: &SceneMap, p: &Value, pose: Pose) -> Result<String, String> {
    let kind = super::kind(p);
    let name = text(&p["source"],"entity");
    let id = super::extract_id(p);
    let missing = || format!("No {kind} named '{name}' in the source");
    if kind == "BODY" || kind == "FACE" {
        let body = if kind == "BODY" {
            crate::registered_solid_clone(scene.resolve_solid(name).ok_or_else(missing)?)?
        } else {
            let face = scene.resolve_face(name).ok_or_else(missing)?;
            let solid = crate::registered_solid_clone(face.handle)?;
            super::super::features::sew_to_solid::extract(&solid, &[face.face_id].into_iter().collect())
        };
        let placed = crate::transform_brep(&body, pose, false)?;
        return crate::snapshot_solids(&[("Body",&placed)]);
    }
    let mut rotation = pose;
    for i in [3,7,11] { rotation.elements[i] = 0.; }
    let direction = |v: Vec3| rotation.point(v);
    let frame = |f: Frame| Frame { origin:pose.point(f.origin), x_axis:direction(f.x_axis),
        y_axis:direction(f.y_axis), z_axis:direction(f.z_axis) };
    let axis = |a: Axis| Axis { point:pose.point(a.point), direction:direction(a.direction) };
    let mut data = References::default();
    let dest = format!("{id}:{}", match kind {
        "CURVE" => "Curve", "DATUM" => "Datum", "SKETCH" => "Sketch", "POINT" => "Point",
        _ => return Err(format!("Unknown link kind '{kind}'")),
    });
    let belongs = |key: &str| key == name || key.strip_prefix(name).is_some_and(|s| s.starts_with(':'));
    let local = |key: &str| if belongs(key) { format!("{dest}{}", &key[name.len()..]) } else { format!("{dest}:{key}") };
    match kind {
        "CURVE" => {
            let mut segments = Vec::new();
            let joined = p["joinCurves"].as_array().into_iter().flatten().filter_map(Value::as_str);
            for reference in std::iter::once(name).chain(joined) {
                let path = if let Some(chain) = scene.paths.get(reference) {
                    chain.clone()
                } else if let Some(edge) = scene.resolve_edge(reference) {
                    vec![common::edge_curve(edge)?]
                } else { return Err(format!("Missing curve '{reference}'")); };
                for (index, c) in path.into_iter().enumerate() {
                    segments.push(common::PathSegment { name:format!("{dest}:{reference}:{index}"),
                        curve:transform_curve(&c,pose)?,axis:None });
                }
            }
            if segments.is_empty() { return Err(missing()); }
            let chain = common::chain_path_segments(segments)?;
            data.segments.push((dest.clone(),chain.iter().map(|s| Some(s.name.clone())).collect()));
            data.paths.push((dest.clone(),chain.into_iter().map(|s| s.curve).collect()));
            if let Some(a) = scene.axes.get(name).filter(|_| data.paths[0].1.len() == 1) {
                data.axes.push((dest, axis(*a)));
            }
        }
        "POINT" => {
            let position = scene.resolve_point(name).ok_or_else(missing)?;
            data.points.push((dest,ScenePoint::model(pose.point(position))));
        }
        "DATUM" => {
            for (key, f) in &scene.frames {
                if belongs(key) { data.frames.push((local(key),frame(*f))); }
            }
            if let Some(a) = scene.axes.get(name) { data.axes.push((dest,axis(*a))); }
            if data.frames.is_empty() && data.axes.is_empty() { return Err(missing()); }
        }
        "SKETCH" => {
            if let Some(f) = scene.frames.get(name) { data.frames.push((dest.clone(),frame(*f))); }
            if let Some(profile) = scene.profiles.get(name) {
                let mut sk = profile.clone();
                sk.origin = pose.point(sk.origin);
                sk.x_axis = direction(sk.x_axis);
                sk.y_axis = direction(sk.y_axis);
                sk.z_axis = direction(sk.z_axis);
                for boundary in sk.regions.iter_mut().flatten() {
                    boundary.curves = curves(&boundary.curves,pose)?;
                    for edge in boundary.edge_names.iter_mut().flatten() { *edge = local(edge); }
                }
                data.profiles.push((dest.clone(),sk));
            }
            for (key,path) in &scene.paths {
                if !belongs(key) { continue; }
                data.paths.push((local(key),curves(path,pose)?));
                if let Some(names) = scene.path_segment_names.get(key) {
                    data.segments.push((local(key),names.iter().map(|s| s.as_deref().map(local)).collect()));
                }
            }
            for (key, a) in &scene.axes {
                if belongs(key) { data.axes.push((local(key),axis(*a))); }
            }
            for (key, point) in &scene.points {
                if belongs(key) { data.points.push((local(key), ScenePoint { position:pose.point(point.position), ..*point })); }
            }
            if data.profiles.is_empty() && data.paths.is_empty() && data.points.is_empty() { return Err(missing()); }
        }
        _ => unreachable!(),
    }
    // The scene indexes are hash maps. A repeat run must serialize identically.
    data.frames.sort_by(|a,b| a.0.cmp(&b.0));
    data.axes.sort_by(|a,b| a.0.cmp(&b.0));
    data.points.sort_by(|a,b| a.0.cmp(&b.0));
    data.paths.sort_by(|a,b| a.0.cmp(&b.0));
    data.segments.sort_by(|a,b| a.0.cmp(&b.0));
    serde_json::to_string(&data).map_err(|e| e.to_string())
}
