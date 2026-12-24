//! The Extrude feature ended on chosen faces instead of at a distance.
//!
//! Each region's outer loop is slid until it meets the chosen faces, all of one solid, and ends on
//! them; hole loops are then cut through, and a backward distance is a plain prism on the other
//! side of the sketch plane. The slide goes along the profile's normal, or against it where every
//! chosen face lies wholly behind the sketch plane.
//!
//! Walls and the start cap are named as a plain extrude names them. The far end can be several
//! faces: each is `{end cap}:{name of the face it lies on}`, and the plain end cap name stands for
//! them all.

use crate::feature_pipeline::features::common;
use crate::feature_pipeline::{FeatureContext, FeatureRefusal, FeatureResult, SketchProfile};
use crate::{BrepSolid, NurbsCurve, Vec2, Vec3};

pub const EXTENT_DISTANCE: &str = "Distance";
pub const EXTENT_FACES: &str = "Up to faces";

/// Whether the feature ends on faces; a document saved before the choice existed ends at a distance.
pub(super) fn chosen(ctx: &FeatureContext) -> bool {
    ctx.param("extent").and_then(serde_json::Value::as_str) == Some(EXTENT_FACES)
}

/// A built extrude and the names that stand for groups of its faces.
pub(super) type Built = (BrepSolid, Vec<(String, Vec<String>)>);

/// The faces to end on: their solid and ids. A name that resolves to nothing is left in `result`
/// for the caller to repair; `None` when none resolves.
pub(super) fn targets(ctx: &FeatureContext, result: &mut FeatureResult) -> Result<Option<(u32, Vec<u64>)>, FeatureRefusal> {
    let names = common::unique_reference_names(ctx.param("upToFaces"));
    if names.is_empty() {
        return Err("extrude: choose the faces to end on (Up to faces is empty)".into());
    }
    let mut faces = Vec::new();
    for name in &names {
        let group = ctx.scene.resolve_face_group(name);
        if group.is_empty() {
            result.unresolved.push(name.clone());
        }
        faces.extend(group);
    }
    let Some(first) = faces.first().copied() else {
        return Ok(None);
    };
    if faces.iter().any(|face| face.handle != first.handle) {
        return Err("extrude: the faces to end on belong to different solids; choose faces of one solid".into());
    }
    result.note_partial_resolution(&names);
    let mut ids = Vec::new();
    for face in faces {
        if !ids.contains(&face.face_id) {
            ids.push(face.face_id);
        }
    }
    Ok(Some((first.handle, ids)))
}

pub(super) fn build(ctx: &FeatureContext, profile: &SketchProfile, cap_base: &str, back: f64, target: (u32, Vec<u64>)) -> Result<Built, FeatureRefusal> {
    if back < 0.0 {
        return Err("extrude: a negative backward distance cannot be combined with ending on faces".into());
    }
    let (handle, ids) = target;
    let mut target = crate::with_registered_solid_str(handle, |solid| Ok(solid.clone()))?;
    // The names the scene knows its faces by, one each: what tells the ends' faces from the prism's.
    let mut names: Vec<(&String, u64)> = ctx.scene.faces.iter().filter(|(_, face)| face.handle == handle).map(|(name, face)| (name, face.face_id)).collect();
    names.sort();
    for face in target.shells.iter_mut().flat_map(|shell| &mut shell.faces) {
        let known = names.iter().find(|(_, id)| *id == face.id).map(|(name, _)| name.to_string());
        face.name = Some(known.or(face.name.take()).unwrap_or_else(|| format!("FACE{}", face.id)));
    }
    let caps = common::CapNames::new(cap_base, &profile.regions);
    let tag = if ctx.id.is_empty() { String::new() } else { format!("{}:", ctx.id) };
    let plane = profile.regions.iter().flatten().flat_map(|record| &record.curves).next().ok_or("extrude: profile has no outer loop")?;
    let normal = profile.z_axis.normalized()?;
    let along = if behind(&target, &ids, start_of(plane), normal)? { normal.scale(-1.0) } else { normal };

    let mut solids = Vec::new();
    let mut containers: Vec<(String, Vec<String>)> = Vec::new();
    for (region, (start, end)) in profile.regions.iter().zip(&caps.per_loop) {
        let outer = region.first().ok_or("extrude: profile has no outer loop")?;
        let wall = |index: usize| format!("{tag}{}_SW", outer.edge_names.get(index).cloned().flatten().unwrap_or_else(|| "EDGE".into()));
        let mut post = crate::extrude_profile_up_to_faces(&outer.curves, along, &target, &ids)?;
        let ends = name_faces(&mut post, &outer.curves, along, &wall, start, end)?;
        if back > 1e-12 {
            // Faces of the plain leg in the builder's order: walls as the curves, bottom, top. Its
            // bottom lies on the sketch plane and goes in the union with the post's.
            let mut leg = crate::extrude_profile_brep_per_curve(&outer.curves, along.scale(-1.0), back)?;
            let count = outer.curves.len();
            for (index, face) in leg.shells.iter_mut().flat_map(|shell| &mut shell.faces).enumerate() {
                face.name = Some(if index < count { wall(index) } else { start.clone() });
            }
            post = common::union_region_solids(vec![post, leg]).map_err(|error| format!("extrude: {error}"))?;
        }
        // Past the whole target, since an end can bulge far above its own edges, and past the leg.
        let height = heights(&target, start_of(&outer.curves[0]), along).fold(1.25 * back, f64::max);
        for (index, hole) in region.iter().enumerate().skip(1) {
            post = common::subtract_hole_prism("extrude", post, &hole.curves, along, height, &ctx.id, &common::hole_key(hole, index))?;
        }
        containers.push((end.clone(), ends));
        solids.push(post);
    }
    let solid = common::union_region_solids(solids).map_err(|error| format!("extrude: {error}"))?;
    let ends: Vec<String> = containers.iter().flat_map(|(_, members)| members.clone()).collect();
    common::stamp_sweep_roles_multi(&solid, "_SW", &caps.starts(), &ends);
    // The un-keyed names stand for every region's caps, as in a plain extrude.
    for (name, members) in caps.containers() {
        let of_ends = members == caps.ends();
        containers.push((name, if of_ends { ends.clone() } else { members }));
    }
    Ok((solid, containers))
}

fn start_of(curve: &NurbsCurve) -> Vec3 {
    let pole = &curve.control_points[0];
    Vec3::new(pole.x / pole.w, pole.y / pole.w, pole.z / pole.w)
}

/// The heights of the poles of every surface of `solid`, which bound it.
fn heights<'a>(solid: &'a BrepSolid, start: Vec3, along: Vec3) -> impl Iterator<Item = f64> + 'a {
    let poles = solid.shells.iter().flat_map(|shell| &shell.faces).flat_map(|face| face.surface.control_points.iter().flatten());
    poles.map(move |pole| Vec3::new(pole.x / pole.w, pole.y / pole.w, pole.z / pole.w).sub(start).dot(along))
}

/// Whether every chosen face lies on the far side of the sketch plane from `normal`, read along its
/// edges and at points inside them.
fn behind(target: &BrepSolid, ids: &[u64], start: Vec3, normal: Vec3) -> Result<bool, FeatureRefusal> {
    let chosen: Vec<_> = target.shells.iter().flat_map(|shell| &shell.faces).filter(|face| ids.contains(&face.id)).collect();
    let edges: std::collections::HashSet<u64> = chosen.iter().flat_map(|face| &face.loops).flat_map(|record| &record.coedges).map(|coedge| coedge.edge_id).collect();
    let mut points = Vec::new();
    for edge in target.edges.iter().filter(|edge| edges.contains(&edge.id)) {
        for step in 0..=8 {
            points.push(edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * step as f64 / 8.0)?);
        }
    }
    for face in chosen {
        let ([u0, u1], [v0, v1]) = (face.surface.domain_u()?, face.surface.domain_v()?);
        for (i, j) in (0..9).flat_map(|i| (0..9).map(move |j| (i, j))) {
            let at = Vec2 { x: u0 + (u1 - u0) * (i as f64 + 0.5) / 9.0, y: v0 + (v1 - v0) * (j as f64 + 0.5) / 9.0 };
            if crate::parameter_point_in_face(face, at, 1e-9)? == crate::PolygonClass::Inside {
                points.push(face.surface.evaluate(at.x, at.y)?);
            }
        }
    }
    let size = points.iter().fold(1.0f64, |size, point| size.max(point.sub(start).length()));
    Ok(points.iter().all(|point| point.sub(start).dot(normal) <= 1e-9 * size))
}

/// Name the faces of `post`: those cut by the target carry its faces' names, the prism's own carry
/// none. Returns the end names, each once.
fn name_faces(post: &mut BrepSolid, curves: &[NurbsCurve], along: Vec3, wall: &dyn Fn(usize) -> String, start: &str, end: &str) -> Result<Vec<String>, FeatureRefusal> {
    let origin = start_of(&curves[0]);
    let mut ends = Vec::new();
    for face in post.shells.iter_mut().flat_map(|shell| &mut shell.faces) {
        if let Some(name) = &face.name {
            let name = format!("{end}:{name}");
            if !ends.contains(&name) {
                ends.push(name.clone());
            }
            face.name = Some(name);
            continue;
        }
        let ([u0, u1], [v0, v1]) = (face.surface.domain_u()?, face.surface.domain_v()?);
        let (u, v) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        if face.surface.normal(u, v)?.dot(along).abs() > 0.5 {
            face.name = Some(start.to_string());
            continue;
        }
        let point = face.surface.evaluate(u, v)?;
        let foot = point.sub(along.scale(point.sub(origin).dot(along)));
        let mut nearest = (f64::INFINITY, 0);
        for (index, curve) in curves.iter().enumerate() {
            let distance = crate::project_point_to_curve(curve, foot)?.distance;
            if distance < nearest.0 {
                nearest = (distance, index);
            }
        }
        face.name = Some(wall(nearest.1));
    }
    Ok(ends)
}

