//! Read-only discovery for batch authoring straight fitted fillets.
use super::{
    MIN_CORNER_SIN, Seam, across_gap, edges_between, face_class, fit, is_weld_bead, with_face,
};
use crate::feature_pipeline::{FaceRef, FeatureResult, SceneMap};
use crate::{PolygonClass, Vec3};
use serde::Serialize;
use std::collections::{BTreeMap, HashMap, HashSet};

#[derive(Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct FaceSeam {
    pub faces: [String; 2],
    pub members: [String; 2],
    pub edge: Option<String>,
    pub stations: Option<[[f64; 3]; 2]>,
    pub reason: Option<String>,
}

struct JointFace {
    name: String,
    member: String,
    reference: FaceRef,
    bounds: [Vec3; 2],
    normal: Option<Vec3>,
    selected: bool,
    on_selected_member: bool,
}

fn overlap(a: [Vec3; 2], b: [Vec3; 2], margin: f64) -> bool {
    a[0].x <= b[1].x + margin
        && b[0].x <= a[1].x + margin
        && a[0].y <= b[1].y + margin
        && b[0].y <= a[1].y + margin
        && a[0].z <= b[1].z + margin
        && b[0].z <= a[1].z + margin
}

fn face_geometry(reference: FaceRef) -> Result<([Vec3; 2], Option<Vec3>), String> {
    crate::with_registered_solid_str(reference.handle, |solid| {
        let face = solid
            .shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .find(|face| face.id == reference.face_id)
            .ok_or("Joint face is no longer resident")?;
        let poles: Vec<_> = face
            .surface
            .control_points
            .iter()
            .flatten()
            .map(|p| Vec3::new(p.x / p.w, p.y / p.w, p.z / p.w))
            .collect();
        let origin = *poles.first().ok_or("Joint face has no surface poles")?;
        let normal = crate::fillet::face_plane_normal(face, origin)
            .ok()
            .map(|(_, normal)| normal)
            .filter(|normal| {
                poles
                    .iter()
                    .all(|p| p.sub(origin).dot(*normal).abs() <= crate::tolerance::WELD_FLOOR)
            });
        let mut low = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut high = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        let mut include = |p: Vec3| {
            low = Vec3::new(low.x.min(p.x), low.y.min(p.y), low.z.min(p.z));
            high = Vec3::new(high.x.max(p.x), high.y.max(p.y), high.z.max(p.z));
        };
        // On a plane the trimmed face is bounded by its boundary curves.
        // Curved interiors need the conservative hull of their own surface.
        if normal.is_some() && !face.loops.is_empty() {
            for coedge in face.loops.iter().flat_map(|ring| &ring.coedges) {
                let edge = solid
                    .edges
                    .iter()
                    .find(|edge| edge.id == coedge.edge_id)
                    .ok_or("Joint face has a missing boundary edge")?;
                let curve = crate::feature_pipeline::features::common::trimmed_curve(
                    &edge.curve,
                    edge.t0,
                    edge.t1,
                )?;
                for p in &curve.control_points {
                    include(Vec3::new(p.x / p.w, p.y / p.w, p.z / p.w));
                }
            }
        } else {
            poles.into_iter().for_each(include);
        }
        Ok(([low, high], normal))
    })
}

/// Distance to the carrying plane, with the projected seam on the bounded face.
fn root_gap(
    scene: &SceneMap,
    face: &JointFace,
    seam: &Seam,
    reach: f64,
) -> Result<Option<Vec3>, String> {
    let Some(offset) = across_gap(scene, seam, &face.name, reach)?.and_then(|joint| joint.gap)
    else {
        return Ok(None);
    };
    with_face(face.reference.handle, face.reference.face_id, |record| {
        for station in super::STATIONS {
            if !matches!(
                face_class(record, seam.at(station).add(offset), seam.tolerance())?,
                Some(PolygonClass::Inside | PolygonClass::Boundary)
            ) {
                return Ok(None);
            }
        }
        Ok(Some(offset))
    })
}

fn row(
    a: &JointFace,
    b: &JointFace,
    edge: Option<String>,
    stations: Option<[[f64; 3]; 2]>,
    reason: Option<String>,
) -> FaceSeam {
    FaceSeam {
        faces: [a.name.clone(), b.name.clone()],
        members: [a.member.clone(), b.member.clone()],
        edge,
        stations,
        reason,
    }
}

fn xyz(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn collect_pair(
    scene: &SceneMap,
    a: &JointFace,
    b: &JointFace,
    reach: f64,
    legs: [f64; 2],
    rows: &mut Vec<FaceSeam>,
) -> Result<(), String> {
    let explicitly_paired = a.selected && b.selected;
    if !explicitly_paired && !overlap(a.bounds, b.bounds, reach) {
        return Ok(());
    }
    let names = [a.name.as_str(), b.name.as_str()];
    let before = rows.len();
    let planar_corner = a
        .normal
        .zip(b.normal)
        .is_some_and(|(a, b)| a.cross(b).length() >= MIN_CORNER_SIN);
    let direct = if planar_corner || a.normal.is_none() || b.normal.is_none() {
        edges_between(scene, names, None)?
    } else {
        Vec::new()
    };
    let nonplanar = a.normal.is_none() || b.normal.is_none();
    let mut spans = Vec::new();
    for (edge, start, end, _, seam) in direct {
        spans.push([start, end]);
        let reason = if nonplanar {
            Some("Non-planar joint face".to_owned())
        } else if !seam.is_line() {
            Some("Curved seam requires individual weld authoring".to_owned())
        } else {
            None
        };
        rows.push(row(a, b, Some(edge), Some([xyz(start), xyz(end)]), reason));
    }
    if planar_corner && (a.reference.handle != b.reference.handle || explicitly_paired) {
        let reach = if explicitly_paired {
            f64::INFINITY
        } else {
            reach
        };
        let widest = legs[0].max(legs[1]);
        let mut gapped = Vec::new();
        for (edge, start, end, _, seam) in edges_between(scene, names, Some(reach))? {
            if rows[before..]
                .iter()
                .any(|row| row.edge.as_deref() == Some(&edge))
            {
                continue;
            }
            let offset = match root_gap(scene, a, &seam, reach)? {
                Some(offset) => Some(offset),
                None => root_gap(scene, b, &seam, reach)?,
            };
            let Some(offset) = offset else { continue };
            gapped.push((
                offset.length(),
                edge,
                seam,
                [start.add(offset), end.add(offset)],
            ));
        }
        // Two edges on a through face can project to the same stretch. Use
        // the one next to the mating face, including a zero-gap direct edge.
        gapped.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
        for (gap, edge, seam, projected) in gapped {
            let [start, end] = projected;
            let tolerance = seam.tolerance() * 10.0;
            if spans.iter().any(|[a, b]| {
                (start.sub(*a).length() <= tolerance && end.sub(*b).length() <= tolerance)
                    || (start.sub(*b).length() <= tolerance && end.sub(*a).length() <= tolerance)
            }) {
                continue;
            }
            spans.push(projected);
            let (stations, reason) = if gap >= widest {
                (
                    projected.map(xyz),
                    Some(format!(
                        "Root gap {gap:.3} mm is too large for a {widest:.3} mm leg"
                    )),
                )
            } else {
                match fit(
                    scene,
                    &seam,
                    &[a.name.clone(), b.name.clone()],
                    "",
                    legs,
                    None,
                )? {
                    Ok(joint) => (
                        [joint.span.0, joint.span.1].map(|t| xyz(seam.at(t).add(joint.root))),
                        None,
                    ),
                    Err(reason) => (projected.map(xyz), Some(reason)),
                }
            };
            rows.push(row(a, b, Some(edge), Some(stations), reason));
        }
    }
    if rows.len() == before && explicitly_paired {
        let reason = if nonplanar {
            "Non-planar joint face"
        } else if !planar_corner {
            "Faces do not form a fillet corner"
        } else {
            "No shared or parallel straight seam on the bounded faces"
        };
        rows.push(row(a, b, None, None, Some(reason.into())));
    }
    Ok(())
}

/// Reconstruct the same names and resident handles used by the feature loop.
/// The result is a shortlist of exact face/edge relations. Trial building
/// the staged feature establishes deposit fit and checks the remaining solids.
pub fn discover_face_seams(
    results: &[FeatureResult],
    faces: &[String],
    members: &[String],
    reach: f64,
    legs: [f64; 2],
) -> Result<Vec<FaceSeam>, String> {
    let mut scene = SceneMap::default();
    for result in results {
        scene.apply(result);
    }
    let mut selected_members = HashSet::new();
    for member in members {
        if let Some(handle) = scene.resolve_solid(member) {
            selected_members.insert(handle);
        } else if let Some(occurrence) = scene.resolve_component(member) {
            selected_members.extend(
                occurrence
                    .solids
                    .iter()
                    .filter_map(|name| scene.resolve_solid(name)),
            );
        } else {
            return Err(format!("Missing weld member {member}"));
        }
    }
    let mut selected_faces = HashMap::new();
    for (index, name) in faces.iter().enumerate() {
        let group = scene.resolve_face_group(name);
        if group.is_empty() {
            return Err(format!("Missing weld face {name}"));
        }
        for reference in group {
            selected_faces.insert((reference.handle, reference.face_id), index);
        }
    }
    let mut owners = BTreeMap::new();
    let mut solids: Vec<_> = scene.solids.iter().collect();
    solids.sort_by_key(|(name, _)| name.as_str());
    for (name, &handle) in solids {
        let bead = crate::with_registered_solid_str(handle, |solid| Ok(is_weld_bead(solid)))?;
        if !bead {
            owners.entry(handle).or_insert(name);
        }
    }
    let found_explicit_only = faces.len() > 1 && members.is_empty();
    let mut names: Vec<_> = scene.faces.iter().collect();
    names.sort_by_key(|(name, _)| name.as_str());
    let mut seen = HashSet::new();
    let mut pool = Vec::new();
    for (name, &reference) in names {
        let Some(member) = owners.get(&reference.handle) else {
            continue;
        };
        let identity = (reference.handle, reference.face_id);
        let selected = selected_faces.get(&identity).copied();
        if (found_explicit_only && selected.is_none()) || !seen.insert(identity) {
            continue;
        }
        let (bounds, normal) = face_geometry(reference)?;
        pool.push((
            selected.unwrap_or(usize::MAX),
            JointFace {
                name: name.clone(),
                member: (*member).clone(),
                reference,
                bounds,
                normal,
                selected: selected.is_some(),
                on_selected_member: selected_members.contains(&reference.handle),
            },
        ));
    }
    pool.sort_by_key(|(index, face)| (!face.selected && !face.on_selected_member, *index));
    let mut rows = Vec::new();
    for (i, (_, a)) in pool.iter().enumerate() {
        if !a.selected && !a.on_selected_member {
            break;
        }
        for (_, b) in &pool[i + 1..] {
            let wanted = if found_explicit_only {
                a.selected && b.selected
            } else if a.reference.handle == b.reference.handle {
                a.selected && b.selected
            } else {
                a.selected || b.selected || a.on_selected_member || b.on_selected_member
            };
            if !wanted {
                continue;
            }
            if let Err(reason) = collect_pair(&scene, a, b, reach, legs, &mut rows) {
                rows.push(row(a, b, None, None, Some(reason)));
            }
        }
    }
    Ok(rows)
}
