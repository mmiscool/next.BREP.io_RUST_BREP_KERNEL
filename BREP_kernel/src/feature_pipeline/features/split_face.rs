//! SPF — Split Face: divide one face of a solid along a sketch's curves.
//!
//! The sketch's model curves must lie ON the face: a sketch drawn on the face
//! (planar, or on a curved face's unrolled chart, `sketch/face.rs`), whose
//! `{sketch}:G{gid}` curves are certified on it. The face becomes several faces
//! of the same solid; the volume, the other faces and their names do not
//! change.
//!
//! # How
//!
//! The curves are an imprint written down, not computed: each is cut where
//! it crosses another curve, the face's boundary or its seam, the pieces get
//! their pcurves on the face, and the boolean's own edge-split, fragment and
//! assembly steps ([`crate::apply_edge_splits`], [`crate::fragment_solid`],
//! [`brep_boolean::boolean::assemble_fragments`]) build the result with every
//! fragment kept. Nothing in those steps is changed for this feature.
//!
//! # What is refused (each with its own message)
//!
//! * a curve that leaves the face;
//! * a curve lying along the face's boundary (or its seam);
//! * an open end that stops short of the boundary (or of another curve);
//! * two curves that touch tangentially;
//! * curves that do not divide the face at all;
//! * no face holding every curve, or more than one, when none is picked.
//!
//! # Names (stable under regeneration)
//!
//! A piece is named from the sketch curves that bound it, never from its
//! area or the order the fragments came out in:
//!
//! * a closed loop of curves is identified by its lowest geometry id `k`;
//!   the piece inside it is `{face}:{id}:L{k}`;
//! * an open chain (a simple path, ends on the boundary) is identified by its
//!   lowest geometry id `c` and oriented along that geometry's drawn
//!   direction; a piece beside it is `{face}:{id}:C{c}L` or `…C{c}R` (left or
//!   right of the chain, seen from outside the solid);
//! * a branching network of curves names each geometry it touches instead,
//!   `G{g}L` / `G{g}R`;
//! * a piece with several such tokens joins them with `.`; the piece with
//!   none (outside every loop, beside no chain) keeps the face's own name.
//!
//! Moving a loop or adding another one therefore leaves every other piece's
//! name alone. The new edges are named after their geometry,
//! `{id}:G{gid}` (`[n]` along the geometry when it is cut into several), so a
//! reference to one survives the same edits.

use std::collections::{BTreeSet, HashMap};

use crate::feature_pipeline::features::common;
use crate::feature_pipeline::{FeatureContext, FeatureResult, SceneMap};
use crate::{
    BrepSolid, EdgeSplitRecord, FaceImprints, FaceKey, FacePcurve, FaceRecord, FragmentEdgeSource,
    ImprintPieceRecord, ImprintResultRecord, ImprintVertex, NurbsCurve, PolygonClass, Vec3,
};

/// One model geometry of the sketch: `{sketch}:G{gid}` and its curves.
#[derive(Clone, Debug)]
pub struct Geometry {
    pub gid: String,
    pub curves: Vec<NurbsCurve>,
}

pub fn execute(ctx: &FeatureContext) -> FeatureResult {
    match build(ctx) {
        Ok(result) => result,
        Err(error) => ctx.fail(error),
    }
}

fn build(ctx: &FeatureContext) -> Result<FeatureResult, String> {
    let mut result = FeatureResult::empty(ctx.id.clone(), ctx.feature_type.clone());
    let Some(sketch) = common::first_reference_name(ctx.param("sketch")) else {
        return Ok(result); // Nothing picked yet: a soft no-op.
    };
    let geometries = match sketch_geometries(ctx.scene, &sketch) {
        Some(geometries) => geometries,
        None => {
            result.unresolved.push(sketch);
            return Ok(result);
        }
    };
    if geometries.is_empty() {
        return Err(format!("split face: sketch {sketch} has no model geometry to split with (construction geometry is ignored)"));
    }
    let face_names = common::reference_name_array(ctx.param("face"));
    let (handle, face_id) = match face_names.first() {
        Some(name) => match ctx.scene.resolve_face(name) {
            Some(face) => (face.handle, face.face_id),
            None => {
                result.unresolved.push(name.clone());
                return Ok(result);
            }
        },
        None => face_holding(ctx.scene, &geometries)?,
    };
    let solid_name = ctx
        .scene
        .solids
        .iter()
        .find(|(_, candidate)| **candidate == handle)
        .map(|(name, _)| name.clone())
        .ok_or("split face: the face's solid has no name in the scene")?;
    let solid = crate::with_registered_solid_str(handle, |solid| Ok(solid.clone()))?;
    let feature_id = if ctx.id.is_empty() { "SPF" } else { ctx.id.as_str() };
    let split = split_face(&solid, face_id, &geometries, feature_id)?;
    common::consume_sketch(ctx, &sketch, &mut result);
    result.added.push(common::register_added(split, &solid_name));
    result.removed.push(solid_name);
    Ok(result)
}

/// The sketch's model geometries in geometry-id order, or `None` when the
/// name is not a sketch that publishes them.
pub(crate) fn sketch_geometries(scene: &SceneMap, sketch: &str) -> Option<Vec<Geometry>> {
    // A sketch publishes a whole-sketch path only for an open run or one
    // loop, which is what `resolve_sketch_geometry_paths` keys on; its
    // per-geometry paths are there either way.
    let base = crate::feature_pipeline::canonical_sketch_name(sketch);
    let mut paths: Vec<(&str, &Vec<NurbsCurve>)> = match scene.resolve_sketch_geometry_paths(sketch) {
        Some(paths) => paths,
        None => {
            let prefix = format!("{base}:G");
            scene
                .paths
                .iter()
                .filter(|(key, _)| key.strip_prefix(prefix.as_str()).is_some_and(|rest| !rest.is_empty() && !rest.contains(':')))
                .map(|(key, value)| (key.as_str(), value))
                .collect()
        }
    };
    // A text object's glyph curves (`{sketch}:Gtext:{id}:{contour}:{span}`,
    // `sketch/text.rs`) are model geometry too; their ids hold colons, which
    // the plain per-geometry lookup above leaves out.
    let glyphs = format!("{base}:Gtext:");
    paths.extend(scene.paths.iter().filter(|(key, _)| key.starts_with(glyphs.as_str())).map(|(key, value)| (key.as_str(), value)));
    if paths.is_empty() {
        return None;
    }
    crate::feature_pipeline::early_cutoff::note_read(base);
    for (key, _) in &paths {
        crate::feature_pipeline::early_cutoff::note_read(key);
    }
    let mut geometries: Vec<Geometry> = paths
        .into_iter()
        .filter_map(|(key, curves)| {
            let gid = key.rsplit_once(":G")?.1.to_string();
            Some(Geometry { gid, curves: curves.clone() })
        })
        .collect();
    geometries.sort_by(|a, b| gid_order(&a.gid, &b.gid));
    Some(geometries)
}

/// Geometry ids compare as numbers where both are numbers.
fn gid_order(a: &str, b: &str) -> std::cmp::Ordering {
    match (a.parse::<i64>(), b.parse::<i64>()) {
        (Ok(x), Ok(y)) => x.cmp(&y),
        _ => a.cmp(b),
    }
}

/// With no face picked: the one face, among every solid's faces, that holds
/// every curve of the sketch.
pub(crate) fn face_holding(scene: &SceneMap, geometries: &[Geometry]) -> Result<(u32, u64), String> {
    let mut probes = Vec::new();
    for geometry in geometries {
        for curve in &geometry.curves {
            let [a, b] = curve.domain()?;
            for t in [0.25, 0.5, 0.75] {
                probes.push(curve.evaluate(a + (b - a) * t)?);
            }
        }
    }
    let mut found: Vec<(u32, u64, String)> = Vec::new();
    let mut handles: Vec<(&String, &u32)> = scene.solids.iter().collect();
    handles.sort();
    for (name, handle) in handles {
        let hits = crate::with_registered_solid_str(*handle, |solid| {
            let snap = snap_tolerance(solid);
            let mut hits = Vec::new();
            for face in solid.shells.iter().flat_map(|shell| &shell.faces) {
                if probes.iter().all(|point| on_face(face, *point, snap).unwrap_or(false)) {
                    hits.push((face.id, face.name.clone().unwrap_or_else(|| format!("{name} face {}", face.id))));
                }
            }
            Ok(hits)
        })?;
        found.extend(hits.into_iter().map(|(face_id, face_name)| (*handle, face_id, face_name)));
    }
    match found.len() {
        1 => Ok((found[0].0, found[0].1)),
        0 => Err("split face: no face holds every curve of the sketch; draw the sketch on the face to split, or pick the face".into()),
        _ => Err(format!(
            "split face: the sketch's curves lie on more than one face ({}); pick the face to split",
            found.iter().map(|(_, _, name)| name.as_str()).collect::<Vec<_>>().join(", ")
        )),
    }
}

/// Distances that count as "on": the face, an edge, another curve.
pub(crate) fn snap_tolerance(solid: &BrepSolid) -> f64 {
    1e-6 * crate::solid_scale(solid)
}

/// Whether `point` lies on `face` (on its carrier within `snap`, and inside or
/// on its trims).
pub(crate) fn on_face(face: &FaceRecord, point: Vec3, snap: f64) -> Result<bool, String> {
    let foot = crate::project_point_to_surface(&face.surface, point)?;
    if foot.distance > snap {
        return Ok(false);
    }
    let (_, du, dv) = face.surface.deriv1(foot.u, foot.v)?;
    let band = crate::tolerance::surface_uv_tolerance(snap, du.length(), dv.length());
    let class = crate::classification::parameter_point_in_face(face, crate::arrangement::Vec2 { x: foot.u, y: foot.v }, band)?;
    Ok(!matches!(class, PolygonClass::Outside))
}

/// Whether `point` lies on `face`'s carrier and strictly inside its trims.
fn strictly_inside(face: &FaceRecord, point: Vec3, snap: f64) -> Result<bool, String> {
    let foot = crate::project_point_to_surface(&face.surface, point)?;
    if foot.distance > snap {
        return Ok(false);
    }
    let class = crate::classification::parameter_point_in_face(face, crate::arrangement::Vec2 { x: foot.u, y: foot.v }, 1e-12)?;
    Ok(matches!(class, PolygonClass::Inside))
}

/// A face's boundary edges (seam edges included), by id.
fn boundary_edges<'a>(solid: &'a BrepSolid, face: &FaceRecord) -> Vec<&'a crate::topology::EdgeRecord> {
    let ids: BTreeSet<u64> = face.loops.iter().flat_map(|l| &l.coedges).map(|c| c.edge_id).collect();
    solid.edges.iter().filter(|edge| ids.contains(&edge.id) && !edge.degenerate).collect()
}

/// The nearest point of `edge` to `point`: (distance, parameter, point).
fn edge_foot(edge: &crate::topology::EdgeRecord, point: Vec3) -> Result<(f64, f64, Vec3), String> {
    let projection = crate::project_point_to_curve(&edge.curve, point)?;
    let (low, high) = (edge.t0.min(edge.t1), edge.t0.max(edge.t1));
    let u = projection.u.clamp(low, high);
    let at = edge.curve.evaluate(u)?;
    Ok((at.sub(point).length(), u, at))
}

/// One cut piece of a sketch geometry.
#[derive(Clone, Debug)]
struct Piece {
    gid: String,
    curve: NurbsCurve,
    /// Ends' vertex ids (into `vertices`).
    ends: [usize; 2],
}

/// How a connected set of pieces names the faces beside it.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    Loop,
    Chain,
    Branch,
}

/// Split `face_id` of `solid` along `geometries`. See the module docs.
pub fn split_face(solid: &BrepSolid, face_id: u64, geometries: &[Geometry], feature_id: &str) -> Result<BrepSolid, String> {
    let face = solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .find(|face| face.id == face_id)
        .ok_or_else(|| format!("split face: face {face_id} not found on the solid"))?
        .clone();
    let face_name = face.name.clone().unwrap_or_else(|| format!("{feature_id}:face"));
    let snap = snap_tolerance(solid);
    let boundary = boundary_edges(solid, &face);

    // 1. Every curve on the face, and none along its boundary.
    let mut segments: Vec<(String, NurbsCurve)> = Vec::new();
    for geometry in geometries {
        for curve in &geometry.curves {
            segments.push((geometry.gid.clone(), curve.clone()));
        }
    }
    for (gid, curve) in &segments {
        let [a, b] = curve.domain()?;
        let mut along: Option<u64> = None;
        for k in 0..=32 {
            let point = curve.evaluate(a + (b - a) * k as f64 / 32.0)?;
            if !on_face(&face, point, snap)? {
                return Err(format!(
                    "split face: G{gid} runs off the face (at {:.4}, {:.4}, {:.4}); every curve must lie on the face it splits",
                    point.x, point.y, point.z
                ));
            }
            if k == 0 || k == 32 {
                continue;
            }
            let mut on_edge = None;
            for edge in &boundary {
                if edge_foot(edge, point)?.0 <= snap {
                    on_edge = Some(edge.id);
                    break;
                }
            }
            match (on_edge, along) {
                (Some(edge), Some(previous)) if edge == previous => {
                    let name = solid.edges.iter().find(|e| e.id == edge).and_then(|e| e.name.clone()).unwrap_or_else(|| format!("edge {edge}"));
                    return Err(format!(
                        "split face: G{gid} lies on the face's boundary (along {name}); a split needs a curve inside the face"
                    ));
                }
                _ => along = on_edge,
            }
        }
    }

    // 2. Cut parameters: crossings with other curves and with the boundary.
    let mut cuts: Vec<Vec<f64>> = vec![Vec::new(); segments.len()];
    let mut edge_cuts: HashMap<u64, Vec<f64>> = HashMap::new();
    let interior = |curve: &NurbsCurve, t: f64, point: Vec3| -> Result<bool, String> {
        let [a, b] = curve.domain()?;
        Ok(point.sub(curve.evaluate(a)?).length() > snap && point.sub(curve.evaluate(b)?).length() > snap && t > a && t < b)
    };
    for i in 0..segments.len() {
        for j in i + 1..segments.len() {
            let (first, second) = (&segments[i].1, &segments[j].1);
            for hit in crate::intersect_curves(first, second, snap)? {
                if hit.gap > snap {
                    continue;
                }
                let inside_first = interior(first, hit.s, hit.point)?;
                let inside_second = interior(second, hit.t, hit.point)?;
                if hit.tangential && (inside_first || inside_second) {
                    return Err(format!(
                        "split face: G{} and G{} touch tangentially (at {:.4}, {:.4}, {:.4}); move one off the other or join them at an end",
                        segments[i].0, segments[j].0, hit.point.x, hit.point.y, hit.point.z
                    ));
                }
                if inside_first {
                    cuts[i].push(hit.s);
                }
                if inside_second {
                    cuts[j].push(hit.t);
                }
            }
        }
        for edge in &boundary {
            for hit in crate::intersect_curves(&segments[i].1, &edge.curve, snap)? {
                let (low, high) = (edge.t0.min(edge.t1), edge.t0.max(edge.t1));
                if hit.gap > snap || hit.t < low - 1e-12 || hit.t > high + 1e-12 {
                    continue;
                }
                if interior(&segments[i].1, hit.s, hit.point)? {
                    cuts[i].push(hit.s);
                }
            }
        }
    }

    // 3. The pieces, and their ends welded into vertices.
    let mut vertices: Vec<Vec3> = Vec::new();
    let mut vertex_of = |point: Vec3, vertices: &mut Vec<Vec3>| -> usize {
        if let Some(index) = vertices.iter().position(|v| v.sub(point).length() <= snap) {
            return index;
        }
        vertices.push(point);
        vertices.len() - 1
    };
    let mut pieces: Vec<Piece> = Vec::new();
    for (index, (gid, curve)) in segments.iter().enumerate() {
        let mut parameters = cuts[index].clone();
        parameters.sort_by(f64::total_cmp);
        parameters.dedup_by(|a, b| (*a - *b).abs() <= 1e-12);
        let mut rest = curve.clone();
        let mut parts = Vec::new();
        for t in parameters {
            let [a, b] = rest.domain()?;
            if t <= a || t >= b {
                continue;
            }
            let (left, right) = rest.split(t)?;
            parts.push(left);
            rest = right;
        }
        parts.push(rest);
        for part in parts {
            let [a, b] = part.domain()?;
            let start = vertex_of(part.evaluate(a)?, &mut vertices);
            let end = vertex_of(part.evaluate(b)?, &mut vertices);
            pieces.push(Piece { gid: gid.clone(), curve: part, ends: [start, end] });
        }
    }

    // 4. Where each vertex sits: on the boundary (an edge split, or an existing
    // vertex), or inside the face, where it must join two or more pieces.
    let mut degree = vec![0usize; vertices.len()];
    for piece in &pieces {
        for end in piece.ends {
            degree[end] += 1;
        }
    }
    for (index, point) in vertices.iter_mut().enumerate() {
        let mut nearest: Option<(f64, &crate::topology::EdgeRecord, f64, Vec3)> = None;
        for edge in &boundary {
            let (distance, u, at) = edge_foot(edge, *point)?;
            if nearest.as_ref().is_none_or(|(best, ..)| distance < *best) {
                nearest = Some((distance, edge, u, at));
            }
        }
        match nearest {
            Some((distance, edge, u, at)) if distance <= snap => {
                *point = at;
                let ends = [edge.curve.evaluate(edge.t0)?, edge.curve.evaluate(edge.t1)?];
                if ends.iter().all(|end| end.sub(at).length() > snap) {
                    edge_cuts.entry(edge.id).or_default().push(u);
                }
            }
            nearest if degree[index] < 2 => {
                let piece = pieces.iter().find(|piece| piece.ends.contains(&index)).expect("a vertex has a piece");
                let gap = nearest.map(|(distance, ..)| distance).unwrap_or(f64::INFINITY);
                return Err(format!(
                    "split face: G{} ends short of the face's boundary at ({:.4}, {:.4}, {:.4}), {gap:.4} from the nearest edge; extend it to an edge of the face, or close it into a loop",
                    piece.gid, point.x, point.y, point.z
                ));
            }
            _ => {}
        }
    }
    for piece in &mut pieces {
        for (slot, end) in piece.ends.into_iter().enumerate() {
            move_end(&mut piece.curve, slot == 1, vertices[end])?;
        }
    }

    // 5. Connected sets of pieces, each a loop, a chain or a branching network,
    // oriented so the names read the same however the sketch was drawn.
    let mut component = vec![usize::MAX; pieces.len()];
    let mut components: Vec<Vec<usize>> = Vec::new();
    for seed in 0..pieces.len() {
        if component[seed] != usize::MAX {
            continue;
        }
        let id = components.len();
        let mut stack = vec![seed];
        let mut members = Vec::new();
        component[seed] = id;
        while let Some(at) = stack.pop() {
            members.push(at);
            for next in 0..pieces.len() {
                if component[next] == usize::MAX && pieces[next].ends.iter().any(|end| pieces[at].ends.contains(end)) {
                    component[next] = id;
                    stack.push(next);
                }
            }
        }
        components.push(members);
    }
    let mut kinds: Vec<(Kind, String)> = Vec::new();
    let mut flip = vec![false; pieces.len()];
    for members in &components {
        let anchor = members.iter().copied().min_by(|a, b| gid_order(&pieces[*a].gid, &pieces[*b].gid)).expect("a member");
        let id = pieces[anchor].gid.clone();
        // A cycle is a loop wherever it lies (across the seam, or touching
        // the boundary at a vertex); a simple path is a chain.
        let cycle = members.iter().all(|m| pieces[*m].ends.iter().all(|end| degree[*end] == 2));
        let simple = members.iter().all(|m| pieces[*m].ends.iter().all(|end| degree[*end] <= 2));
        let kind = if cycle {
            Kind::Loop
        } else if simple {
            Kind::Chain
        } else {
            Kind::Branch
        };
        if kind != Kind::Branch {
            orient_path(&pieces, members, anchor, &mut flip);
        }
        if kind == Kind::Loop && !counter_clockwise(&face, &pieces, members, &flip)? {
            for member in members {
                flip[*member] = !flip[*member];
            }
        }
        kinds.push((kind, id));
    }

    // 6. The imprint, written down.
    let key = FaceKey { operand: 0, face_id };
    let mut record = ImprintResultRecord::default();
    record.vertices = vertices.iter().enumerate().map(|(index, point)| ImprintVertex { id: index as u64 + 1, point: *point }).collect();
    let mut piece_ids = Vec::new();
    for (index, piece) in pieces.iter().enumerate() {
        let curve = if flip[index] { piece.curve.reversed()? } else { piece.curve.clone() };
        let ends = if flip[index] { [piece.ends[1], piece.ends[0]] } else { piece.ends };
        let [t0, t1] = curve.domain()?;
        let pcurve = crate::build_pcurve_on_surface(&face.surface, &curve)
            .map_err(|error| format!("split face: G{} has no curve in the face's parameters: {error}", piece.gid))?;
        let id = index as u64 + 1;
        piece_ids.push(id);
        record.pieces.push(ImprintPieceRecord::new(
            id,
            curve,
            [t0, t1],
            [ends[0] as u64 + 1, ends[1] as u64 + 1],
            vec![FacePcurve { operand: 0, face_id, pcurve }],
            [key, key],
        ));
    }
    record.by_face.push(FaceImprints { operand: 0, face_id, piece_ids });
    let mut edge_cuts: Vec<(u64, Vec<f64>)> = edge_cuts.into_iter().collect();
    edge_cuts.sort_by_key(|(edge, _)| *edge);
    record.edge_splits = edge_cuts
        .into_iter()
        .map(|(edge, mut parameters)| {
            parameters.sort_by(f64::total_cmp);
            parameters.dedup_by(|a, b| (*a - *b).abs() <= 1e-12);
            EdgeSplitRecord::new(0, edge, parameters)
        })
        .collect();
    record.section_evidence = true;

    // 7. Fragments, named from the pieces that bound them.
    let refused = |stage: &str, error: crate::KernelRefusal| format!("split face: the {stage} step refused: {error}");
    let edged = crate::apply_edge_splits(solid, 0, &record).map_err(|e| refused("edge split", e))?;
    let fragments = crate::fragment_solid(&edged, 0, &record).map_err(|e| refused("fragment", e))?;
    let mut named: Vec<(Vec3, String)> = Vec::new();
    for fragment in fragments.iter().filter(|fragment| fragment.source_face_id == face_id) {
        let mut tokens: BTreeSet<String> = BTreeSet::new();
        for coedge in fragment.loops.iter().flat_map(|l| &l.coedges) {
            let FragmentEdgeSource::Imprint { piece_id } = coedge.source else { continue };
            let index = piece_id as usize - 1;
            let (kind, id) = &kinds[component[index]];
            match kind {
                Kind::Loop if coedge.forward => {
                    tokens.insert(format!("L{id}"));
                }
                Kind::Loop => {}
                Kind::Chain => {
                    tokens.insert(format!("C{id}{}", if coedge.forward { "L" } else { "R" }));
                }
                Kind::Branch => {
                    let drawn = coedge.forward != flip[index];
                    tokens.insert(format!("G{}{}", pieces[index].gid, if drawn { "L" } else { "R" }));
                }
            }
        }
        let name = if tokens.is_empty() {
            face_name.clone()
        } else {
            format!("{face_name}:{feature_id}:{}", tokens.into_iter().collect::<Vec<_>>().join("."))
        };
        named.push((fragment.test_point, name));
    }
    if named.len() < 2 {
        return Err("split face: the curves do not divide the face; an open curve must run from edge to edge of the face (or end on another curve), or close into a loop".into());
    }

    // 8. Assemble every fragment, then name the pieces and their new edges.
    let solids: rustc_hash::FxHashMap<u8, &BrepSolid> = [(0u8, &edged)].into_iter().collect();
    let tolerance = brep_boolean::imprint::default_tolerance();
    let mut out = brep_boolean::boolean::assemble_fragments(fragments, &solids, &record, tolerance)
        .map_err(|e| refused("assembly", e))?;
    let mut by_name: HashMap<String, Vec<u64>> = HashMap::new();
    for (point, name) in &named {
        let holders: Vec<u64> = out
            .shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .filter(|candidate| same_carrier(&candidate.surface, &face.surface))
            .filter(|candidate| strictly_inside(candidate, *point, snap).unwrap_or(false))
            .map(|candidate| candidate.id)
            .collect();
        let [holder] = holders[..] else {
            return Err(format!("split face: piece {name} is held by {} faces after assembly, not one", holders.len()));
        };
        let ids = by_name.entry(name.clone()).or_default();
        if !ids.contains(&holder) {
            ids.push(holder);
        }
    }
    let pieces_of_face = out.shells.iter().flat_map(|shell| &shell.faces).filter(|f| same_carrier(&f.surface, &face.surface)).count();
    let held: BTreeSet<u64> = by_name.values().flatten().copied().collect();
    if held.len() != pieces_of_face {
        return Err(format!("split face: assembly made {pieces_of_face} pieces of the face but {} were traced to the sketch", held.len()));
    }
    let mut names: Vec<(String, Vec<u64>)> = by_name.into_iter().collect();
    names.sort();
    let mut final_ids: Vec<(String, u64)> = Vec::new();
    for (name, ids) in names {
        // One region split in two by the face's own seam (a loop drawn across
        // it) is put back together.
        let id = if ids.len() > 1 {
            rejoin_halves(&mut out, tolerance, &ids).map_err(|e| format!("split face: the halves of {name} on either side of the seam do not join: {e}"))?
        } else {
            ids[0]
        };
        final_ids.push((name, id));
    }
    for (name, id) in &final_ids {
        if let Some(target) = out.shells.iter_mut().flat_map(|shell| shell.faces.iter_mut()).find(|f| f.id == *id) {
            target.name = Some(name.clone());
        }
    }
    name_new_edges(&mut out, &pieces, feature_id, snap)?;

    // 9. The result must be sound and hold the same material.
    let issues: Vec<String> = out.validate().into_iter().filter(|issue| issue.severity == "error").map(|issue| issue.message).collect();
    if !issues.is_empty() {
        return Err(format!("split face: the split solid does not validate: {}", issues.join("; ")));
    }
    let before = brep_topology::solid_mass_properties(solid)?;
    let after = brep_topology::solid_mass_properties(&out)?;
    let drift = ((after.volume - before.volume) / before.volume.abs().max(f64::MIN_POSITIVE)).abs();
    if drift > 1e-12 {
        return Err(format!("split face: the split changed the volume by {drift:.3e} (relative); refused"));
    }
    Ok(out)
}

/// Put back together one region that the face's own seam cut into `ids` (a loop
/// drawn across the seam of a cylinder), returning the id of the face that now
/// carries it. The pieces of one revolution carrier whose only shared edge is
/// the carrier's seam join by re-seaming the carrier in their union's angular
/// gap (`rejoin_seam_split_pairs`); any join that touches a face outside `ids`
/// is refused, so no other face of the body changes.
fn rejoin_halves(out: &mut BrepSolid, tolerance: f64, ids: &[u64]) -> Result<u64, String> {
    let (merged, carried) = crate::merge_faces_within(out, tolerance, ids).map_err(|e| e.to_string())?;
    let carriers: BTreeSet<u64> = carried.iter().map(|(_, carrier)| *carrier).collect();
    if carriers.len() == 1 {
        *out = merged;
        return Ok(*carriers.iter().next().expect("one carrier"));
    }
    let Some((rejoined, joins)) =
        brep_boolean::face_merge::rejoin_seam_split_pairs(out, tolerance, &[]).map_err(|e| e.to_string())?
    else {
        return Err(format!("{} pieces stay apart", ids.len()));
    };
    let inside: BTreeSet<u64> = ids.iter().copied().collect();
    if let Some((a, b)) = joins.iter().find(|(a, b)| !inside.contains(a) || !inside.contains(b)) {
        return Err(format!("re-seaming would also join faces {a} and {b} outside the split"));
    }
    if joins.len() + 1 != ids.len() {
        return Err(format!("{} of {} pieces joined", joins.len() + 1, ids.len()));
    }
    let survivors: BTreeSet<u64> = rejoined
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .map(|face| face.id)
        .filter(|id| inside.contains(id))
        .collect();
    let [survivor] = survivors.into_iter().collect::<Vec<_>>()[..] else {
        return Err("the joined region is not one face".into());
    };
    *out = rejoined;
    Ok(survivor)
}

/// Whether two carriers are the same surface, control point for control point.
pub(crate) fn same_carrier(a: &crate::NurbsSurface, b: &crate::NurbsSurface) -> bool {
    let same = |p: &crate::Vec4, q: &crate::Vec4| p.x == q.x && p.y == q.y && p.z == q.z && p.w == q.w;
    a.degree_u == b.degree_u
        && a.degree_v == b.degree_v
        && a.knots_u == b.knots_u
        && a.knots_v == b.knots_v
        && a.control_points.len() == b.control_points.len()
        && a.control_points.iter().zip(&b.control_points).all(|(r, s)| r.len() == s.len() && r.iter().zip(s).all(|(p, q)| same(p, q)))
}

/// Move the start (or end) of a clamped `curve` onto `target` by its end
/// control point; a no-op when it is already there.
fn move_end(curve: &mut NurbsCurve, at_end: bool, target: Vec3) -> Result<(), String> {
    let [a, b] = curve.domain()?;
    let now = curve.evaluate(if at_end { b } else { a })?;
    let delta = target.sub(now);
    if delta.length() == 0.0 {
        return Ok(());
    }
    let index = if at_end { curve.control_points.len() - 1 } else { 0 };
    let point = &mut curve.control_points_mut()[index];
    point.x += delta.x * point.w;
    point.y += delta.y * point.w;
    point.z += delta.z * point.w;
    *curve = NurbsCurve::new(curve.degree, curve.knots.clone(), curve.control_points.clone())?;
    Ok(())
}

/// Orient a simple path or cycle of `members` consistently, keeping the
/// drawn direction of `anchor`.
fn orient_path(pieces: &[Piece], members: &[usize], anchor: usize, flip: &mut [bool]) {
    let mut done = vec![anchor];
    // Walk forward from the anchor's end and backward from its start.
    for forward in [true, false] {
        let mut at = anchor;
        let mut vertex = if forward { pieces[anchor].ends[1] } else { pieces[anchor].ends[0] };
        loop {
            let Some(next) = members.iter().copied().find(|m| !done.contains(m) && pieces[*m].ends.contains(&vertex)) else { break };
            // Walking forward, the next piece must start at `vertex`.
            let starts_here = pieces[next].ends[0] == vertex;
            flip[next] = if forward { !starts_here } else { starts_here };
            vertex = if pieces[next].ends[0] == vertex { pieces[next].ends[1] } else { pieces[next].ends[0] };
            done.push(next);
            at = next;
            if vertex == pieces[anchor].ends[0] || vertex == pieces[anchor].ends[1] {
                break;
            }
        }
        let _ = at;
    }
}

/// Whether the oriented loop runs counter-clockwise seen from outside the
/// solid: its signed area in the face's parameters (unwrapped across a
/// periodic direction), signed by the face's sense.
fn counter_clockwise(face: &FaceRecord, pieces: &[Piece], members: &[usize], flip: &[bool]) -> Result<bool, String> {
    let (u_domain, v_domain) = (face.surface.domain_u()?, face.surface.domain_v()?);
    let periods = [u_domain[1] - u_domain[0], v_domain[1] - v_domain[0]];
    let mut samples: Vec<[f64; 2]> = Vec::new();
    for &member in members {
        let curve = if flip[member] { pieces[member].curve.reversed()? } else { pieces[member].curve.clone() };
        let [a, b] = curve.domain()?;
        for k in 0..16 {
            let point = curve.evaluate(a + (b - a) * k as f64 / 16.0)?;
            let foot = crate::project_point_to_surface(&face.surface, point)?;
            samples.push([foot.u, foot.v]);
        }
    }
    // The pieces are in walk order only per piece; order them by the walk.
    let ordered = walk_order(pieces, members, flip);
    let mut walk: Vec<[f64; 2]> = Vec::new();
    for member in ordered {
        let position = members.iter().position(|m| *m == member).expect("member");
        walk.extend_from_slice(&samples[position * 16..position * 16 + 16]);
    }
    for index in 1..walk.len() {
        for axis in 0..2 {
            let jump = walk[index][axis] - walk[index - 1][axis];
            if jump.abs() > periods[axis] * 0.5 {
                walk[index][axis] -= periods[axis] * jump.signum();
            }
        }
    }
    let mut area = 0.0;
    for index in 0..walk.len() {
        let (p, q) = (walk[index], walk[(index + 1) % walk.len()]);
        area += p[0] * q[1] - q[0] * p[1];
    }
    // The surface's (u, v) is counter-clockwise about du × dv; the outward
    // normal is that, or its opposite when the face is not same-sense.
    Ok((area > 0.0) == face.same_sense)
}

/// `members` in the order the oriented cycle visits them.
fn walk_order(pieces: &[Piece], members: &[usize], flip: &[bool]) -> Vec<usize> {
    let oriented = |m: usize| if flip[m] { [pieces[m].ends[1], pieces[m].ends[0]] } else { pieces[m].ends };
    let mut order = vec![members[0]];
    while order.len() < members.len() {
        let last = oriented(*order.last().expect("non-empty"))[1];
        match members.iter().copied().find(|m| !order.contains(m) && oriented(*m)[0] == last) {
            Some(next) => order.push(next),
            None => break,
        }
    }
    order
}

/// Name each edge the split added after the geometry it lies on:
/// `{id}:G{gid}`, with `[n]` along the geometry when it is cut into several.
fn name_new_edges(solid: &mut BrepSolid, pieces: &[Piece], feature_id: &str, snap: f64) -> Result<(), String> {
    let mut count: HashMap<&str, usize> = HashMap::new();
    for piece in pieces {
        *count.entry(piece.gid.as_str()).or_default() += 1;
    }
    let mut seen: HashMap<&str, usize> = HashMap::new();
    for piece in pieces {
        let n = seen.entry(piece.gid.as_str()).or_default();
        let name = if count[piece.gid.as_str()] > 1 { format!("{feature_id}:G{}[{n}]", piece.gid) } else { format!("{feature_id}:G{}", piece.gid) };
        *n += 1;
        let [a, b] = piece.curve.domain()?;
        let middle = piece.curve.evaluate(0.5 * (a + b))?;
        for edge in &mut solid.edges {
            if edge.name.as_deref().is_some_and(|n| !n.contains('|')) {
                continue;
            }
            let (low, high) = (edge.t0.min(edge.t1), edge.t0.max(edge.t1));
            if let Ok(projection) = crate::project_point_to_curve(&edge.curve, middle) {
                if projection.distance <= snap && projection.u >= low - 1e-12 && projection.u <= high + 1e-12 {
                    edge.name = Some(name.clone());
                    break;
                }
            }
        }
    }
    Ok(())
}

/// Context-bar applicability ([`crate::feature_pipeline::context_offer`]): a
/// selected sketch or face.
pub fn context_applicable(probe: &crate::feature_pipeline::SelectionProbe) -> bool {
    probe.faces > 0
}

/// The form-visibility hook ([`crate::feature_pipeline::feature_hidden_params`]):
/// `keepPieces` is a marker, never drawn, so a form editing a Split Face saved
/// without it does not write it.
pub fn hidden_params(_values: &serde_json::Value) -> Vec<&'static str> {
    vec!["keepPieces"]
}

/// Whether this Split Face keeps its pieces apart through later booleans: its
/// `keepPieces` marker read RAW from the stored params, so one saved before
/// the marker existed (no key) keeps the old merge.
pub fn keeps_pieces(input_params: &serde_json::Value) -> bool {
    input_params.get("keepPieces").and_then(serde_json::Value::as_bool) == Some(true)
}

pub fn schema() -> serde_json::Value {
    serde_json::json!({
    "type": "SPF",
    "shortName": "SPF",
    "longName": "Split Face",
    "ribbonPath": "Home/Modeling/Split Face",
    "commandSize": "Compact",
    "displayBuilder": false,
    "inputParamsSchema": {
        "id": {
            "type": "string",
            "default_value": null,
            "hint": "unique identifier for the split face feature"
        },
        "sketch": {
            "type": "reference_selection",
            "selectionFilter": ["SKETCH"],
            "multiple": false,
            "default_value": null,
            "hint": "The sketch whose curves split the face. Draw it on the face to split (a sketch on a curved face is drawn on its unrolled chart). Open curves must run from edge to edge of the face or end on another curve; closed curves cut out an island"
        },
        "face": {
            "type": "reference_selection",
            "selectionFilter": ["FACE"],
            "timestampDependency": "parentSolid",
            "multiple": false,
            "default_value": null,
            "hint": "The face to split. Leave empty to split the one face the sketch's curves lie on"
        },
        "consumeProfileSketch": {
            "type": "boolean",
            "appliesWhen": { "field": "sketch", "empty": false },
            "default_value": true,
            "hint": "Hide the sketch once the face is split"
        },
        "keepPieces": {
            "type": "boolean",
            "label": "Keep pieces",
            "default_value": true,
            "hint": "Pieces this feature cuts keep their names and stay apart through later booleans that do not cut them. Never drawn: every new Split Face has it; one saved before the field existed has no value and its pieces merge back into one face as they did then (the names its later features picked keep resolving to the same faces)"
        }
    }
})
}

