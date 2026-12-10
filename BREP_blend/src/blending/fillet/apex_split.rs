//! A partly selected apex, built by splitting the body at a plane
//! (`BREP_FILLET_APEX_SPLIT`, default on; `=0` off).
//!
//! A cube sewn by four fill
//! surfaces to an upturned square pyramid. With Follow tangent on, each cube
//! edge grows into a chain: the cube edge, the free-form seam between two fill
//! faces, and a straight lateral edge of the pyramid that ends at the apex,
//! where four planes meet. All four chains build; three, two or one of them
//! refuse. The free-form seam has no exact cutter, so the selection goes to
//! the blend network, and the network closes no apex where some edges are
//! selected and some are not. With one chain the stripe's free end lies over
//! two faces (`end_face_none`); with three, three stripes meet around four
//! faces (`partial_corner_selection`). The exact cutter closes every such apex
//! (a bare pyramid with any of its lateral edges selected builds), but it
//! takes only straight and circular edges.
//!
//! So the body is cut at a plane across the straight edges near such a
//! vertex. The tip (every edge at the vertex straight, every face there a
//! plane, nothing else in it) is rounded by the cutter, and the rest by the
//! ladder as usual, where each chain now ends at the cut on a vertex of three
//! faces. The cut stands halfway along the shortest edge at the vertex,
//! measured along the plane's normal. Both pieces' walls are the same exact
//! cylinders across it, so the two rounded pieces are united and each wall
//! split by the plane is merged back into one face, as is each planar face.
//! The rescue declines, and the ladder goes on as before, unless the union
//! validates, leaves no face on the cut, holds one face per wall name the
//! pieces carried, and its volume is the two pieces' sum.
//!
//! It also declines unless each rounded piece's face on the cut is the plain
//! section (one edge with each face at the vertex and one with each picked
//! wall): at a radius whose apex closure reaches the cut, the split would not
//! be the round of the whole. One apex per selection only.
//!
//! It runs only where the whole group refused (not while the seam-ball stop
//! is armed), before the subset search, and only once per operation (the
//! pieces are rounded with it off); its caller counts the walls.
//! `BREP_APEX_SPLIT_CENSUS=<file>` appends one line per attempt that found an
//! apex.
use crate::analytic_surface::AnalyticSurface;
use crate::{BooleanOperation, BooleanOptions, BrepSolid, FaceRecord, Vec3};
use std::cell::Cell;

fn apex_split_on() -> bool {
    switch!(live "BREP_FILLET_APEX_SPLIT", true)
}

thread_local! {
    static ACTIVE: Cell<bool> = const { Cell::new(false) };
}

const CUT_NAME: &str = "fillet:apex_split:cut";
const NO_APEX: &str = "no partly selected straight planar apex";

/// One line per attempt to the file `BREP_APEX_SPLIT_CENSUS` names.
pub(super) fn census(outcome: &str, detail: &str) {
    if let Ok(path) = brep_geometry::env_read::var("BREP_APEX_SPLIT_CENSUS") {
        use std::io::Write;
        if let Ok(mut file) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
            let _ = writeln!(file, "apex_split {outcome}: {detail}");
        }
    }
}

/// One vertex the rescue cuts away: the cut plane is `n · p = n · origin`
/// with `n` pointing into the tip.
struct Apex {
    vertex: Vec3,
    /// Unit directions of the edges at the vertex, away from it, with their
    /// lengths and whether the selection holds them.
    edges: Vec<(u64, Vec3, f64)>,
    /// Unit normal of the cut, pointing from the cut toward the vertex.
    normal: Vec3,
    origin: Vec3,
}

impl Apex {
    /// How far past the cut, toward the vertex, `point` lies.
    fn height(&self, point: Vec3) -> f64 {
        point.sub(self.origin).dot(self.normal)
    }
}

fn faces(solid: &BrepSolid) -> impl Iterator<Item = &FaceRecord> {
    solid.shells.iter().flat_map(|shell| &shell.faces)
}

fn uses_edge(face: &FaceRecord, edge: u64) -> bool {
    face.loops.iter().flat_map(|l| &l.coedges).any(|coedge| coedge.edge_id == edge)
}

fn is_plane(face: &FaceRecord) -> bool {
    matches!(face.surface.analytic(), Some(AnalyticSurface::Plane { .. }))
}

/// The straight edge's far end, when every sample lies on its chord.
fn straight(edge: &super::EdgeRecord, scale: f64) -> Option<(Vec3, Vec3)> {
    let a = edge.curve.evaluate(edge.t0).ok()?;
    let b = edge.curve.evaluate(edge.t1).ok()?;
    let chord = b.sub(a);
    let length = chord.length();
    if length <= 1e-9 * scale {
        return None;
    }
    let dir = chord.scale(1.0 / length);
    let band = 1e-9 * scale;
    for index in 1..16 {
        let p = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * index as f64 / 16.0).ok()?;
        let d = p.sub(a);
        if d.sub(dir.scale(d.dot(dir))).length() > band {
            return None;
        }
    }
    Some((a, b))
}

/// The vertices the rescue cuts: four or more edges, every one straight, at
/// least one selected and one not, every face there a plane, and some
/// selected edge elsewhere (else the cutter answers the whole selection).
fn apexes(solid: &BrepSolid, selected: &[u64], scale: f64) -> Option<Vec<Apex>> {
    let mut found = Vec::new();
    for vertex in &solid.vertices {
        let incident: Vec<&super::EdgeRecord> = solid
            .edges
            .iter()
            .filter(|edge| !edge.degenerate && (edge.start_vertex_id == vertex.id || edge.end_vertex_id == vertex.id))
            .collect();
        if incident.len() < 4 {
            continue;
        }
        let chosen = incident.iter().filter(|edge| selected.contains(&edge.id)).count();
        if chosen == 0 || chosen == incident.len() {
            continue;
        }
        if !selected.iter().any(|id| incident.iter().all(|edge| edge.id != *id)) {
            continue;
        }
        let mut edges = Vec::with_capacity(incident.len());
        for edge in &incident {
            let Some((a, b)) = straight(edge, scale) else { break };
            let far = if edge.start_vertex_id == vertex.id { b } else { a };
            let away = far.sub(vertex.point);
            let length = away.length();
            edges.push((edge.id, away.scale(1.0 / length), length));
        }
        if edges.len() != incident.len() {
            continue;
        }
        if !faces(solid).filter(|face| incident.iter().any(|edge| uses_edge(face, edge.id))).all(is_plane) {
            continue;
        }
        let sum = edges.iter().fold(Vec3::new(0.0, 0.0, 0.0), |acc, (_, dir, _)| acc.add(*dir));
        let Ok(axis) = sum.normalized() else { continue };
        // Every edge leaves the vertex on the cut's far side, well inside a cone.
        if edges.iter().any(|(_, dir, _)| dir.dot(axis) < 0.2) {
            continue;
        }
        let depth = 0.5 * edges.iter().map(|(_, dir, length)| length * dir.dot(axis)).fold(f64::INFINITY, f64::min);
        found.push(Apex { vertex: vertex.point, edges, normal: axis.scale(-1.0), origin: vertex.point.add(axis.scale(depth)) });
    }
    (!found.is_empty()).then_some(found)
}

/// A box standing on the cut plane on the vertex's side, larger than the body.
fn half_space(apex: &Apex, size: f64) -> Option<BrepSolid> {
    let ez = apex.normal;
    let seed = if ez.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
    let ex = seed.sub(ez.scale(seed.dot(ez))).normalized().ok()?;
    let ey = ez.cross(ex);
    let o = apex.origin;
    let mut cube = crate::make_box_brep(Vec3::new(-0.5 * size, -0.5 * size, 0.0), size, size, size).ok()?;
    for face in cube.shells.iter_mut().flat_map(|shell| &mut shell.faces) {
        face.name = Some(CUT_NAME.to_string());
    }
    let transform = crate::AffineTransform::new([
        ex.x, ey.x, ez.x, o.x, //
        ex.y, ey.y, ez.y, o.y, //
        ex.z, ey.z, ez.z, o.z, //
        0.0, 0.0, 0.0, 1.0,
    ])
    .ok()?;
    crate::transform_brep(&cube, transform, false).ok()
}

/// The point on edge `edge` of `apex` at `distance` from the vertex.
fn along(apex: &Apex, edge: u64, distance: f64) -> Option<Vec3> {
    let (_, dir, _) = apex.edges.iter().find(|(id, _, _)| *id == edge)?;
    Some(apex.vertex.add(dir.scale(distance)))
}

/// The distance from the vertex at which `edge` crosses the cut.
fn crossing(apex: &Apex, edge: u64) -> Option<f64> {
    let (_, dir, _) = apex.edges.iter().find(|(id, _, _)| *id == edge)?;
    Some(apex.height(apex.vertex) / dir.dot(apex.normal.scale(-1.0)))
}

/// The rounded body, or `None` where the rescue declines.
pub(super) fn round_over(
    solid: &BrepSolid,
    edge_points: &[Vec3],
    edge_names: Option<&[String]>,
    radius: f64,
    name: Option<&str>,
) -> Option<BrepSolid> {
    if !apex_split_on() || ACTIVE.with(Cell::get) {
        return None;
    }
    let debug = brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok();
    let _timing = crate::blend::BlendTimer::start("timing.apex_split_ms");
    struct Reset;
    impl Drop for Reset {
        fn drop(&mut self) {
            ACTIVE.with(|active| active.set(false));
        }
    }
    ACTIVE.with(|active| active.set(true));
    let _reset = Reset;
    let outcome = split_round(solid, edge_points, edge_names, radius, name);
    match outcome {
        Ok(body) => {
            crate::blend::record_count("count.fillet.apex_split", 1);
            census("built", &format!("{} picks, r {radius}", edge_points.len()));
            Some(body)
        }
        Err(why) => {
            if debug {
                eprintln!("apex split declined: {why}");
            }
            if why != NO_APEX {
                census("declined", &why);
            }
            None
        }
    }
}

fn split_round(
    solid: &BrepSolid,
    edge_points: &[Vec3],
    edge_names: Option<&[String]>,
    radius: f64,
    name: Option<&str>,
) -> Result<BrepSolid, String> {
    let scale = 1.0 + crate::solid_scale(solid);
    let selected: Vec<u64> = edge_points
        .iter()
        .map(|point| super::edges::resolve_edge_by_point(solid, *point).map_err(|error| error.message))
        .collect::<Result<_, _>>()?;
    let apexes = apexes(solid, &selected, scale).ok_or(NO_APEX)?;
    // One apex: a selection with several is not exercised, and is left to
    // the ladder.
    if apexes.len() != 1 {
        return Err(format!("{} partly selected apexes, not one", apexes.len()));
    }
    let size = 8.0 * scale;
    let options = BooleanOptions::default();
    let band = 1e-6 * scale;
    let mut lower = solid.clone();
    let mut lower_points: Vec<Vec3> = edge_points.to_vec();
    let mut tips: Vec<(BrepSolid, Vec<Vec3>, Option<Vec<String>>)> = Vec::new();
    for apex in &apexes {
        let cut = half_space(apex, size).ok_or("the cut box could not be built")?;
        let tip = crate::boolean_operation(solid, &cut, BooleanOperation::Intersect, &options).map_err(|error| format!("tip: {}", error.message))?;
        // The tip holds the faces at the vertex and the cut, nothing else.
        let at_vertex = faces(solid).filter(|face| apex.edges.iter().any(|(edge, _, _)| uses_edge(face, *edge))).count();
        let cut_faces = faces(&tip).filter(|face| face.name.as_deref() == Some(CUT_NAME)).count();
        if faces(&tip).count() != at_vertex + 1 || cut_faces != 1 || tip.shells.len() != 1 {
            return Err(format!("the tip holds {} faces ({cut_faces} on the cut), not the {at_vertex} at the vertex and the cut", faces(&tip).count()));
        }
        lower = crate::boolean_operation(&lower, &cut, BooleanOperation::Subtract, &options).map_err(|error| format!("lower: {}", error.message))?;
        let mut points = Vec::new();
        let mut names = Vec::new();
        for (index, point) in edge_points.iter().enumerate() {
            let edge = selected[index];
            if apex.edges.iter().any(|(id, _, _)| *id == edge) {
                let cross = crossing(apex, edge).ok_or("an edge at the vertex was lost")?;
                let (_, _, length) = apex.edges.iter().find(|(id, _, _)| *id == edge).ok_or("an edge at the vertex was lost")?;
                points.push(along(apex, edge, 0.5 * cross).ok_or("an edge at the vertex was lost")?);
                lower_points[index] = along(apex, edge, 0.5 * (cross + length)).ok_or("an edge at the vertex was lost")?;
                if let Some(all) = edge_names {
                    names.push(all[index].clone());
                }
            } else if apex.height(*point) > -band {
                return Err("a selected edge away from the vertex reaches the tip".into());
            }
        }
        tips.push((tip, points, edge_names.map(|_| names)));
    }
    let round = |body: &BrepSolid, points: &[Vec3], names: Option<&[String]>| {
        super::edges::fillet_edges_on_supports(body, points, names, radius, false, name, true).map_err(|error| error.message)
    };
    let apex = &apexes[0];
    let at_vertex: Vec<String> = faces(solid)
        .filter(|face| apex.edges.iter().any(|(edge, _, _)| uses_edge(face, *edge)))
        .map(|face| face.name.clone().unwrap_or_default())
        .collect();
    let picked_here = selected.iter().filter(|edge| apex.edges.iter().any(|(id, _, _)| id == *edge)).count();
    let lower_round = round(&lower, &lower_points, edge_names).map_err(|why| format!("the body below the cut refused: {why}"))?;
    clean_section(&lower_round, &at_vertex, picked_here).map_err(|why| format!("below the cut: {why}"))?;
    let mut pieces = vec![lower_round];
    for (tip, points, names) in &tips {
        let rounded = round(tip, points, names.as_deref()).map_err(|why| format!("the tip refused: {why}"))?;
        clean_section(&rounded, &at_vertex, picked_here).map_err(|why| format!("in the tip: {why}"))?;
        pieces.push(rounded);
    }
    let volume = |body: &BrepSolid| crate::solid_mass_properties(body).map(|props| props.volume);
    let expected: f64 = pieces.iter().map(volume).collect::<Result<Vec<_>, _>>()?.iter().sum();
    let mut united = pieces[0].clone();
    for piece in &pieces[1..] {
        united = crate::boolean_operation(&united, piece, BooleanOperation::Union, &options).map_err(|error| format!("union: {}", error.message))?;
    }
    if faces(&united).any(|face| face.name.as_deref() == Some(CUT_NAME)) {
        return Err("a face on the cut survived the union".into());
    }
    // Each wall the cut split is one face again.
    let walls: Vec<u64> = faces(&united)
        .filter(|face| {
            let Some(face_name) = face.name.as_deref() else { return false };
            faces(&united).filter(|other| other.name.as_deref() == Some(face_name)).count() > 1
        })
        .map(|face| face.id)
        .collect();
    if !walls.is_empty() {
        united = crate::merge_faces_within(&united, 1e-7 * scale, &walls).map_err(|error| format!("merge: {}", error.message))?.0;
    }
    // No name is carried by more faces than one piece carried it by.
    let count = |body: &BrepSolid, face_name: &str| faces(body).filter(|face| face.name.as_deref() == Some(face_name)).count();
    for face in faces(&united) {
        let Some(face_name) = face.name.as_deref() else { continue };
        let most = pieces.iter().map(|piece| count(piece, face_name)).max().unwrap_or(0);
        if count(&united, face_name) > most.max(1) {
            return Err(format!("face name {face_name} is carried by {} faces after the merge", count(&united, face_name)));
        }
    }
    let issues = united.validate();
    if !issues.is_empty() {
        return Err(format!("the united body does not validate: {issues:?}"));
    }
    let got = volume(&united)?;
    if (got - expected).abs() > 1e-9 * expected.abs().max(1.0) {
        return Err(format!("the united body's volume {got} is not the pieces' {expected}"));
    }
    Ok(united)
}

/// The rounded piece's face on the cut is the section the round leaves there
/// and nothing else: one loop, one edge with each face at the vertex and one
/// with each picked wall, every neighbour a different face. A corner, cap or
/// second piece of a wall reaching the cut means the apex's own closure ran
/// into it (a radius too large for the cut), and the rescue declines.
fn clean_section(piece: &BrepSolid, at_vertex: &[String], picked: usize) -> Result<(), String> {
    let on_cut: Vec<&FaceRecord> = faces(piece).filter(|face| face.name.as_deref() == Some(CUT_NAME)).collect();
    let [cut] = on_cut[..] else {
        return Err(format!("{} faces on the cut", on_cut.len()));
    };
    if cut.loops.len() != 1 {
        return Err(format!("the cut face has {} loops", cut.loops.len()));
    }
    let mut neighbours: Vec<&FaceRecord> = Vec::new();
    for coedge in &cut.loops[0].coedges {
        let other = faces(piece).find(|face| face.id != cut.id && uses_edge(face, coedge.edge_id)).ok_or("an edge of the cut face has no neighbour")?;
        if neighbours.iter().any(|face| face.id == other.id) {
            return Err(format!("face {:?} meets the cut twice", other.name));
        }
        neighbours.push(other);
    }
    let sides = neighbours.iter().filter(|face| at_vertex.iter().any(|name| face.name.as_deref() == Some(name.as_str()))).count();
    if sides != at_vertex.len() || neighbours.len() != at_vertex.len() + picked {
        return Err(format!(
            "the cut meets {} faces ({sides} of the {} at the vertex), not those and {picked} walls",
            neighbours.len(),
            at_vertex.len()
        ));
    }
    Ok(())
}
