//! MIXED-END PADS: a picked concave edge that meets ONE picked convex edge at a corner at one of its ends, whatever
//! stands at the other (a corner of three picked edges, a free end, another such corner), and concave edges with no
//! such corner beside it.
//!
//! The open-pad composition (`open_pad_composition`) builds that corner where EVERY concave edge has one at BOTH ends:
//! the convex rounds first, then each pad run on along the curve its neighbour's round cuts into the boss. This
//! composition takes the selections it declines, with two differences:
//!
//! * the convex edges of the first stage are chosen by [`first_stage`], a rule on the body alone, never on the order
//!   of the picks;
//! * both stages are the NETWORK's, called by edge id at the asked radius ([`by_network`]): no ladder, no cutter, no
//!   other radius stands behind it; and every new join is proved on the finished faces ([`check_join`]). On any doubt
//!   it declines, takes back its notes, and the caller goes on as if it had not been asked.
//!
//! Here the convex round always comes first, as in the open pad. The runout composition rounds the concave edges first,
//! and the two orders leave different bodies at the same corner. Its class ([`runouts_own`]) is therefore declined here
//! whether it builds it or refuses it.
//!
//! [`proved`] is both stages and their proof without that border. The corner order ([`super::corner_order`]) calls it for
//! the runout's class, with the corner of one convex and TWO concave edges.
//!
//! Reports: the keyway of 2026-10-13 (three flat caps), the sprocket of the same day (its spoke and
//! hub corners).
use super::edges::{concave_first_network_stage, corner_face_name, per_edge_name, runout_class};
use super::*;
use crate::topology::{BrepSolid, CoedgeRecord, EdgeRecord, FaceRecord};

/// `BREP_FILLET_MIXED_END_PADS` (default off until its promotion).
pub(super) fn enabled() -> bool {
    crate::switch!(live "BREP_FILLET_MIXED_END_PADS", false)
}

/// Stations read inside each piece of a join.
const JOIN_STATIONS: usize = 9;
/// Halvings of the radius of a tapering round's ball: below the last bit of any radius.
const BALL_HALVINGS: usize = 60;
/// How far a ball's gap, its contact on the boss and its arc's middle may miss, as a share of the asked radius. Not the
/// trims' tolerance: that is 4e-3 on a part of 10, wider than the thin end of a tapering round (a ball of 0.006 r at
/// the last station), where the contacts of genuine rounds are met to 6e-8.
const BALL_TOLERANCE: f64 = 1e-5;
/// A ball's arc is read only where its height over its chord is this many tolerances: below that its two contacts and
/// its middle are one point to the check, and prove no round.
const ARC_RESOLVED: f64 = 4.0;
/// Two faces are tangent along a join where their normals' cosine reaches this (0.26 degrees: both are fits).
const JOIN_TANGENT: f64 = 1.0 - 1e-5;

fn declined(message: impl Into<String>) -> KernelRefusal {
    KernelRefusal::unsupported(KernelStage::Classify, "mixed_end_pads", message.into())
}

/// Whose selection [`proved`] builds.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum Rule {
    /// This composition's: one concave edge at every corner.
    Pads,
    /// The corner order's: one or two, and the seams across the inner rounds are read too.
    CornerOrder,
}

/// A corner of one picked convex edge and one picked concave edge, or two that share the face `boss` and each lie on one
/// of the convex edge's own faces.
#[derive(Clone, Copy, Debug)]
struct Corner {
    vertex: u64,
    /// Indices into the selection.
    concave: usize,
    convex: usize,
    /// The face both edges lie on (planar where the concave edge is alone), and the concave edge's other face.
    floor: u64,
    boss: u64,
    /// The second concave edge, and the face it shares with the convex one.
    second: Option<(usize, u64)>,
}

/// One new join, named before the second stage and proved after it.
#[derive(Clone, Debug)]
pub(super) struct Join {
    pub(super) pad: String,
    /// The second concave edge's round, where the rail then stops.
    pub(super) mate: Option<String>,
    wall: String,
    pub(super) run_on: String,
    floor: u64,
    pub(super) boss: u64,
    radius: f64,
    /// The convex round's own edges on the first stage's body: with the floor, where the join starts, and with the
    /// faces that stand at the far end of the cut curve, where it stops.
    start: Vec<(u64, EdgeRecord)>,
    stop: Vec<(u64, EdgeRecord)>,
}

/// Which convex edges are rounded first.
///
/// `ends` are the end vertices of every picked edge, `convex` its kind, `corners` the (convex) edge of each corner.
/// Convex edges that meet at a vertex with no picked concave edge belong together. The first stage takes the whole
/// group of every corner's edge, so that the group's own corners are built by one network (a hub's edges with its
/// spokes'), unless the group reaches a vertex where a concave edge and more than one other picked edge meet: that
/// corner is built whole in the second stage, and of such a group only the corners' own edges go first.
fn first_stage(ends: &[[u64; 2]], convex: &[bool], corners: &[(u64, usize)]) -> Vec<bool> {
    let at = |vertex: u64| (0..ends.len()).filter(move |&index| ends[index].contains(&vertex));
    let concave_at = |vertex: u64| at(vertex).any(|index| !convex[index]);
    let mut first = vec![false; ends.len()];
    for &(_, seed) in corners {
        let mut group = vec![seed];
        let mut next = 0;
        let mut whole = true;
        while next < group.len() {
            for vertex in ends[group[next]] {
                if concave_at(vertex) {
                    whole &= corners.iter().any(|(corner, _)| *corner == vertex);
                    continue;
                }
                for index in at(vertex) {
                    if !group.contains(&index) {
                        group.push(index);
                    }
                }
            }
            next += 1;
        }
        first[seed] = true;
        if whole {
            group.into_iter().for_each(|index| first[index] = true);
        }
    }
    first
}

/// `ids` rounded by the network alone, one connected run of edges after the other in the body's own order, each on the
/// body the ones before it left. Every edge is taken by its id, between the two faces it lies on in `solid`.
fn by_network(stage: &str, solid: &BrepSolid, ids: &[u64], names: &[String], base: &str, radius: f64) -> Result<BrepSolid, KernelRefusal> {
    let mut left: Vec<usize> = (0..ids.len()).collect();
    left.sort_by_key(|index| ids[*index]);
    let mut body = solid.clone();
    while !left.is_empty() {
        let mut run = vec![left.remove(0)];
        let mut next = 0;
        while next < run.len() {
            let ends = ends_of(solid, ids[run[next]])?;
            let mut k = 0;
            while k < left.len() {
                if ends_of(solid, ids[left[k]])?.iter().any(|vertex| ends.contains(vertex)) {
                    run.push(left.remove(k));
                } else {
                    k += 1;
                }
            }
            next += 1;
        }
        run.sort_by_key(|index| ids[*index]);
        let run_ids: Vec<u64> = run.iter().map(|index| ids[*index]).collect();
        for id in &run_ids {
            if faces_of(&body, *id) != faces_of(solid, *id) {
                return Err(declined(format!("{stage}: edge {id} left its faces")));
            }
        }
        let run_names: Vec<String> = run.iter().map(|index| names[*index].clone()).collect();
        let labels: Vec<Option<String>> = run_names.iter().cloned().map(Some).collect();
        let corner_name = |adjacent: &[usize]| corner_face_name(Some(&run_names), Some(base), adjacent);
        body = concave_first_network_stage(&body, &run_ids, &labels, &corner_name, radius, true)
            .ok_or_else(|| declined(format!("{stage}: the network does not build edges {run_ids:?}")))?;
    }
    Ok(body)
}

pub(super) fn ends_of(solid: &BrepSolid, id: u64) -> Result<[u64; 2], KernelRefusal> {
    let edge = solid.edges.iter().find(|edge| edge.id == id).ok_or_else(|| declined(format!("edge {id} is missing")))?;
    Ok([edge.start_vertex_id, edge.end_vertex_id])
}

pub(super) fn faces(solid: &BrepSolid) -> impl Iterator<Item = &FaceRecord> {
    solid.shells.iter().flat_map(|shell| &shell.faces)
}

pub(super) fn coedge_of(face: &FaceRecord, edge: u64) -> Option<&CoedgeRecord> {
    face.loops.iter().flat_map(|l| &l.coedges).find(|coedge| coedge.edge_id == edge)
}

fn faces_of(solid: &BrepSolid, edge: u64) -> Vec<u64> {
    let mut ids: Vec<u64> = faces(solid).filter(|face| coedge_of(face, edge).is_some()).map(|face| face.id).collect();
    ids.sort_unstable();
    ids
}

fn corners_of(
    solid: &BrepSolid,
    selected_ids: &[u64],
    radius: f64,
    corners: &[crate::blend::MixedCorner],
    rule: Rule,
) -> Result<Vec<Corner>, KernelRefusal> {
    let mates = crate::blend::selection_mates(solid, selected_ids, radius).map_err(|error| declined(error.to_string()))?;
    let mut found = Vec::new();
    for corner in corners {
        if let (Rule::CornerOrder, &[convex], &[one, two]) = (rule, corner.convex.as_slice(), corner.concave.as_slice()) {
            // The one face of a concave edge on the convex edge, and the other one.
            let sides = |concave: usize| -> Option<(u64, u64)> {
                let [a, b] = mates[concave].1.map(|face| face.id);
                let on = mates[convex].1.map(|face| face.id);
                match (on.contains(&a), on.contains(&b)) {
                    (true, false) => Some((a, b)),
                    (false, true) => Some((b, a)),
                    _ => None,
                }
            };
            let (Some((floor, boss)), Some((other, common))) = (sides(one), sides(two)) else {
                return Err(declined(format!("a concave edge at vertex {} does not share one face with the convex edge", corner.vertex)));
            };
            if boss != common || floor == other {
                return Err(declined(format!("the two concave edges at vertex {} have no one face of their own", corner.vertex)));
            }
            found.push(Corner { vertex: corner.vertex, concave: one, convex, floor, boss, second: Some((two, other)) });
            continue;
        }
        let (&[convex], &[concave]) = (corner.convex.as_slice(), corner.concave.as_slice()) else {
            return Err(declined("a mixed corner of more than one convex and one concave edge"));
        };
        let own = mates[concave].1;
        let Some(side) = own.iter().position(|face| mates[convex].1.iter().any(|other| other.id == face.id)) else {
            return Err(declined(format!("the edges at vertex {} share no face", corner.vertex)));
        };
        if !matches!(own[side].surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })) {
            return Err(declined(format!("the face the edges share at vertex {} is not planar", corner.vertex)));
        }
        found.push(Corner { vertex: corner.vertex, concave, convex, floor: own[side].id, boss: own[1 - side].id, second: None });
    }
    Ok(found)
}

/// `action`'s body; or its decline, with everything it recorded about itself taken back: what the caller builds
/// instead carries its own messages only.
pub(super) fn attempt<T>(action: impl FnOnce() -> Result<T, KernelRefusal>) -> Result<T, KernelRefusal> {
    let (notes, approximations) = (crate::blend::blend_notes_mark(), crate::blend::blend_approximations_mark());
    let wrapping = crate::blend::network::wrap_state();
    let result = super::analyze::with_own_rollover_only(action);
    if result.is_err() {
        crate::blend::blend_notes_truncate(notes);
        crate::blend::blend_approximations_truncate(approximations);
        crate::blend::network::restore_wrap_state(wrapping);
    }
    result
}

/// Whether the selection is the runout composition's by its shape: its class, and no two convex edges that meet (it
/// builds none of those).
pub(super) fn runouts_own(
    solid: &BrepSolid,
    selected_ids: &[u64],
    edge_points: &[Vec3],
    radius: f64,
    corners: &[crate::blend::MixedCorner],
) -> Result<bool, KernelRefusal> {
    let convexity = crate::blend::selection_convexity(solid, selected_ids, radius).ok_or_else(|| declined("the convexity could not be read"))?;
    let Ok((convex, _)) = runout_class(selected_ids, edge_points, None, None, &convexity, corners) else {
        return Ok(false);
    };
    let mut ends = Vec::new();
    for index in convex {
        ends.extend(ends_of(solid, selected_ids[index])?);
    }
    ends.sort_unstable();
    Ok(ends.windows(2).all(|pair| pair[0] != pair[1]))
}

/// The selection in its two stages, or a decline (`mixed_end_pads`).
pub(super) fn compose(
    solid: &BrepSolid,
    selected_ids: &[u64],
    edge_points: &[Vec3],
    edge_names: Option<&[String]>,
    radius: f64,
    name: Option<&str>,
    corners: &[crate::blend::MixedCorner],
) -> Result<BrepSolid, KernelRefusal> {
    if runouts_own(solid, selected_ids, edge_points, radius, corners)? {
        return Err(declined("every convex edge ends in concave ones: the runout's class, which rounds those first"));
    }
    proved(solid, selected_ids, edge_points, edge_names, radius, name, corners, Rule::Pads)
}

/// Both stages, the proof of their joins, and what the ladder asks of a body.
#[allow(clippy::too_many_arguments)]
pub(super) fn proved(
    solid: &BrepSolid,
    selected_ids: &[u64],
    edge_points: &[Vec3],
    edge_names: Option<&[String]>,
    radius: f64,
    name: Option<&str>,
    corners: &[crate::blend::MixedCorner],
    rule: Rule,
) -> Result<BrepSolid, KernelRefusal> {
    let both = || stages(solid, selected_ids, edge_points, edge_names, radius, name, corners, rule);
    let (stage1, built, joins) = match rule {
        Rule::Pads => both()?,
        // A round that would thin out is the reason given, also where a stage is refused for another one after it.
        Rule::CornerOrder => {
            let (staged, tapers) = crate::blend::taper_runout::with_planned_tapers(both);
            super::corner_order::thins_out(&tapers)?;
            staged?
        }
    };
    for join in &joins {
        let ends = check_join(&stage1, &built, join)?;
        if rule == Rule::CornerOrder {
            super::corner_order::check_cross_seams(&built, join, ends)?;
        }
    }
    // What the ladder asks of a body it hands up, read against the body that was picked on.
    let entry = "fillet_edges";
    let mut built = built;
    super::analyze::drop_flush_end_faces(&mut built, solid);
    check_loop_self_crossings(&built, entry)?;
    check_blend_wall_loops(&built, entry)?;
    super::analyze::check_closure(&built, solid, entry)?;
    super::analyze::check_face_senses(&built, solid, entry)?;
    super::analyze::check_loop_nesting(&built, solid, entry)?;
    crate::soundness::census::profile_operation(&built, &[solid], None, entry);
    crate::accept_sound(built, entry)
}

/// Both stages' bodies and the joins the second one owes.
#[allow(clippy::too_many_arguments)]
pub(super) fn stages(
    solid: &BrepSolid,
    selected_ids: &[u64],
    edge_points: &[Vec3],
    edge_names: Option<&[String]>,
    radius: f64,
    name: Option<&str>,
    corners: &[crate::blend::MixedCorner],
    rule: Rule,
) -> Result<(BrepSolid, BrepSolid, Vec<Join>), KernelRefusal> {
    if brep_geometry::env_read::var("BREP_NO_NETWORK").is_ok() || corners.is_empty() {
        return Err(declined("no network, or no mixed corner"));
    }
    let convex = crate::blend::selection_convexity(solid, selected_ids, radius).ok_or_else(|| declined("the convexity could not be read"))?;
    let corners = corners_of(solid, selected_ids, radius, corners, rule)?;
    let edge_of = |body: &BrepSolid, id: u64| body.edges.iter().find(|edge| edge.id == id).cloned();
    let picked: Vec<EdgeRecord> =
        selected_ids.iter().map(|id| edge_of(solid, *id).ok_or_else(|| declined("a picked edge is missing"))).collect::<Result<_, _>>()?;
    let ends: Vec<[u64; 2]> = picked.iter().map(|edge| [edge.start_vertex_id, edge.end_vertex_id]).collect();
    let seeds: Vec<(u64, usize)> = corners.iter().map(|corner| (corner.vertex, corner.convex)).collect();
    let first = first_stage(&ends, &convex, &seeds);

    let base = name.unwrap_or("FILLET:MIXED_END");
    let named = |index: usize| per_edge_name(edge_names, name, index).map(str::to_owned).unwrap_or_else(|| format!("{base}:WALL:{}", selected_ids[index]));
    let bare = |index: usize| named(index).strip_prefix(&format!("{base}:")).map(str::to_owned).unwrap_or_else(|| named(index));
    // The body's own order, never the picks'.
    let mut order: Vec<usize> = (0..selected_ids.len()).collect();
    order.sort_by_key(|index| selected_ids[*index]);

    let early: Vec<usize> = order.iter().copied().filter(|index| first[*index]).collect();
    let ids: Vec<u64> = early.iter().map(|index| selected_ids[*index]).collect();
    let names: Vec<String> = early.iter().map(|index| named(*index)).collect();
    let stage1 = by_network("the convex rounds", solid, &ids, &names, base, radius)?;

    // Every later pick is found again by identity, and still lies on the two faces it was picked between.
    let (mut ids, mut names) = (Vec::new(), Vec::new());
    for index in order.into_iter().filter(|index| !first[*index]) {
        let id = selected_ids[index];
        let edge = edge_of(&stage1, id).ok_or_else(|| declined(format!("edge {id} is gone after the first stage")))?;
        if faces_of(&stage1, id) != faces_of(solid, id) {
            return Err(declined(format!("edge {id} left its faces in the first stage")));
        }
        let middle = edge.curve.evaluate(0.5 * (edge.t0 + edge.t1)).or_refuse(KernelStage::Collect, "pick_midpoint")?;
        super::picked_rim::still_whole(solid, edge_points[index], &stage1, middle, "fillet_edges")?;
        ids.push(id);
        names.push(named(index));
    }
    // The one cut curve of each corner: from the pad's end there, on the pad's own boss, along that corner's round.
    let mut joins: Vec<Join> = Vec::new();
    let mut cuts: Vec<u64> = Vec::new();
    for corner in &corners {
        let pad = edge_of(&stage1, selected_ids[corner.concave]).ok_or_else(|| declined("a pad's edge is gone"))?;
        let vertex = if picked[corner.concave].start_vertex_id == corner.vertex { pad.start_vertex_id } else { pad.end_vertex_id };
        let wall = named(corner.convex);
        let mut walls = faces(&stage1).filter(|face| face.name.as_deref() == Some(wall.as_str()));
        let (Some(wall_face), None) = (walls.next(), walls.next()) else {
            return Err(declined(format!("`{wall}` is not one face after the first stage")));
        };
        let boss = faces(&stage1).find(|face| face.id == corner.boss).ok_or_else(|| declined("the boss is gone"))?;
        let here: Vec<&EdgeRecord> = stage1
            .edges
            .iter()
            .filter(|edge| !edge.degenerate && edge.id != pad.id && (edge.start_vertex_id == vertex) != (edge.end_vertex_id == vertex))
            .filter(|edge| coedge_of(boss, edge.id).is_some() && coedge_of(wall_face, edge.id).is_some())
            .collect();
        let [cut] = here[..] else {
            return Err(declined(format!("{} cut curves at vertex {vertex}", here.len())));
        };
        if cuts.contains(&cut.id) {
            return Err(declined(format!("two pads run on along edge {}", cut.id)));
        }
        cuts.push(cut.id);
        let far = if cut.start_vertex_id == vertex { cut.end_vertex_id } else { cut.start_vertex_id };
        // Two concave edges: a new edge from the end of the one to the end of the other, each end known by its own edge.
        if let Some((second, _)) = corner.second {
            let other = edge_of(&stage1, selected_ids[second]).ok_or_else(|| declined("a concave edge is gone"))?;
            let end = if picked[second].start_vertex_id == corner.vertex { other.start_vertex_id } else { other.end_vertex_id };
            if far != end || end == vertex || solid.edges.iter().any(|edge| edge.id == cut.id) {
                return Err(declined(format!("the convex round's edge {} does not join the two concave edges at vertex {}", cut.id, corner.vertex)));
            }
        }
        // The round's bounded edges with one kind of face: the floor, or one that stands at the cut's far end.
        let borders = |stands: &dyn Fn(u64) -> bool| -> Vec<(u64, EdgeRecord)> {
            stage1
                .edges
                .iter()
                .filter(|edge| !edge.degenerate && edge.id != cut.id && coedge_of(wall_face, edge.id).is_some())
                .filter_map(|edge| Some((faces_of(&stage1, edge.id).into_iter().find(|id| *id != wall_face.id && *id != boss.id && stands(*id))?, edge.clone())))
                .collect()
        };
        let at_far = |id: u64| {
            let face = faces(&stage1).find(|face| face.id == id);
            stage1.edges.iter().any(|edge| (edge.start_vertex_id == far || edge.end_vertex_id == far) && face.is_some_and(|face| coedge_of(face, edge.id).is_some()))
        };
        let start = borders(&|id| id == corner.floor);
        let stop = match corner.second {
            Some((_, floor)) => borders(&|id| id == floor),
            None => borders(&|id| id != corner.floor && at_far(id)),
        };
        // Between two concave rounds it is the corner's face, by the name the rounded boss gives it.
        let run_on = match corner.second {
            Some((second, _)) => {
                let names: Vec<String> = (0..selected_ids.len()).map(named).collect();
                corner_face_name(Some(&names), Some(base), &[corner.concave, second, corner.convex]).ok_or_else(|| declined("no name for the corner"))?
            }
            None => format!("{base}:RUNOUT:{}+{}", bare(corner.concave), bare(corner.convex)),
        };
        ids.push(cut.id);
        names.push(run_on.clone());
        joins.push(Join {
            pad: named(corner.concave),
            mate: corner.second.map(|(second, _)| named(second)),
            wall,
            run_on,
            floor: corner.floor,
            boss: corner.boss,
            radius,
            start,
            stop,
        });
    }
    let built = by_network("the pads and the rest", &stage1, &ids, &names, base, radius)?;
    Ok((stage1, built, joins))
}

/// A face's outward normal at the foot of `point`, and the foot's distance.
fn outward(face: &FaceRecord, point: Vec3) -> Result<(Vec3, f64), KernelRefusal> {
    let foot = crate::project_point_to_surface(&face.surface, point).or_refuse(KernelStage::Validate, "join_foot")?;
    let normal = face.surface.normal(foot.u, foot.v).or_refuse(KernelStage::Validate, "join_normal")?;
    Ok((if face.same_sense { normal } else { normal.scale(-1.0) }, foot.distance))
}

/// The proof of one join on the finished body: the run-on round and the convex round share one unbroken rail. It starts
/// on the convex round's bounded edge with the floor, at the pad's round, and stops on the convex round's bounded edge
/// with a face that stands at the far end of the cut; at both ends that face itself comes to the point. Every piece is
/// used once by each face, in opposite directions, and is proved station by station ([`check_piece`]). With a second
/// concave edge the rail is of full width and stops at that edge's round. The answer is the rail's two end vertices.
pub(super) fn check_join(stage1: &BrepSolid, built: &BrepSolid, join: &Join) -> Result<[u64; 2], KernelRefusal> {
    let fail = |what: String| declined(format!("the join of `{}` and `{}` is not proved: {what}", join.run_on, join.wall));
    let tolerance = crate::KernelTolerances::for_solid(built, 1e-7).pcurve_consistency;
    let one = |name: &str| {
        let mut found = faces(built).filter(|face| face.name.as_deref() == Some(name));
        match (found.next(), found.next()) {
            (Some(face), None) => Ok(face),
            _ => Err(fail(format!("`{name}` is not one face"))),
        }
    };
    let (wall, pad) = (one(&join.wall)?, one(&join.pad)?);
    let boss = faces(stage1).find(|face| face.id == join.boss).ok_or_else(|| fail("the boss is missing".into()))?;
    // The pieces by name only to find them; what they are is read off their surfaces.
    let taper = format!("{}:TAPER", join.run_on);
    let mate = join.mate.as_deref().map(one).transpose()?;
    let mut pieces: Vec<(&EdgeRecord, &FaceRecord, bool)> = Vec::new();
    for face in faces(built) {
        let tapered = face.name.as_deref() == Some(taper.as_str());
        if !tapered && face.name.as_deref() != Some(join.run_on.as_str()) {
            continue;
        }
        for edge in built.edges.iter().filter(|edge| !edge.degenerate) {
            if coedge_of(face, edge.id).is_some() && coedge_of(wall, edge.id).is_some() {
                if tapered && mate.is_some() {
                    return Err(fail("it tapers between two concave rounds".into()));
                }
                pieces.push((edge, face, tapered));
            }
        }
    }
    let comes_to = |face: &FaceRecord, vertex: u64| built.edges.iter().any(|edge| (edge.start_vertex_id == vertex || edge.end_vertex_id == vertex) && coedge_of(face, edge.id).is_some());
    // The bounded edge the point lies on, whose other face really comes to the vertex in the finished body.
    let contact = |vertex: u64, borders: &[(u64, EdgeRecord)]| -> Result<bool, KernelRefusal> {
        let point = crate::blend::runout::vertex_point(built, vertex)?;
        for (id, border) in borders {
            if faces(built).any(|face| face.id == *id && comes_to(face, vertex)) && off_bounded(border, point)? <= tolerance {
                return Ok(true);
            }
        }
        Ok(false)
    };
    let mut starts: Vec<u64> = pieces.iter().flat_map(|(edge, ..)| [edge.start_vertex_id, edge.end_vertex_id]).filter(|id| comes_to(pad, *id)).collect();
    starts.sort_unstable();
    starts.dedup();
    let [start] = starts[..] else {
        return Err(fail(format!("it meets the pad's round at {} points", starts.len())));
    };
    if !contact(start, &join.start)? {
        return Err(fail("it does not start on the round's edge with the floor".into()));
    }
    let (mut vertex, mut left) = (start, pieces);
    while !left.is_empty() {
        let next: Vec<usize> = (0..left.len()).filter(|&k| left[k].0.start_vertex_id == vertex || left[k].0.end_vertex_id == vertex).collect();
        let [k] = next[..] else {
            return Err(fail(format!("its rail has {} ways on at vertex {vertex}", next.len())));
        };
        let (edge, face, tapered) = left.swap_remove(k);
        check_piece(edge, face, wall, boss, join.radius, tapered, tolerance).map_err(|error| fail(error.to_string()))?;
        vertex = if edge.start_vertex_id == vertex { edge.end_vertex_id } else { edge.start_vertex_id };
    }
    if vertex == start || !contact(vertex, &join.stop)? {
        let end = crate::blend::runout::vertex_point(built, vertex)?;
        return Err(fail(format!("its rail does not stop at a face, at ({:.4}, {:.4}, {:.4})", end.x, end.y, end.z)));
    }
    if mate.is_some_and(|mate| !comes_to(mate, vertex)) {
        return Err(fail("its rail does not stop at the second concave round".into()));
    }
    Ok([start, vertex])
}

/// How far `point` stands off `edge` between its two ends.
fn off_bounded(edge: &EdgeRecord, point: Vec3) -> Result<f64, KernelRefusal> {
    let at = |t: f64| edge.curve.evaluate(t).or_refuse(KernelStage::Validate, "join_border");
    let ends = at(edge.t0)?.sub(point).length().min(at(edge.t1)?.sub(point).length());
    let foot = crate::project_point_to_curve(&edge.curve, point).or_refuse(KernelStage::Validate, "join_border")?;
    let inside = foot.u >= edge.t0.min(edge.t1) && foot.u <= edge.t0.max(edge.t1);
    Ok(if inside { ends.min(foot.distance) } else { ends })
}

/// A ball between the convex round and the boss: its radius, and its arc from one contact to the other.
struct Ball {
    size: f64,
    on_boss: Vec3,
    middle: Vec3,
}

/// The ball that rests on the convex round at `point` (normal `normal`) and touches the boss from its outer side, no
/// larger than `radius`. The gap falls steadily as the ball grows, so halving finds the one. `None` where there is no
/// such ball, where it does not touch the boss at the very foot that is its contact, or where its arc is not resolved
/// ([`ARC_RESOLVED`]): two contacts at one point, or straight across the ball, leave no arc to read.
fn ball_at(boss: &FaceRecord, point: Vec3, normal: Vec3, radius: f64, tolerance: f64) -> Result<Option<Ball>, KernelRefusal> {
    // The gap between the ball and the boss, its centre, and the foot on the boss.
    let read = |size: f64| -> Result<(f64, Vec3, Vec3), KernelRefusal> {
        let centre = point.add(normal.scale(size));
        let foot = crate::project_point_to_surface(&boss.surface, centre).or_refuse(KernelStage::Validate, "join_foot")?;
        let across = boss.surface.normal(foot.u, foot.v).or_refuse(KernelStage::Validate, "join_normal")?;
        let height = centre.sub(foot.point).dot(across) * if boss.same_sense { 1.0 } else { -1.0 };
        Ok((height - size, centre, foot.point))
    };
    let full = read(radius)?.0;
    let mut size = radius;
    if !(full.abs() <= tolerance) {
        // Written so that a value that is not a number declines.
        if !(full < 0.0 && read(0.0)?.0 >= -tolerance) {
            return Ok(None);
        }
        let mut small = 0.0;
        for _ in 0..BALL_HALVINGS {
            let middle = 0.5 * (small + size);
            if read(middle)?.0 > 0.0 { small = middle } else { size = middle }
        }
    }
    let (gap, centre, on_boss) = read(size)?;
    let touches = gap.abs() <= tolerance && (centre.sub(on_boss).length() - size).abs() <= tolerance;
    let half = point.sub(centre).add(on_boss.sub(centre));
    // The arc's height over its chord; the half way direction is no direction where the contacts face each other.
    let height = size - 0.5 * half.length();
    let resolved = ARC_RESOLVED * tolerance;
    if !(touches && size > resolved && half.length() > resolved && height > resolved) {
        return Ok(None);
    }
    Ok(Some(Ball { size, on_boss, middle: centre.add(half.scale(size / half.length())) }))
}

fn within(edge: &EdgeRecord, off: f64, tolerance: f64, what: &str) -> Result<(), KernelRefusal> {
    if off <= tolerance { Ok(()) } else { Err(declined(format!("edge {}: {what} by {off:.2e}", edge.id))) }
}

/// The edge's point at the fraction `z` of its run, where both faces' trims give it too.
fn station(edge: &EdgeRecord, sides: [(&CoedgeRecord, &FaceRecord); 2], z: f64, tolerance: f64) -> Result<Vec3, KernelRefusal> {
    let point = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * z).or_refuse(KernelStage::Validate, "join_point")?;
    for (coedge, owner) in sides {
        let [q0, q1] = coedge.pcurve.domain().or_refuse(KernelStage::Validate, "join_pcurve")?;
        let uv = coedge.pcurve.evaluate(q0 + (q1 - q0) * if coedge.forward { z } else { 1.0 - z }).or_refuse(KernelStage::Validate, "join_pcurve")?;
        within(edge, owner.surface.evaluate_extended(uv.x, uv.y).or_refuse(KernelStage::Validate, "join_surface")?.sub(point).length(), tolerance, "a trim stands off it")?;
    }
    Ok(point)
}

/// One seam between two rounds, read at stations (sampled, not proved between them): both trims give the edge's point,
/// ends included, the faces are tangent between the ends, and the seam has a length.
pub(super) fn check_seam(built: &BrepSolid, edge: &EdgeRecord, one: &FaceRecord, two: &FaceRecord) -> Result<(), KernelRefusal> {
    let tolerance = crate::KernelTolerances::for_solid(built, 1e-7).pcurve_consistency;
    let (Some(on_one), Some(on_two)) = (coedge_of(one, edge.id), coedge_of(two, edge.id)) else {
        return Err(declined("a seam is not on both faces"));
    };
    let (mut length, mut last) = (0.0, None::<Vec3>);
    for k in 0..=JOIN_STATIONS + 1 {
        let point = station(edge, [(on_one, one), (on_two, two)], k as f64 / (JOIN_STATIONS + 1) as f64, tolerance)?;
        length += last.map_or(0.0, |previous| point.sub(previous).length());
        last = Some(point);
        if k == 0 || k == JOIN_STATIONS + 1 {
            continue;
        }
        let cosine = outward(one, point)?.0.dot(outward(two, point)?.0);
        if !(cosine >= JOIN_TANGENT) {
            return Err(declined(format!("the faces meet at cosine {cosine:.7} on edge {}", edge.id)));
        }
    }
    if !(length > tolerance) {
        return Err(declined(format!("edge {} has no length", edge.id)));
    }
    Ok(())
}

/// One piece of a join's rail. At its stations: both trims' parameter curves give the edge's point; the two faces are
/// tangent; and the ball that touches the convex round here and the boss (of the asked radius on a piece of full
/// width, no larger on a tapering one) lies in the finished round: its other contact, on the boss, and the middle of
/// its arc are on the run-on face's surface too. A rail shifted along both faces has a ball, but not one that lies in
/// the round.
fn check_piece(edge: &EdgeRecord, face: &FaceRecord, wall: &FaceRecord, boss: &FaceRecord, radius: f64, tapered: bool, tolerance: f64) -> Result<(), KernelRefusal> {
    let (Some(one), Some(two)) = (coedge_of(face, edge.id), coedge_of(wall, edge.id)) else {
        return Err(declined("a piece is not on both faces"));
    };
    if one.forward == two.forward {
        return Err(declined(format!("edge {} is used twice in one direction", edge.id)));
    }
    let ball_tolerance = BALL_TOLERANCE * radius;
    let within = |off: f64, tolerance: f64, what: &str| within(edge, off, tolerance, what);
    let (mut length, mut last) = (0.0, None::<Vec3>);
    for k in 0..=JOIN_STATIONS + 1 {
        let z = k as f64 / (JOIN_STATIONS + 1) as f64;
        let point = station(edge, [(one, face), (two, wall)], z, tolerance)?;
        length += last.map_or(0.0, |previous| point.sub(previous).length());
        last = Some(point);
        if k == 0 || k == JOIN_STATIONS + 1 {
            continue;
        }
        let normal = outward(wall, point)?.0;
        let cosine = normal.dot(outward(face, point)?.0);
        if !(cosine >= JOIN_TANGENT) {
            return Err(declined(format!("the faces meet at cosine {cosine:.7} on edge {}", edge.id)));
        }
        let Some(ball) = ball_at(boss, point, normal, radius, ball_tolerance)? else {
            return Err(declined(format!("no ball of the round rests at a station of edge {}", edge.id)));
        };
        if !tapered && ball.size != radius {
            return Err(declined(format!("the ball is {:.6} and not {radius:.6} on edge {}", ball.size, edge.id)));
        }
        within(outward(face, ball.on_boss)?.1, ball_tolerance, "the ball's contact with the boss misses the round")?;
        within(outward(face, ball.middle)?.1, ball_tolerance, "the middle of the ball's arc misses the round")?;
    }
    if !(length > tolerance) {
        return Err(declined(format!("edge {} has no length", edge.id)));
    }
    Ok(())
}

