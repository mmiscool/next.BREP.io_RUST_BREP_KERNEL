//! THE ORDER AT A CORNER of picked convex (outer) and concave (inner) edges, the owner's rule of 2026-12-29: the outer
//! edge is rounded first, except where the edges run into each other in a point.
//!
//! The rule reads one corner. The routes that build a selection keep it, but for one: the runout composition rounds the
//! concave edges first whatever the corner is. This module stands before it and builds ITS class
//! ([`super::mixed_end_pads::runouts_own`]: every convex edge ends in concave ones, no two convex edges meet) in the
//! owner's order, in the two stages of the mixed-end pads: the convex rounds, then the concave edges run on round them.
//!
//! Built here: every vertex where picked edges of both kinds end has ONE convex edge and one or two concave ones, and
//! none of them leaves it tangent to the convex one. Declined, each by its own name, and left to the routes after it:
//! * `corner_order_class`: a selection outside the runout's class;
//! * `corner_order_vertex`: a vertex of both kinds that the corner lists do not hold as it is, or of other numbers;
//! * `corner_order_pointed`: a corner where the edges run into each other in a point (concave first is the rule there);
//! * `corner_order_half_pointed`: the convex edge runs into one concave edge and crosses the other. The rule does not
//!   say which goes first;
//! * `corner_order_taper`: either stage plans to let a round thin out to nothing ([`thins_out`]). That pointed end is not
//!   taken by the shell where the stepped end of today is;
//! * `mixed_end_pads`: a stage the network does not build at the asked radius, or a join that is not proved.
//! It is asked of the picked selection alone ([`Picked`], [`Ladder`]), never of the pieces another route hands back to
//! the ladder, on its way or after it.
//! A decline takes back everything the attempt recorded. It leaves the corner in the order of the route that builds it.
use super::edges::{per_edge_name, tangent_leaving, CUSP_TANGENT};
use super::mixed_end_pads::{check_seam, coedge_of, ends_of, faces, proved, runouts_own, Join, Rule};
use super::*;
use crate::topology::{BrepSolid, EdgeRecord, FaceRecord};

/// `BREP_FILLET_CORNER_ORDER` (default off until its promotion).
pub(super) fn enabled() -> bool {
    crate::switch!(live "BREP_FILLET_CORNER_ORDER", false)
}

thread_local! {
    static PICKED: std::cell::Cell<Option<usize>> = const { std::cell::Cell::new(None) };
    static LADDERS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// How many edges the caller picked, open for the whole of its fillet: the ladder, the relief of a fold and every other
/// attempt after a refusal. What is opened inside it changes nothing.
pub(super) struct Picked(bool);

impl Picked {
    pub(super) fn enter(edges: usize) -> Self {
        PICKED.with(|open| {
            let outermost = open.get().is_none();
            if outermost {
                open.set(Some(edges));
            }
            Self(outermost)
        })
    }
}

impl Drop for Picked {
    fn drop(&mut self) {
        if self.0 {
            PICKED.with(|open| open.set(None));
        }
    }
}

/// One run of the selection's ladder (`fillet_edges_reported_here`), open until it is dropped. A route of the ladder
/// that hands pieces back opens another one inside it.
pub(super) struct Ladder(usize);

impl Ladder {
    pub(super) fn enter() -> Self {
        LADDERS.with(|open| {
            open.set(open.get() + 1);
            Self(open.get())
        })
    }

    /// Whether this run, asked for `edges`, answers the selection itself: no other run is open round it, and it is asked
    /// for as many edges as were picked. A subset built after the ladder (the relief's edges of constant radius, the rest
    /// of a pinned ball's selection) is pieces; so is one whose picks were joined, which is left to today's order.
    pub(super) fn is_the_selection(&self, edges: usize) -> bool {
        self.0 == 1 && PICKED.with(|picked| picked.get()) == Some(edges)
    }
}

impl Drop for Ladder {
    fn drop(&mut self) {
        LADDERS.with(|open| open.set(self.0 - 1));
    }
}

fn declined(what: &'static str, message: impl Into<String>) -> KernelRefusal {
    let message: String = message.into();
    KernelRefusal::unsupported(KernelStage::Classify, what, format!("{what}: {message}"))
}

/// `action` as the pads' attempt runs it, and with no seam-ball stop of its own: a seam ball that does not converge in
/// here is this attempt's decline, and must not stop the round in flight.
pub(super) fn attempt<T>(action: impl FnOnce() -> Result<T, KernelRefusal>) -> Result<T, KernelRefusal> {
    use crate::blend::network::{seam_ball_stopped, with_seam_ball_stop, SeamBallStop};
    if seam_ball_stopped() {
        return Err(declined("corner_order_stopped", "the round in flight has stopped"));
    }
    with_seam_ball_stop(SeamBallStop::Off, || super::mixed_end_pads::attempt(action)).0
}

/// The selection with its convex edges rounded first, or a decline.
pub(super) fn compose(
    solid: &BrepSolid,
    selected_ids: &[u64],
    edge_points: &[Vec3],
    edge_names: Option<&[String]>,
    radius: f64,
    name: Option<&str>,
    corners: &[crate::blend::MixedCorner],
) -> Result<BrepSolid, KernelRefusal> {
    if corners.is_empty() || !runouts_own(solid, selected_ids, edge_points, radius, corners)? {
        return Err(declined("corner_order_class", "a convex edge ends in no concave one, or two convex edges meet"));
    }
    let convex = crate::blend::selection_convexity(solid, selected_ids, radius)
        .ok_or_else(|| declined("corner_order_vertex", "the convexity could not be read"))?;
    outer_first_everywhere(solid, selected_ids, &convex, corners)?;
    if edge_names.is_some_and(|names| (0..selected_ids.len()).all(|index| per_edge_name(Some(names), name, index).is_some())) {
        return proved(solid, selected_ids, edge_points, edge_names, radius, name, corners, Rule::CornerOrder);
    }
    // The rounds are found again by name: a caller that gives none gets its own naming back at the end.
    let base = "FILLET:CORNER_ORDER";
    let names: Vec<String> = selected_ids.iter().map(|id| format!("{base}:{id}")).collect();
    let mut built = proved(solid, selected_ids, edge_points, Some(&names), radius, Some(base), corners, Rule::CornerOrder)?;
    for face in built.shells.iter_mut().flat_map(|shell| &mut shell.faces) {
        if face.name.as_deref().is_some_and(|own| own.starts_with("FILLET:CORNER_ORDER:")) {
            face.name = name.map(str::to_owned);
        }
    }
    Ok(built)
}

/// Whether the rule puts the convex edge first at EVERY vertex where picked edges of both kinds end. The vertices are
/// read off the picked edges themselves: the corner lists leave some out.
fn outer_first_everywhere(
    solid: &BrepSolid,
    selected_ids: &[u64],
    convex: &[bool],
    corners: &[crate::blend::MixedCorner],
) -> Result<(), KernelRefusal> {
    let ends = selected_ids.iter().map(|id| ends_of(solid, *id)).collect::<Result<Vec<_>, _>>()?;
    let mut vertices: Vec<u64> = ends.iter().flatten().copied().collect();
    vertices.sort_unstable();
    vertices.dedup();
    let mut pointed = None;
    for vertex in vertices {
        let (outer, inner): (Vec<usize>, Vec<usize>) = (0..ends.len()).filter(|&index| ends[index].contains(&vertex)).partition(|&index| convex[index]);
        if outer.is_empty() || inner.is_empty() {
            continue;
        }
        let numbers = || declined("corner_order_vertex", format!("vertex {vertex} has {} convex and {} concave picked edges, or is not listed so", outer.len(), inner.len()));
        let mut listed = corners.iter().filter(|corner| corner.vertex == vertex);
        let (Some(corner), None) = (listed.next(), listed.next()) else {
            return Err(numbers());
        };
        let same = |listed: &[usize], read: &[usize]| listed.len() == read.len() && read.iter().all(|index| listed.contains(index));
        if outer.len() != 1 || inner.len() > 2 || !same(&corner.convex, &outer) || !same(&corner.concave, &inner) {
            return Err(numbers());
        }
        let leaving = |index: usize| {
            tangent_leaving(solid, selected_ids[index], vertex).ok_or_else(|| declined("corner_order_vertex", format!("no tangent at vertex {vertex}")))
        };
        let along = leaving(outer[0])?;
        let mut tangent = 0;
        for &index in &inner {
            tangent += usize::from(leaving(index)?.dot(along) >= CUSP_TANGENT);
        }
        if tangent == inner.len() {
            pointed = Some(vertex);
        } else if tangent > 0 {
            return Err(declined("corner_order_half_pointed", format!("at vertex {vertex} the convex edge runs into one concave edge and crosses the other")));
        }
    }
    match pointed {
        Some(vertex) => Err(declined("corner_order_pointed", format!("the edges run into each other in a point at vertex {vertex}"))),
        None => Ok(()),
    }
}

/// The decline of a build whose stages planned `tapers`: every round, of whichever edge, keeps the asked radius to its
/// end. Read off the network's own plans of its ends, before anything is sewn, not off the finished faces.
pub(super) fn thins_out(tapers: &[String]) -> Result<(), KernelRefusal> {
    if tapers.is_empty() {
        return Ok(());
    }
    Err(declined("corner_order_taper", format!("{} would thin out to nothing before its end", tapers.join(", "))))
}

/// The seams across a corner's inner rounds: from each end of the proved rail (`ends`) one seam runs between the run-on
/// and that end's own concave round to the face both rest on. Exactly one edge, used once by each of the two and by no
/// other face, in opposite directions, and read station by station ([`check_seam`]).
pub(super) fn check_cross_seams(built: &BrepSolid, join: &Join, ends: [u64; 2]) -> Result<(), KernelRefusal> {
    let run_on = one_face(built, &join.run_on)?;
    cross_seam(built, run_on, &join.pad, ends[0], join.boss)?;
    if let Some(mate) = &join.mate {
        cross_seam(built, run_on, mate, ends[1], join.boss)?;
    }
    Ok(())
}

fn one_face<'a>(built: &'a BrepSolid, name: &str) -> Result<&'a FaceRecord, KernelRefusal> {
    let mut found = faces(built).filter(|face| face.name.as_deref() == Some(name));
    match (found.next(), found.next()) {
        (Some(face), None) => Ok(face),
        _ => Err(unproved(format!("`{name}` is not one face"))),
    }
}

fn unproved(message: String) -> KernelRefusal {
    declined("corner_order_seam", message)
}

fn cross_seam(built: &BrepSolid, run_on: &FaceRecord, round: &str, rail_end: u64, common: u64) -> Result<(), KernelRefusal> {
    let face = one_face(built, round)?;
    let shared: Vec<&EdgeRecord> =
        built.edges.iter().filter(|edge| !edge.degenerate && coedge_of(run_on, edge.id).is_some() && coedge_of(face, edge.id).is_some()).collect();
    let [seam] = shared[..] else {
        return Err(unproved(format!("`{round}` and the run-on share {} edges", shared.len())));
    };
    let uses: Vec<(u64, bool)> = faces(built)
        .flat_map(|face| face.loops.iter().flat_map(|l| &l.coedges).filter(|coedge| coedge.edge_id == seam.id).map(|coedge| (face.id, coedge.forward)))
        .collect();
    let once = matches!(uses[..], [(a, forward), (b, back)] if a != b && forward != back && [a, b].contains(&run_on.id) && [a, b].contains(&face.id));
    if !once {
        return Err(unproved(format!("edge {} is not used once by `{round}` and once by the run-on, in opposite directions", seam.id)));
    }
    let far = match [seam.start_vertex_id, seam.end_vertex_id] {
        [start, end] if start == rail_end && end != rail_end => end,
        [start, end] if end == rail_end && start != rail_end => start,
        _ => return Err(unproved(format!("the seam of `{round}` does not start where the rail ends"))),
    };
    // It stops on the face both rounds rest on, and each of them comes to that point along that face.
    let common = faces(built).find(|other| other.id == common).ok_or_else(|| unproved("the face under the rounds is gone".into()))?;
    let rests = |round: &FaceRecord| {
        built.edges.iter().any(|edge| {
            !edge.degenerate && [edge.start_vertex_id, edge.end_vertex_id].contains(&far) && coedge_of(round, edge.id).is_some() && coedge_of(common, edge.id).is_some()
        })
    };
    if !(rests(run_on) && rests(face)) {
        return Err(unproved(format!("the seam of `{round}` does not stop on the face both rounds rest on")));
    }
    check_seam(built, seam, run_on, face).map_err(|error| unproved(error.to_string()))
}

