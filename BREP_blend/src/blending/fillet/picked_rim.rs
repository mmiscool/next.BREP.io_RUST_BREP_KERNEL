//! A closed rim that was picked whole is blended whole or not at all.
//!
//! A selection is built part by part, and each part finds its picks again on
//! the body the parts before it left, by the pick point. Where an earlier
//! round is wider than the wall beside a bore it runs over the bore's rim:
//! open pieces are left of it, the pick point lies on one, and that piece was
//! blended alone, with a flat cap at both its ends and no word of it (a box of
//! 20, a bore of radius 6 at 1.5 mm off the middle, the face rounded at 3).
//!
//! The outermost call notes which picks are closed edges of the body the user
//! picked them on: the group's build, the reported and the variable build each
//! open the note if their caller has not, after a translation on the body
//! that was moved. Every build inside it, on whatever body, asks here first:
//! the rim is still there from end to end as ONE edge, or the build is refused
//! as geometry, which a smaller radius may answer. Pieces that still cover it
//! are refused too: the pick point finds one of them, and the rest would be
//! left sharp.
//!
//! A rim is mostly one closed edge. On a copy where a creased rim is split in
//! two its halves are open edges, known by the note alone; [`rim_of`] is the
//! one place that says which edge a pick has to find whole.
//!
//! The note is the thread's. Nothing in this crate runs on other threads, and
//! no parallel loop of the crates below calls a blend. A caller that blends
//! several bodies on one thread pool may have a worker take up a second blend
//! inside the first one's boolean: that one brings picks of its own, so it
//! takes its own note and gives the first one back.
use super::edges::resolve_edge_by_point;
use crate::blend::creased_rim::{open_range, CreasedRimSplit};
use crate::topology::EdgeRecord;
use crate::{BrepSolid, KernelRefusal, KernelStage, RefusalClass, Vec3};
use brep_boolean::imprint::support::curves_bitwise_equal;
use std::cell::RefCell;

/// The refusal's name.
pub const RIM_CUT: &str = "picked_rim_cut";

#[derive(Clone)]
struct Rim {
    pick: Vec3,
    edge: EdgeRecord,
}

/// A selection: every pick, and the closed rims among what they picked.
#[derive(Clone)]
struct Selection {
    picks: Vec<Vec3>,
    rims: Vec<Rim>,
}

thread_local! {
    /// The outermost selection open on this thread.
    static PICKED: RefCell<Option<Selection>> = const { RefCell::new(None) };
}

/// Gives the note before this one back.
struct Restore(Option<Selection>);

impl Drop for Restore {
    fn drop(&mut self) {
        PICKED.with(|picked| *picked.borrow_mut() = self.0.take());
    }
}

fn same_pick(a: &Vec3, b: &Vec3) -> bool {
    a.sub(*b).length() == 0.0
}

/// Run `build` with the closed rims among `picks` on `solid` noted; inside the
/// build of a selection that holds one of `picks`, that one's note stands, and
/// the picks it does not know (an edge a stage picked again elsewhere) join it.
pub fn with_picked<T>(solid: &BrepSolid, picks: &[Vec3], build: impl FnOnce() -> T) -> T {
    let knows = |of: &Selection, pick: &Vec3| of.picks.iter().any(|other| same_pick(pick, other));
    if PICKED.with(|picked| picked.borrow().as_ref().is_some_and(|of| picks.iter().all(|pick| knows(of, pick)))) {
        return build();
    }
    let outer = PICKED.with(|picked| picked.borrow().as_ref().filter(|of| picks.iter().any(|pick| knows(of, pick))).cloned());
    let mut selection = outer.unwrap_or_else(|| Selection { picks: Vec::new(), rims: Vec::new() });
    let new: Vec<Vec3> = picks.iter().filter(|pick| !knows(&selection, pick)).copied().collect();
    selection.rims.extend(new.iter().filter_map(|&pick| Some(Rim { pick, edge: rim_of(solid, pick)? })));
    selection.picks.extend(new);
    let _restore = Restore(PICKED.with(|picked| picked.borrow_mut().replace(selection)));
    build()
}

/// Run `build` on `moved`, which is `solid` in another frame with every edge's
/// id kept, `picks` being `points` there. A moved pick can fall on a point the
/// open note knows as something else, so the note is closed and the rims are
/// carried over by their edge. It is back after the build, however that ends.
#[allow(clippy::too_many_arguments)]
pub(super) fn on_a_moved_body<T>(
    solid: &BrepSolid,
    picks: &[Vec3],
    moved: &BrepSolid,
    points: &[Vec3],
    size: f64,
    chamfer: bool,
    build: impl FnOnce() -> Result<T, KernelRefusal>,
) -> Result<T, KernelRefusal> {
    check(solid, picks, size, chamfer)?;
    let mut rims = Vec::new();
    for (&pick, &at) in picks.iter().zip(points) {
        let Some(rim) = rim_of(solid, pick) else { continue };
        let id = whole_at(solid, pick, &rim);
        let edge = edge_at(moved, at).filter(|edge| Some(edge.id) == id && is_closed(edge) == is_closed(&rim)).ok_or_else(|| cut_by(pick, size, chamfer))?;
        rims.push(Rim { pick: at, edge: edge.clone() });
    }
    let selection = Selection { picks: points.to_vec(), rims };
    let _restore = Restore(PICKED.with(|picked| picked.borrow_mut().replace(selection)));
    build()
}

/// Run `build` on a copy of `solid` in which a closed edge may be written anew
/// (it starts at another point): asked on `solid`, then noted again from the
/// copy's own closed edges. Half of a split rim ([`on_a_split`]) would not be
/// known there, so it is refused.
pub(super) fn on_a_scratch<T>(solid: &BrepSolid, picks: &[Vec3], size: f64, chamfer: bool, build: impl FnOnce() -> Result<T, KernelRefusal>) -> Result<T, KernelRefusal> {
    check(solid, picks, size, chamfer)?;
    if let Some(&pick) = picks.iter().find(|&&pick| rim_of(solid, pick).is_some_and(|rim| !is_closed(&rim))) {
        return Err(cut_by(pick, size, chamfer));
    }
    let _restore = Restore(PICKED.with(|picked| picked.borrow_mut().take()));
    build()
}

/// Run `build` on `split`, the copy of `solid` with the creased walls of its
/// picked rims split. A rim is there in two edges: they have to be the picked
/// one over its whole interval, both have to be selected, and each has to stay
/// whole as a rim does.
pub(super) fn on_a_split<T>(
    solid: &BrepSolid,
    picks: &[Vec3],
    size: f64,
    chamfer: bool,
    split: &CreasedRimSplit,
    build: impl FnOnce() -> Result<T, KernelRefusal>,
) -> Result<T, KernelRefusal> {
    check(solid, picks, size, chamfer)?;
    let mut rims = Vec::new();
    for &pick in picks {
        if rim_of(solid, pick).is_none() {
            continue;
        }
        let rims_there = edge_at(solid, pick).and_then(|rim| on_the_split(split, pick, rim));
        rims.extend(rims_there.ok_or_else(|| cut_by(pick, size, chamfer))?);
    }
    let selection = Selection { picks: split.points.clone(), rims };
    let _restore = Restore(PICKED.with(|picked| picked.borrow_mut().replace(selection)));
    build()
}

/// The edges of `split` that are `rim`, picked at `pick` on the body before:
/// itself, or its two pieces, each with the point that selects it.
fn on_the_split(split: &CreasedRimSplit, pick: Vec3, rim: &EdgeRecord) -> Option<Vec<Rim>> {
    let Some((_, ids)) = split.pieces.iter().find(|(id, _)| *id == rim.id) else {
        whole_at(&split.solid, pick, rim)?;
        return Some(vec![Rim { pick, edge: rim.clone() }]);
    };
    let picked = |id: u64| split.points.iter().find_map(|&at| edge_at(&split.solid, at).filter(|edge| edge.id == id).map(|edge| Rim { pick: at, edge: edge.clone() }));
    let (a, b) = (picked(ids[0])?, picked(ids[1])?);
    covers(rim, &a.edge, &b.edge).then(|| vec![a, b])
}

/// Are `a` and `b` together the closed edge `rim`: its interval from end to
/// end, cut once, and over each part its own curve, to the bit?
fn covers(rim: &EdgeRecord, a: &EdgeRecord, b: &EdgeRecord) -> bool {
    let (first, last) = if a.t0 <= b.t0 { (a, b) } else { (b, a) };
    let own = |piece: &EdgeRecord| open_range(&rim.curve, piece.t0, piece.t1).is_ok_and(|curve| curves_bitwise_equal(&curve, &piece.curve));
    first.t0 == rim.t0
        && first.t1 == last.t0
        && last.t1 == rim.t1
        && first.start_vertex_id == rim.start_vertex_id
        && first.end_vertex_id == last.start_vertex_id
        && last.end_vertex_id == rim.end_vertex_id
        && own(first)
        && own(last)
}

/// Is one of `picks` a rim that has to stay whole?
pub(super) fn names_a_rim(picks: &[Vec3]) -> bool {
    PICKED.with(|picked| picked.borrow().iter().flat_map(|selection| &selection.rims).any(|rim| picks.iter().any(|pick| same_pick(pick, &rim.pick))))
}

/// Whether a rim picked whole by one of `picks` is cut on `solid`.
pub fn cut(solid: &BrepSolid, picks: &[Vec3]) -> bool {
    first_cut(solid, picks).is_some()
}

/// The first of `picks` that picked a rim whole which is not whole on `solid`.
fn first_cut(solid: &BrepSolid, picks: &[Vec3]) -> Option<Vec3> {
    PICKED.with(|picked| {
        let picked = picked.borrow();
        let mut rims = picked.iter().flat_map(|selection| &selection.rims);
        rims.find(|rim| picks.iter().any(|pick| same_pick(pick, &rim.pick)) && whole_at(solid, rim.pick, &rim.edge).is_none()).map(|rim| rim.pick)
    })
}

/// Refuse a build on `solid` where a rim picked whole by one of `picks` is no
/// longer whole.
pub(super) fn check(solid: &BrepSolid, picks: &[Vec3], size: f64, chamfer: bool) -> Result<(), KernelRefusal> {
    first_cut(solid, picks).map_or(Ok(()), |pick| Err(cut_by(pick, size, chamfer)))
}

fn cut_by(pick: Vec3, size: f64, chamfer: bool) -> KernelRefusal {
    let (entry, what) = if chamfer { ("chamfer_edges", "chamfer") } else { ("fillet_edges", "round") };
    refusal(pick, entry, &format!("{size} mm {what}"))
}

/// Is this the refusal of a rim picked whole that a neighbour's blend cut?
/// No smaller selection answers it: the rim is one of the picks.
pub(super) fn is_rim_cut(refusal: &KernelRefusal) -> bool {
    matches!(&refusal.class, RefusalClass::IllPosed { what } if what == RIM_CUT)
}

fn refusal(p: Vec3, entry: &str, blend: &str) -> KernelRefusal {
    KernelRefusal::ill_posed(
        KernelStage::Select,
        RIM_CUT,
        format!(
            "{entry}: the {blend} on the neighbouring edges cuts into a closed edge that was picked too, so it cannot go round that one whole. Choose a smaller size to blend both, at ({:.6}, {:.6}, {:.6})",
            p.x, p.y, p.z
        ),
    )
}

/// The edge `pick` takes on `healed`, the body `given` with its near vertices
/// drawn together. That keeps every edge's id: a rim picked whole is whole on
/// `given`, and is the edge taken here. Healing may write a curve and its
/// interval anew under the same id, so the edge has to be the noted one itself
/// here too; a vertex alone may have moved.
pub(super) fn healed(given: &BrepSolid, healed: &BrepSolid, pick: Vec3, size: f64, chamfer: bool) -> Result<u64, KernelRefusal> {
    check(given, &[pick], size, chamfer)?;
    let id = resolve_edge_by_point(healed, pick)?;
    if let Some(rim) = rim_of(given, pick) {
        let taken = edge_at(healed, pick).filter(|edge| is_the(edge, &rim)).map(|edge| edge.id);
        if taken.is_none() || taken != whole_at(given, pick, &rim) {
            return Err(cut_by(pick, size, chamfer));
        }
    }
    Ok(id)
}

/// The edge of `evolved` that `pick`, made on `original`, stands for once other
/// edges are blended: found at `at`, where the pick is held there. A rim
/// picked whole has to be whole.
pub(super) fn find_again(original: &BrepSolid, pick: Vec3, evolved: &BrepSolid, at: Vec3, entry: &str) -> Result<u64, KernelRefusal> {
    match rim_of(original, pick) {
        Some(rim) => whole_at(evolved, at, &rim).ok_or_else(|| refusal(pick, entry, "blend")),
        None => resolve_edge_by_point(evolved, at),
    }
}

/// A stage picks `pick` of `original` again at `at` on `evolved`, a point the
/// note does not know: refused where it picked a rim whole which is not whole
/// there. An open edge may have been trimmed, and is the stage's to judge. The
/// build after it finds the rim again at `at` ([`rim_of`]).
pub(super) fn still_whole(original: &BrepSolid, pick: Vec3, evolved: &BrepSolid, at: Vec3, entry: &str) -> Result<(), KernelRefusal> {
    match rim_of(original, pick) {
        Some(rim) if whole_at(evolved, at, &rim).is_none() => Err(refusal(pick, entry, "blend")),
        _ => Ok(()),
    }
}

/// The edge that has to stay whole where `pick` was made on `solid`: the one
/// the open note holds for that pick; else the edge there, where it is a noted
/// one (picked again at another point), or closed. Every question about a rim
/// asks here: half of a split rim is open, and only the note knows it.
fn rim_of(solid: &BrepSolid, pick: Vec3) -> Option<EdgeRecord> {
    PICKED.with(|picked| {
        let picked = picked.borrow();
        let rims = || picked.iter().flat_map(|selection| &selection.rims);
        if let Some(rim) = rims().find(|rim| same_pick(&rim.pick, &pick)) {
            return Some(rim.edge.clone());
        }
        let edge = edge_at(solid, pick)?;
        (is_closed(edge) || rims().any(|rim| is_the(edge, &rim.edge))).then(|| edge.clone())
    })
}

/// The edge `pick` names on `solid`, if it names one.
fn edge_at(solid: &BrepSolid, pick: Vec3) -> Option<&EdgeRecord> {
    let id = resolve_edge_by_point(solid, pick).ok()?;
    solid.edges.iter().find(|edge| edge.id == id && !edge.degenerate)
}

fn is_closed(edge: &EdgeRecord) -> bool {
    edge.start_vertex_id == edge.end_vertex_id
}

/// The edge a blend picked at `at` takes on `solid`, if it is `rim` (a closed
/// edge, or one of the two a split made of it, [`on_a_split`]) from end to
/// end: the same curve over the same interval, to the bit. A rim
/// written anew counts as cut. Another closed edge that is the rim says nothing
/// about the one that is blended.
fn whole_at(solid: &BrepSolid, at: Vec3, rim: &EdgeRecord) -> Option<u64> {
    edge_at(solid, at).filter(|edge| is_the(edge, rim)).map(|edge| edge.id)
}

fn is_the(edge: &EdgeRecord, rim: &EdgeRecord) -> bool {
    is_closed(edge) == is_closed(rim) && edge.t0 == rim.t0 && edge.t1 == rim.t1 && curves_bitwise_equal(&edge.curve, &rim.curve)
}

