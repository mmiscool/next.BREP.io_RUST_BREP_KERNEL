//! A marched run whose end already stands on a trim edge it crosses has not stalled.
//!
//! The tangent-rim landing (`driver::land_run_ends_on_tangent_rim`) finishes a run the march left
//! short of a rim both carriers are tangent along. An end that stands on a trim edge finished
//! there. The landing passes over that edge but still offers the end to every other one within its
//! reach: a bar in a pipe's bore run on into the bend ends its section on the bar's own end rim,
//! and the landing drew that end across to the bend's equator, 0.025 away along the tube.
use super::*;
use crate::{KernelRefusal, KernelStage, OrRefuse};
use std::cell::Cell;

pub(super) fn switched_on() -> bool {
    crate::switch!("BREP_IMPRINT_SETTLED_RUN_END", false)
}

thread_local! {
    static GUARDED: Cell<bool> = const { Cell::new(false) };
    static WITHOUT: Cell<bool> = const { Cell::new(false) };
    static ACTED: Cell<bool> = const { Cell::new(false) };
}

struct Restore(&'static std::thread::LocalKey<Cell<bool>>, bool);
impl Drop for Restore {
    fn drop(&mut self) {
        self.0.set(self.1);
    }
}

/// This rule and `tangent_departure` run together or not at all: a run left where it ends is fitted
/// anew, and near a tangential start the new fit can wobble across the edge it leaves.
fn both_on() -> bool {
    switched_on() && super::tangent_departure::switched_on()
}

/// The rules act only inside a run that can be made again without them (`guarded`). The imprint
/// memo's key carries it, so an imprint they acted in is replayed only where they act.
pub(super) fn enabled() -> bool {
    both_on() && GUARDED.get() && !WITHOUT.get()
}

/// Notes that either rule changed an imprint of this run, built or replayed from the memo.
pub(super) fn acted() {
    ACTED.set(true);
}

/// Runs `build` and says whether the rules acted in it, leaving that noted for the run around it.
pub(super) fn noting<T>(build: impl FnOnce() -> T) -> (T, bool) {
    let before = ACTED.replace(false);
    let built = build();
    let acted = ACTED.get();
    ACTED.set(before || acted);
    (built, acted)
}

/// Runs `attempt` without the rules.
pub(crate) fn without<T>(attempt: impl FnOnce() -> T) -> T {
    let _restore = Restore(&WITHOUT, WITHOUT.replace(true));
    attempt()
}

/// Runs `attempt` with the rules, and says whether they acted in it. `None` where they are off or
/// held back by a run without them. A run inside another is guarded on its own, and what acted in
/// it stays noted for the one around it.
pub(crate) fn guarded<T>(attempt: impl FnOnce() -> T) -> Option<(T, bool)> {
    if !both_on() || WITHOUT.get() {
        return None;
    }
    let _restore = Restore(&GUARDED, GUARDED.replace(true));
    Some(noting(attempt))
}

/// Whether the end `run[index]` stands within `tolerance` of a trim edge of one face that the
/// run crosses there, by the projection and clamp the landing measures its own gaps with. Where
/// the run leaves along the edge, standing on it does not say where the run ends: that edge
/// counts only if run and edge part by clearly more than `tolerance` over `gap`, the landing's
/// distance. Not where either end stands so on both faces: past such an end the bodies share a
/// face, a pin's cap flush with its bush's, and its exchange cuts the rims at their vertices as
/// they are. The section ends there with it, as the landing has it, and at its other end with the
/// landing too: between a vertex and the true crossing it would lean. `marched` holds both ends
/// from before either was landed. The other end is flush only where the parting is clear of
/// `resolution`: a march out of a corner where the carriers are tangent wobbles by up to that
/// across edges of both faces it leaves along. An end that cannot be read, or any failure to
/// measure, leaves the landing as it is.
pub(super) fn on_a_crossed_edge(
    run: &[Vec3],
    marched: [Vec3; 2],
    index: usize,
    gap: f64,
    faces: [TaggedFace<'_>; 2],
    face_edge_lists: &HashMap<FaceKey, Vec<&EdgeRecord>>,
    tolerance: f64,
    resolution: f64,
) -> bool {
    if !enabled() {
        return false;
    }
    let on = |end: usize, blur: f64| crosses(run, end * (run.len() - 1), marched[end], gap, faces, face_edge_lists, tolerance, blur);
    let this = usize::from(index != 0);
    let crossed = matches!(on(this, tolerance), Ok(Some([first, second])) if first != second)
        && matches!(on(1 - this, resolution), Ok(Some(other)) if other != [true, true]);
    if crossed {
        acted();
    }
    crossed
}

/// On which of `faces` the end `run[index]`, marched to `point`, stands on a trim edge as
/// `on_a_crossed_edge` reads it, for a run whose stations are good to `blur`. `None` where the run
/// has no two stations far enough from the end to read a rate to.
fn crosses(
    run: &[Vec3],
    index: usize,
    point: Vec3,
    gap: f64,
    faces: [TaggedFace<'_>; 2],
    face_edge_lists: &HashMap<FaceKey, Vec<&EdgeRecord>>,
    tolerance: f64,
    blur: f64,
) -> Result<Option<[bool; 2]>, KernelRefusal> {
    let mut on = [false; 2];
    // The two stations nearest the end that a rate can be read to, the second twice as far. No
    // nearer than the landing: over `gap` a shorter reading's own error would grow.
    let reach = |k: usize| if index == 0 { run[k] } else { run[index - k] };
    let mut inward = (1..run.len()).map(reach).map(|station| (station, station.sub(point).length()));
    let Some((near, a)) = inward.find(|(_, distance)| *distance > gap.max(tolerance * 100.0)) else { return Ok(None) };
    let Some((far, b)) = inward.find(|(_, distance)| *distance >= 1.9 * a) else { return Ok(None) };
    let off = |edge: &EdgeRecord, from: Vec3| -> Result<f64, KernelRefusal> { Ok(foot(edge, from)?.sub(from).length()) };
    for (face, on) in faces.iter().zip(&mut on) {
        for edge in face_edge_lists.get(&face.key()).into_iter().flatten().filter(|edge| !edge.degenerate) {
            if off(edge, point)? > tolerance {
                continue;
            }
            // How fast they part at the end itself. A chord's rate carries half the curvature of a
            // run that leaves along the edge, which two chords cancel. Stations within `blur`
            // at `a >= gap` and `b >= 1.9 a` leave the parting uncertain by 2.7 of it.
            let (near_rate, far_rate) = (off(edge, near)? / a, off(edge, far)? / b);
            if (near_rate * b - far_rate * a) / (b - a) * gap > 4.0 * blur {
                *on = true;
                break;
            }
        }
    }
    Ok(Some(on))
}

/// Whether a run read as following a boundary both faces have (`branch_follows_shared_boundary`)
/// is a section of its own. That reading asks each face for an edge within `band` of the run, and
/// past a tangency the two can be different edges with the section between them. It is a section
/// if one end stands on a trim edge it crosses and no edge followed on one face lies, all along the
/// run, within `resolution` of one followed on the other. Followed is an edge within `band` of
/// the whole run; where a face has none, as where its boundary is a chain, the reading stands. So
/// does it where an end stands on crossed edges of both faces, as in `on_a_crossed_edge`, where an
/// end off the followed edges cannot be read, and on any failure to measure.
pub(super) fn leaves_the_boundary(
    run: &[Vec3],
    faces: [TaggedFace<'_>; 2],
    face_edge_lists: &HashMap<FaceKey, Vec<&EdgeRecord>>,
    band: f64,
    tolerance: f64,
    resolution: f64,
) -> bool {
    if !enabled() {
        return false;
    }
    let leaves = measured_to_leave(run, faces, face_edge_lists, band, tolerance, resolution).unwrap_or(false);
    if leaves {
        acted();
    }
    leaves
}

fn measured_to_leave(
    run: &[Vec3],
    faces: [TaggedFace<'_>; 2],
    face_edge_lists: &HashMap<FaceKey, Vec<&EdgeRecord>>,
    band: f64,
    tolerance: f64,
    resolution: f64,
) -> Result<bool, KernelRefusal> {
    // The run's own stations, and points between them where it has fewer than eight.
    let steps = 7usize.div_ceil(run.len() - 1);
    let mut stations = vec![run[0]];
    for pair in run.windows(2) {
        stations.extend((1..=steps).map(|k| pair[0].add(pair[1].sub(pair[0]).scale(k as f64 / steps as f64))));
    }
    let mut followed: [Vec<(&EdgeRecord, Vec<Vec3>)>; 2] = [Vec::new(), Vec::new()];
    for (face, followed) in faces.iter().zip(&mut followed) {
        for edge in face_edge_lists.get(&face.key()).into_iter().flatten().filter(|edge| !edge.degenerate) {
            let mut feet = Vec::with_capacity(stations.len());
            for &station in &stations {
                let foot = foot(edge, station)?;
                if foot.sub(station).length() > band {
                    break;
                }
                feet.push(foot);
            }
            if feet.len() == stations.len() {
                followed.push((*edge, feet));
            }
        }
    }
    let [one, other] = &followed;
    for (_, feet) in one {
        for (edge, _) in other {
            let mut shared = true;
            for &point in feet {
                shared = shared && foot(edge, point)?.sub(point).length() <= resolution;
            }
            if shared {
                return Ok(false);
            }
        }
    }
    if one.is_empty() || other.is_empty() {
        return Ok(false);
    }
    let mut ends = false;
    for index in [0, run.len() - 1] {
        let mut gap = f64::INFINITY;
        for (edge, _) in one.iter().chain(other) {
            gap = gap.min(foot(edge, run[index])?.sub(run[index]).length());
        }
        if gap <= tolerance {
            continue;
        }
        match crosses(run, index, run[index], gap, faces, face_edge_lists, tolerance, tolerance)? {
            None | Some([true, true]) => return Ok(false),
            Some([first, second]) => ends = ends || first || second,
        }
    }
    Ok(ends)
}

/// The point of the edge's trimmed stretch nearest `from`, as the landing takes it.
fn foot(edge: &EdgeRecord, from: Vec3) -> Result<Vec3, KernelRefusal> {
    let projection = project_point_to_curve(&edge.curve, from).or_refuse(KernelStage::Intersect, "project_point_to_curve")?;
    edge.curve.evaluate(projection.u.clamp(edge.t0.min(edge.t1), edge.t0.max(edge.t1))).or_refuse(KernelStage::Intersect, "evaluate")
}
