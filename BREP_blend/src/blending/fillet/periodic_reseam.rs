//! A closed periodic support whose SEAM ends inside a selection corner's
//! reach. The seam is where the face's chart starts again; it splits the rim
//! it ends on into two edges at a vertex that is only a parametrisation
//! artefact. A cylinder united with a sphere through its bottom cap, the cap
//! rim and the two cylinder/sphere arcs filleted together, has a convex rim
//! blend meeting two concave ones at two corners. When the cylinder's seam
//! vertex stands within about two radii of a corner, the concave blend's end
//! ball must sit on the rim blend's rail PAST that vertex, the flush join
//! solves on the one rail edge beside the corner, runs off its end and does
//! not converge, and the whole selection refuses; the same document with the
//! cylinder turned a quarter about its axis builds at every radius.
//!
//! Behind `BREP_FILLET_PERIODIC_RESEAM` (default on; `=0` off), and only for
//! a selection that refuses on the body as it came, the round is built on a
//! SCRATCH copy in which the seam of each such face is moved, by rule, to the
//! full-multiplicity knot line of the face's chart farthest from every end of
//! the selected edges: the chart is turned by whole spans (exact: the same
//! poles, cut and rejoined at knots no basis function crosses), the two rim
//! edges at each seam vertex become one curve cut again at the new seam
//! point (or a closed rim is started there), every trim keeps its pcurve,
//! moved by whole periods or cut and rejoined at the same points, and the
//! seam edge becomes the new start line. Every face, edge and vertex keeps
//! its id and name; the seam edge and its two vertices move; the rim pieces
//! at a moved vertex keep their names but no longer split where they did.
//! Anything but a valid round on the scratch body leaves the plain refusal.
use super::*;
use super::edges::resolve_edge_by_point;
use crate::topology::{CoedgeRecord, EdgeRecord};
use crate::{NurbsCurve, NurbsSurface, Vec4};

/// `BREP_FILLET_PERIODIC_RESEAM` (default on; `=0` off).
pub(super) fn periodic_reseam_on() -> bool {
    switch!(live "BREP_FILLET_PERIODIC_RESEAM", true)
}

/// A seam vertex this many radii or nearer to an end of a selected edge is
/// in the corner's reach (the flush join's ball sits about a radius from the
/// corner, and its contacts up to a radius further).
const REACH_RADII: f64 = 4.0;

/// Samples along a pcurve when reading its range in the periodic parameter.
const SAMPLES: usize = 256;

/// The round of the selection on a scratch body whose periodic supports have
/// their seams moved out of the corners' reach, or `None` (nothing to move,
/// or the round on the scratch body refused or did not validate).
pub(super) fn round_over(solid: &BrepSolid, edge_points: &[Vec3], edge_names: Option<&[String]>, radius: f64, name: Option<&str>) -> Option<BrepSolid> {
    // Asked first already, when that switch is on; or asked already after
    // the seam-ball stop, and refused ([`round_with_stop`]).
    if !periodic_reseam_on() || reseam_first_on() || RESEAM_REFUSED.with(|refused| refused.get()) {
        return None;
    }
    let built = reseamed_round(solid, edge_points, edge_names, radius, name);
    if built.is_some() {
        RESEAM_BUILT.with(|flag| flag.set(true));
    }
    built
}

/// The round of the selection on the re-seamed scratch body, validated, or
/// `None` ([`round_over`] without its switches).
fn reseamed_round(solid: &BrepSolid, edge_points: &[Vec3], edge_names: Option<&[String]>, radius: f64, name: Option<&str>) -> Option<BrepSolid> {
    let debug = brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok();
    let found = {
        let _timing = crate::blend::BlendTimer::start("timing.periodic_reseam_scan_ms");
        reseamed_selection(solid, edge_points, edge_names, radius, debug)
    };
    let (scratch, points, names, extents) = found?;
    let _timing = crate::blend::BlendTimer::start("timing.periodic_reseam_round_ms");
    let round = || {
        super::consumed_edge_trim::with_extents(&extents, || {
            super::edges::fillet_edges_on_supports(&scratch, &points, names.as_deref(), radius, false, name, true)
        })
    };
    let outcome = match rescue_stop_mode() {
        None => round(),
        Some(mode) => {
            let (outcome, fired) = crate::blend::network::with_seam_ball_stop(mode, round);
            if fired {
                crate::blend::record_count("count.reseam_round_stop.fired", 1);
            }
            if mode == crate::blend::network::SeamBallStop::Observe {
                rescue_census_line(solid, radius, fired, &outcome);
            } else if fired && debug {
                eprintln!("periodic reseam: a flush join's seam ball did not converge in the re-seamed round; it stops there");
            }
            outcome
        }
    };
    match outcome {
        Ok(built) => {
            let issues = built.validate();
            if !issues.is_empty() {
                if debug {
                    eprintln!("periodic reseam: the round on the re-seamed body does not validate: {issues:?}");
                }
                return None;
            }
            crate::blend::record_count("count.periodic_reseam.built", 1);
            Some(built)
        }
        Err(refusal) => {
            if debug {
                eprintln!("periodic reseam: the round on the re-seamed body refused too ({refusal})");
            }
            None
        }
    }
}

/// `BREP_FILLET_WRAP_RESEAM` (2026-12-07, `=0` off): "Wrap
/// sharp corners" takes the re-seamed round too
/// ([`wrapped_round_reseamed`]).
///
/// On the 2026-12-05 sphere-cylinder report (a cylinder r 5 unioned with a
/// sphere through its bottom rim, the three concave edges filleted) the
/// bottom blend's rail meets the rim ever farther from the corner as the
/// radius grows, and from r about 1.4 it crosses the cylinder's seam vertex
/// at (0, 0, -5): the canal corner refuses there, the selection is built
/// without the option, and the note says the corner could not be wrapped.
/// The same document with the cylinder turned a quarter wraps at r 1.5. A
/// refused wrap is a note, not a refusal, so the re-seam rescue that answers
/// a refused round never runs for it.
pub fn wrap_reseam_on() -> bool {
    switch!(live "BREP_FILLET_WRAP_RESEAM", true)
}

/// The selection's round with sharp corners wrapped, built on the scratch
/// body whose periodic supports have their seams moved out of the corners'
/// reach ([`reseamed_round`]), and what the wrapping did there; `None` when
/// [`wrap_reseam_on`] is off, no seam vertex is in the corners' reach, the
/// round refused or did not validate, or a corner it took up was not closed
/// (the body must carry every closure it counts as built).
pub fn wrapped_round_reseamed(
    solid: &BrepSolid,
    edge_points: &[Vec3],
    edge_names: Option<&[String]>,
    radius: f64,
    name: Option<&str>,
) -> Option<(BrepSolid, crate::blend::network::WrapOutcome)> {
    if !wrap_reseam_on() || !periodic_reseam_on() || !seams_in_reach(solid, edge_points, radius) {
        return None;
    }
    let (built, outcome) = crate::blend::network::with_wrap_sharp_corners(|| reseamed_round(solid, edge_points, edge_names, radius, name));
    let built = built?;
    let tolerance = 1e-9 * (1.0 + crate::solid_scale(&built));
    let carries = crate::blend::network::body_carries_wrapped_corner(&built, &outcome, tolerance);
    if brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok() {
        eprintln!("periodic reseam: wrapped round on the re-seamed body: {} candidates, {} wrapped, {} failed, carries {carries}", outcome.candidates, outcome.wrapped, outcome.failed);
    }
    (outcome.candidates > 0 && outcome.failed == 0 && carries).then_some((built, outcome))
}

/// `BREP_FILLET_RESEAM_ROUND_STOP` (default on since 0.37.0;
/// `=0` off). The round on the re-seamed scratch body runs with
/// the seam-ball stop armed: its first flush join whose seam ball does not
/// converge stops it, every later check refuses at once, and no memo keeps
/// those refusals. Either caller discards that round's refusal (the rescue
/// after the plain refusal keeps the plain refusal; the round asked after the
/// plain round's own stop runs the plain round in full), so a round that
/// would refuse anyway refuses sooner. A round that still builds after a
/// seam ball failed reached no check after it, so it built what it builds
/// without the stop. The case it would change, a re-seamed round that fails
/// a seam ball and then builds through a later check, is what the census
/// (`BREP_RESEAM_ROUND_STOP_CENSUS=<file>`, observe only: the round runs in
/// full, one line per round) looks for.
fn reseam_round_stop_on() -> bool {
    switch!(live "BREP_FILLET_RESEAM_ROUND_STOP", true)
}

/// How the re-seamed round runs ([`reseam_round_stop_on`]): `Some(Observe)`
/// under the census, `Some(Stop)` with the switch, else `None` (as before).
fn rescue_stop_mode() -> Option<crate::blend::network::SeamBallStop> {
    use crate::blend::network::SeamBallStop;
    if brep_geometry::env_read::var("BREP_RESEAM_ROUND_STOP_CENSUS").is_ok() {
        Some(SeamBallStop::Observe)
    } else if reseam_round_stop_on() {
        Some(SeamBallStop::Stop)
    } else {
        None
    }
}

/// One census line for a re-seamed round under observation: whether the stop
/// would have fired and how the full round ended.
fn rescue_census_line(solid: &BrepSolid, radius: f64, fired: bool, outcome: &Result<BrepSolid, KernelRefusal>) {
    let ended = match outcome {
        Ok(built) if built.validate().is_empty() => "BUILT",
        Ok(_) => "built but invalid",
        Err(_) => "refused",
    };
    let flag = if fired && ended == "BUILT" { " BUILT AFTER A FAILED SEAM BALL" } else { "" };
    let line = format!("{}: re-seamed round stop {}, the full round {ended}{flag}", census_head(solid, radius), if fired { "FIRES" } else { "idle" });
    if let Ok(path) = brep_geometry::env_read::var("BREP_RESEAM_ROUND_STOP_CENSUS") {
        use std::io::Write;
        if let Ok(mut file) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
            let _ = writeln!(file, "{line}");
        }
    }
}

/// `BREP_FILLET_RESEAM_STOP` (default on; `=0` off). The plain round of a
/// selection with a seam vertex in a corner's reach stops at the first flush
/// join whose seam ball does not converge (`network::seam_ball_stopped`):
/// every later step of it, its ladders and its rescues, refuses at once, and
/// no memo keeps those refusals. The round on the re-seamed body is then
/// asked; when it refuses, the plain round runs again in full with no stop,
/// so the answer is today's, the re-seam rescue at its end answered from the
/// refusal already in hand. A round in which no seam ball fails runs once,
/// in full, exactly as without the switch.
pub(super) fn reseam_stop_on() -> bool {
    switch!(live "BREP_FILLET_RESEAM_STOP", true)
}

thread_local! {
    /// The re-seamed round was asked after the stop and refused: the plain
    /// round's own re-seam rescue answers `None` without asking again.
    static RESEAM_REFUSED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// The plain round's answer came from its re-seam rescue (the census).
    static RESEAM_BUILT: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// The refusal every step after the seam-ball stop answers with. It never
/// reaches a caller: the re-seamed round's body or the full plain round's
/// answer replaces it.
pub(super) fn stopped_refusal() -> KernelRefusal {
    KernelRefusal::unsupported(
        KernelStage::Refine,
        "reseam_stop",
        "fillet: the plain round stopped at a flush join's seam ball to ask the re-seamed round",
    )
}

/// How the seam-ball stop runs for this selection: `Some(Stop)` with
/// [`reseam_stop_on`], `Some(Observe)` with `BREP_RESEAM_STOP_CENSUS=<file>`
/// (the census: the plain round runs in full and one line says whether the
/// stop would have fired and how the round ended), else `None`; and `None`
/// unless a seam vertex of a closed periodic face is within the corners'
/// reach (the re-seam's own trigger, before any scratch body is built).
pub(super) fn stop_mode(solid: &BrepSolid, edge_points: &[Vec3], radius: f64) -> Option<crate::blend::network::SeamBallStop> {
    use crate::blend::network::SeamBallStop;
    if !periodic_reseam_on() || reseam_first_on() {
        return None;
    }
    let mode = if brep_geometry::env_read::var("BREP_RESEAM_STOP_CENSUS").is_ok() {
        SeamBallStop::Observe
    } else if reseam_stop_on() {
        SeamBallStop::Stop
    } else {
        return None;
    };
    seams_in_reach(solid, edge_points, radius).then_some(mode)
}

/// Whether a seam vertex of a face whose seam is not selected stands within
/// [`REACH_RADII`] radii of an end of a selected edge (the same reading as
/// [`reseamed_selection`]'s, with nothing moved).
fn seams_in_reach(solid: &BrepSolid, edge_points: &[Vec3], radius: f64) -> bool {
    if !(radius > 0.0) || edge_points.is_empty() {
        return false;
    }
    // Cheap first: a face with a seam edge of two distinct vertices at all.
    let seams: Vec<u64> = solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .filter_map(|face| {
            let coedges: Vec<&CoedgeRecord> = face.loops.iter().flat_map(|loop_record| &loop_record.coedges).collect();
            coedges.iter().map(|coedge| coedge.edge_id).find(|id| coedges.iter().filter(|other| other.edge_id == *id).count() == 2)
        })
        .filter(|id| solid.edges.iter().any(|edge| edge.id == *id && edge.start_vertex_id != edge.end_vertex_id))
        .collect();
    if seams.is_empty() {
        return false;
    }
    let Some(picked) = edge_points.iter().map(|point| resolve_edge_by_point(solid, *point).ok()).collect::<Option<Vec<u64>>>() else {
        return false;
    };
    let edge_of = |id: u64| solid.edges.iter().find(|edge| edge.id == id);
    let point_of = |id: u64| solid.vertices.iter().find(|vertex| vertex.id == id).map(|vertex| vertex.point);
    let reach = REACH_RADII * radius;
    seams.iter().filter(|seam_id| !picked.contains(seam_id)).any(|seam_id| {
        let Some(seam) = edge_of(*seam_id) else { return false };
        let seam_vertices = [seam.start_vertex_id, seam.end_vertex_id];
        let ends: Vec<Vec3> = picked
            .iter()
            .filter_map(|id| edge_of(*id))
            .flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id])
            .filter(|vertex| !seam_vertices.contains(vertex))
            .filter_map(point_of)
            .collect();
        seam_vertices.iter().filter_map(|vertex| point_of(*vertex)).any(|at| ends.iter().any(|end| end.sub(at).length() <= reach))
    })
}

/// The plain round `plain` under the seam-ball stop `mode` ([`stop_mode`]).
pub(super) fn round_with_stop(
    mode: crate::blend::network::SeamBallStop,
    solid: &BrepSolid,
    edge_points: &[Vec3],
    edge_names: Option<&[String]>,
    radius: f64,
    name: Option<&str>,
    plain: impl Fn() -> Result<BrepSolid, KernelRefusal>,
) -> Result<BrepSolid, KernelRefusal> {
    use crate::blend::network::{with_seam_ball_stop, SeamBallStop};
    let previous_built = RESEAM_BUILT.with(|flag| flag.replace(false));
    if mode == SeamBallStop::Observe {
        let (result, fired) = with_seam_ball_stop(SeamBallStop::Observe, &plain);
        let by_reseam = RESEAM_BUILT.with(|flag| flag.replace(previous_built));
        let ended = match (&result, by_reseam) {
            (Ok(_), true) => "built by the re-seam rescue",
            (Ok(_), false) => "BUILT WITHOUT THE RE-SEAM",
            (Err(_), _) => "refused",
        };
        let line = format!("{}: stop {}, the full plain round {ended}", census_head(solid, radius), if fired { "FIRES" } else { "idle" });
        if let Ok(path) = brep_geometry::env_read::var("BREP_RESEAM_STOP_CENSUS") {
            use std::io::Write;
            if let Ok(mut file) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
                let _ = writeln!(file, "{line}");
            }
        }
        return result;
    }
    let (first, fired) = with_seam_ball_stop(SeamBallStop::Stop, &plain);
    RESEAM_BUILT.with(|flag| flag.set(previous_built));
    if !fired {
        return first;
    }
    crate::blend::record_count("count.reseam_stop.fired", 1);
    let debug = brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok();
    if debug {
        eprintln!("reseam stop: a flush join's seam ball did not converge; the re-seamed round is asked");
    }
    if let Some(built) = reseamed_round(solid, edge_points, edge_names, radius, name) {
        crate::blend::record_count("count.reseam_stop.built", 1);
        return Ok(built);
    }
    if debug {
        eprintln!("reseam stop: the re-seamed round refused; the plain round runs in full");
    }
    let previous = RESEAM_REFUSED.with(|refused| refused.replace(true));
    let result = plain();
    RESEAM_REFUSED.with(|refused| refused.set(previous));
    result
}

/// `BREP_FILLET_PERIODIC_RESEAM_FIRST` (default OFF; `=1` on): when the
/// trigger holds, the round is tried on the re-seamed body BEFORE the plain
/// round, which then runs only if that refused. Off, a body that builds
/// today is never re-seamed.
pub(super) fn reseam_first_on() -> bool {
    switch!(live "BREP_FILLET_PERIODIC_RESEAM_FIRST", false)
}

/// The round on the re-seamed body, asked before the plain round: `Some`
/// only with [`reseam_first_on`], the trigger holding and a valid body.
///
/// `BREP_PERIODIC_RESEAM_CENSUS=<file>` (diagnostic, switch on or off): for
/// every selection the trigger holds for, the plain round and the re-seamed
/// round are both built and one line is appended comparing them (outcome,
/// volume and area, face and edge counts, face and edge names).
pub(super) fn round_first(solid: &BrepSolid, edge_points: &[Vec3], edge_names: Option<&[String]>, radius: f64, name: Option<&str>) -> Option<BrepSolid> {
    let first = reseam_first_on();
    let census = brep_geometry::env_read::var("BREP_PERIODIC_RESEAM_CENSUS").ok();
    if !periodic_reseam_on() || (!first && census.is_none()) {
        return None;
    }
    let debug = brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok();
    let found = {
        let _timing = crate::blend::BlendTimer::start("timing.periodic_reseam_scan_ms");
        reseamed_selection(solid, edge_points, edge_names, radius, debug)
    };
    let (scratch, points, names, extents) = found?;
    crate::blend::record_count("count.periodic_reseam.first_trigger", 1);
    let reseamed = {
        let _timing = crate::blend::BlendTimer::start("timing.periodic_reseam_round_ms");
        super::consumed_edge_trim::with_extents(&extents, || {
            super::edges::fillet_edges_on_supports(&scratch, &points, names.as_deref(), radius, false, name, true)
        })
        .ok()
            .filter(|built| built.validate().is_empty())
    };
    if let Some(path) = census {
        let plain = super::edges::fillet_edges_on_supports(solid, edge_points, edge_names, radius, false, name, true);
        let line = census_line(solid, radius, plain.as_ref().ok(), reseamed.as_ref());
        use std::io::Write;
        if let Ok(mut file) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
            let _ = writeln!(file, "{line}");
        }
    }
    if first {
        if reseamed.is_some() {
            crate::blend::record_count("count.periodic_reseam.built", 1);
        }
        reseamed
    } else {
        None
    }
}

/// One census line: how the plain and the re-seamed rounds compare.
fn census_head(solid: &BrepSolid, radius: f64) -> String {
    let at = solid.vertices.first().map(|vertex| vertex.point).unwrap_or(Vec3::new(0.0, 0.0, 0.0));
    format!(
        "reseam census: body {} faces / {} edges (first vertex {:.6},{:.6},{:.6}) r {radius}",
        solid.shells.iter().map(|shell| shell.faces.len()).sum::<usize>(),
        solid.edges.len(),
        at.x,
        at.y,
        at.z
    )
}

fn census_line(solid: &BrepSolid, radius: f64, plain: Option<&BrepSolid>, reseamed: Option<&BrepSolid>) -> String {
    let head = census_head(solid, radius);
    let read = |body: &BrepSolid| {
        let mass = crate::solid_mass_properties(body).ok();
        let mut faces: Vec<String> = body.shells.iter().flat_map(|shell| &shell.faces).map(|face| face.name.clone().unwrap_or_default()).collect();
        faces.sort();
        let mut edges: Vec<String> = body.edges.iter().map(|edge| edge.name.clone().unwrap_or_default()).collect();
        edges.sort();
        (mass.map_or(f64::NAN, |m| m.volume), mass.map_or(f64::NAN, |m| m.surface_area), faces, edges)
    };
    match (plain, reseamed) {
        (None, None) => format!("{head}: both refused"),
        (Some(_), None) => format!("{head}: PLAIN BUILT, RESEAMED REFUSED"),
        (None, Some(_)) => format!("{head}: plain refused, reseamed built"),
        (Some(plain), Some(reseamed)) => {
            let (pv, pa, pf, pe) = read(plain);
            let (rv, ra, rf, re) = read(reseamed);
            let same = ((rv - pv) / pv).abs() <= 1e-9 && ((ra - pa) / pa).abs() <= 1e-9 && pf == rf && pe == re;
            format!(
                "{head}: both built, {} (volume {pv:.9} / {rv:.9}, area {pa:.9} / {ra:.9}, faces {} / {}, edges {} / {}, face names {}, edge names {})",
                if same { "SAME" } else { "DIFFERENT" },
                pf.len(),
                rf.len(),
                pe.len(),
                re.len(),
                if pf == rf { "equal" } else { "differ" },
                if pe == re { "equal" } else { "differ" }
            )
        }
    }
}

/// One selected rim piece kept by its extent: (pick point, stop, other end).
type Extent = (Vec3, Vec3, Vec3);

/// The scratch body with every seam in reach moved, the selection on it,
/// and the extents of the selected rim pieces the re-cut left alone in
/// their rim (`BREP_FILLET_CONSUMED_EDGE_RESEAM`; empty without it).
#[allow(clippy::type_complexity)]
fn reseamed_selection(
    solid: &BrepSolid,
    edge_points: &[Vec3],
    edge_names: Option<&[String]>,
    radius: f64,
    debug: bool,
) -> Option<(BrepSolid, Vec<Vec3>, Option<Vec<String>>, Vec<Extent>)> {
    if !(radius > 0.0) || edge_points.is_empty() {
        return None;
    }
    let picked: Vec<u64> = edge_points.iter().map(|point| resolve_edge_by_point(solid, *point).ok()).collect::<Option<_>>()?;
    let edge_of = |id: u64| solid.edges.iter().find(|edge| edge.id == id);
    let point_of = |id: u64| solid.vertices.iter().find(|vertex| vertex.id == id).map(|vertex| vertex.point);
    let mut scratch = solid.clone();
    // Per moved two-edge rim: its two edge ids.
    let mut rims: Vec<[u64; 2]> = Vec::new();
    let mut moved_any = false;
    let face_ids: Vec<u64> = solid.shells.iter().flat_map(|shell| &shell.faces).map(|face| face.id).collect();
    for face_id in face_ids {
        let face = solid.shells.iter().flat_map(|shell| &shell.faces).find(|face| face.id == face_id)?;
        let coedges: Vec<&CoedgeRecord> = face.loops.iter().flat_map(|loop_record| &loop_record.coedges).collect();
        let Some(seam_id) = coedges.iter().map(|coedge| coedge.edge_id).find(|id| coedges.iter().filter(|other| other.edge_id == *id).count() == 2) else {
            continue;
        };
        if picked.contains(&seam_id) {
            continue;
        }
        let seam = edge_of(seam_id)?;
        let seam_vertices = [seam.start_vertex_id, seam.end_vertex_id];
        if seam_vertices[0] == seam_vertices[1] {
            continue;
        }
        // The ends of the selected edges, other than the seam's own vertices
        // (they are what moves).
        let mut ends: Vec<Vec3> = Vec::new();
        for id in &picked {
            let edge = edge_of(*id)?;
            for vertex in [edge.start_vertex_id, edge.end_vertex_id] {
                if !seam_vertices.contains(&vertex) {
                    ends.push(point_of(vertex)?);
                }
            }
        }
        let reach = REACH_RADII * radius;
        let in_reach = seam_vertices.iter().any(|vertex| point_of(*vertex).is_some_and(|at| ends.iter().any(|end| end.sub(at).length() <= reach)));
        if ends.is_empty() || !in_reach {
            continue;
        }
        match reseam_face(&scratch, face_id, seam_id, &ends) {
            Ok((body, moved)) => {
                if debug {
                    eprintln!("periodic reseam: face {face_id}'s seam edge {seam_id} moved out of the corners' reach");
                }
                scratch = body;
                rims.extend(moved);
                moved_any = true;
            }
            Err(why) => {
                if debug {
                    eprintln!("periodic reseam: face {face_id}'s seam edge {seam_id} is in reach but not moved: {why}");
                }
            }
        }
    }
    if !moved_any {
        return None;
    }
    // The scratch body is the same solid: only its parametrisation moved.
    let (before, after) = (crate::solid_mass_properties(solid).ok()?, crate::solid_mass_properties(&scratch).ok()?);
    let near = |a: f64, b: f64| (a - b).abs() <= 1e-9 * a.abs().max(b.abs()).max(1e-300);
    if !near(before.volume, after.volume) || !near(before.surface_area, after.surface_area) {
        if debug {
            eprintln!(
                "periodic reseam: the re-seamed body is not the same solid (volume {:.12} / {:.12}, area {:.12} / {:.12})",
                before.volume, after.volume, before.surface_area, after.surface_area
            );
        }
        return None;
    }
    // The selection on the scratch body: a pick on a re-cut rim piece names
    // the piece of the same id, at its middle; both pieces of a rim or
    // neither must be selected, else the selection would change.
    let mut points = Vec::with_capacity(edge_points.len());
    let mut extents: Vec<Extent> = Vec::new();
    for (point, id) in edge_points.iter().zip(&picked) {
        match rims.iter().find(|pair| pair.contains(id)) {
            Some(pair) => {
                if !pair.iter().all(|piece| picked.contains(piece)) {
                    // With the switch, the piece stays selected by its own
                    // pick point and extent: from its other end to the old
                    // seam vertex it shares with the unselected piece. The
                    // round stops there (`consumed_edge_trim`).
                    if super::consumed_edge_trim::reseam_enabled() {
                        if let Some(extent) = piece_extent(solid, *id, pair, *point) {
                            if debug {
                                eprintln!("periodic reseam: one piece of the re-cut rim {pair:?} is selected: it keeps its extent, stop {:?}", extent.1);
                            }
                            extents.push(extent);
                            points.push(*point);
                            continue;
                        }
                    }
                    if debug {
                        eprintln!("periodic reseam: only one piece of the re-cut rim {pair:?} is selected");
                    }
                    return None;
                }
                let edge = scratch.edges.iter().find(|edge| edge.id == *id)?;
                points.push(edge.curve.evaluate(0.5 * (edge.t0 + edge.t1)).ok()?);
            }
            None => points.push(*point),
        }
    }
    for (point, id) in points.iter().zip(&picked) {
        let found = resolve_edge_by_point(&scratch, *point).ok()?;
        // A piece kept by its extent may resolve to either re-cut piece.
        let bits = |p: &Vec3| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
        let kept = extents.iter().any(|extent| bits(&extent.0) == bits(point));
        let pair = rims.iter().find(|pair| pair.contains(id));
        if found != *id && !(kept && pair.is_some_and(|pair| pair.contains(&found))) {
            return None;
        }
    }
    crate::blend::record_count("count.periodic_reseam.moved", 1);
    Some((scratch, points, edge_names.map(<[String]>::to_vec), extents))
}

/// The extent of selected piece `id` of the re-cut rim `pair` on `solid`:
/// (pick, the vertex it shares with the other piece, its other vertex).
/// `None` unless the two pieces share exactly one vertex.
fn piece_extent(solid: &BrepSolid, id: u64, pair: &[u64; 2], pick: Vec3) -> Option<Extent> {
    let other = *pair.iter().find(|piece| **piece != id)?;
    let edge = solid.edges.iter().find(|edge| edge.id == id)?;
    let mate = solid.edges.iter().find(|edge| edge.id == other)?;
    let own = [edge.start_vertex_id, edge.end_vertex_id];
    let theirs = [mate.start_vertex_id, mate.end_vertex_id];
    let shared: Vec<u64> = own.iter().copied().filter(|v| theirs.contains(v)).collect();
    let [seam] = shared.as_slice() else { return None };
    let far = *own.iter().find(|v| *v != seam)?;
    let point_of = |id: u64| solid.vertices.iter().find(|vertex| vertex.id == id).map(|vertex| vertex.point);
    Some((pick, point_of(*seam)?, point_of(far)?))
}

fn uv(curve: &NurbsCurve, q: f64) -> Result<(f64, f64), String> {
    let point = curve.evaluate(q)?;
    Ok((point.x, point.y))
}

fn ends_uv(curve: &NurbsCurve) -> Result<[(f64, f64); 2], String> {
    let [q0, q1] = curve.domain()?;
    Ok([uv(curve, q0)?, uv(curve, q1)?])
}

/// `curve` (a pcurve, homogeneous poles) moved by `du` in u.
fn shifted(curve: &NurbsCurve, du: f64) -> NurbsCurve {
    let mut moved = curve.clone();
    for pole in moved.control_points_mut() {
        pole.x += du * pole.w;
    }
    moved
}

/// The u values of `SAMPLES + 1` even stations of a pcurve.
fn u_samples(curve: &NurbsCurve) -> Result<Vec<(f64, f64)>, String> {
    let [q0, q1] = curve.domain()?;
    (0..=SAMPLES)
        .map(|k| {
            let q = q0 + (q1 - q0) * k as f64 / SAMPLES as f64;
            Ok((q, uv(curve, q)?.0))
        })
        .collect()
}

/// Where the pcurve's u passes `target` strictly inside it, or `None` when it
/// does not. Refuses two passes, and a trim that touches the line without
/// crossing it. A station that lands on the line is bracketed by its
/// neighbours off it.
fn crossing(curve: &NurbsCurve, target: f64, tolerance: f64) -> Result<Option<f64>, String> {
    let samples = u_samples(curve)?;
    // The stations off the line, with their side.
    let off: Vec<(usize, f64)> = samples.iter().enumerate().filter(|(_, (_, u))| (u - target).abs() > tolerance).map(|(k, (_, u))| (k, u - target)).collect();
    let mut found: Option<f64> = None;
    for pair in off.windows(2) {
        let ((ka, fa), (kb, fb)) = (pair[0], pair[1]);
        if fa * fb > 0.0 {
            if kb > ka + 1 {
                return Err(format!("a trim touches the new seam line u = {target:.6}"));
            }
            continue;
        }
        if found.is_some() {
            return Err(format!("a trim crosses the new seam line u = {target:.6} twice"));
        }
        let (mut qa, mut qb) = (samples[ka].0, samples[kb].0);
        for _ in 0..100 {
            let middle = 0.5 * (qa + qb);
            if (uv(curve, middle)?.0 - target) * fa > 0.0 {
                qa = middle;
            } else {
                qb = middle;
            }
        }
        found = Some(0.5 * (qa + qb));
    }
    Ok(found)
}

/// `curve` moved by whole periods so that its middle lies in `[low, low + period)`.
fn into_window(curve: &NurbsCurve, low: f64, period: f64) -> Result<NurbsCurve, String> {
    let [q0, q1] = curve.domain()?;
    let middle = uv(curve, 0.5 * (q0 + q1))?.0;
    let turns = ((middle - low) / period).floor();
    Ok(if turns == 0.0 { curve.clone() } else { shifted(curve, -turns * period) })
}

/// The edge's curve over its range, run the way `forward` says.
fn traversal(edge: &EdgeRecord, forward: bool) -> Result<NurbsCurve, String> {
    let [c0, c1] = edge.curve.domain()?;
    let span = (c1 - c0).abs().max(1.0);
    let mut curve = edge.curve.clone();
    if edge.t1 < c1 - 1e-12 * span {
        curve = curve.split(edge.t1)?.0;
    }
    if edge.t0 > c0 + 1e-12 * span {
        curve = curve.split(edge.t0)?.1;
    }
    if forward { Ok(curve) } else { curve.reversed() }
}

/// `piece`, cut from a rim whose edge curve `was` is a circle, written again
/// as the circle itself from the piece's start (`make_arc`): the same points,
/// in the standard circle's parameters, so it stays a circle downstream (a
/// STEP CIRCLE, not a re-cut B-spline). Any other piece is returned as it is.
fn as_circle(was: &NurbsCurve, piece: NurbsCurve) -> NurbsCurve {
    let rebuilt = || -> Option<NurbsCurve> {
        let [w0, w1] = was.domain().ok()?;
        let [p0, p1] = piece.domain().ok()?;
        let scale = was.control_points.iter().filter_map(|pole| pole.point().ok()).fold(1.0_f64, |most, point| most.max(point.length()));
        let tolerance = 1e-9 * scale;
        crate::recognize_circle(was, w0, w1, tolerance)?;
        let circle = crate::recognize_circle(&piece, p0, p1, tolerance)?;
        let start = piece.evaluate(p0).ok()?;
        let end = piece.evaluate(p1).ok()?;
        let ahead = piece.evaluate(p0 + 0.25 * (p1 - p0)).ok()?;
        let x_axis = start.sub(circle.centre).normalized().ok()?;
        let normal = x_axis.cross(ahead.sub(circle.centre)).normalized().ok()?;
        let y_axis = normal.cross(x_axis);
        let sweep = if end.sub(start).length() <= tolerance {
            std::f64::consts::TAU
        } else {
            let closing = end.sub(circle.centre);
            let angle = closing.dot(y_axis).atan2(closing.dot(x_axis));
            if angle <= 0.0 { angle + std::f64::consts::TAU } else { angle }
        };
        let arc = crate::make_arc(circle.centre, x_axis, y_axis, circle.radius, 0.0, sweep).ok()?;
        let [a0, a1] = arc.domain().ok()?;
        let same = (0..=32).all(|index| {
            let point = arc.evaluate(a0 + (a1 - a0) * index as f64 / 32.0);
            point.ok().and_then(|point| crate::project_point_to_curve(&piece, point).ok()).is_some_and(|projection| projection.distance <= tolerance)
        });
        let ends = arc.evaluate(a0).ok()?.sub(start).length() <= tolerance && arc.evaluate(a1).ok()?.sub(end).length() <= tolerance;
        (same && ends).then_some(arc)
    };
    rebuilt().unwrap_or(piece)
}

/// `curve` cut at `q` and rejoined to start there (a closed curve).
fn started_at(curve: &NurbsCurve, q: f64) -> Result<NurbsCurve, String> {
    let (before, after) = curve.split(q)?;
    crate::join_curve_chain(&[after, before])
}

/// `surface`, closed in u, with its chart starting at the full-multiplicity
/// knot `cut`: the part past `cut` keeps its parameters and the part before
/// it follows one period later. Exact.
fn chart_from(surface: &NurbsSurface, cut: f64, period: f64) -> Result<NurbsSurface, String> {
    let (before, after) = crate::split_surface(surface, false, cut)?;
    let degree = surface.degree_u;
    let (first, second) = (&after, &before);
    let last = first.control_points.last().ok_or("empty net")?;
    let start = second.control_points.first().ok_or("empty net")?;
    let scale = last.iter().map(|pole| pole.x.abs().max(pole.y.abs()).max(pole.z.abs())).fold(1.0, f64::max);
    if last.len() != start.len()
        || last.iter().zip(start).any(|(p, q)| (p.x - q.x).abs() + (p.y - q.y).abs() + (p.z - q.z).abs() + (p.w - q.w).abs() > 1e-12 * scale)
    {
        return Err("the chart's two ends are not the same poles".into());
    }
    let mut knots: Vec<f64> = first.knots_u[..first.knots_u.len() - 1].to_vec();
    knots.extend(second.knots_u[degree + 1..].iter().map(|knot| knot + period));
    // The chart runs over the surface's own domain again, from the new seam:
    // a rotation of the same poles by whole spans (for a surface of
    // revolution, a turn of its frame about the axis), so a recognised
    // analytic carrier stays one. Knots land on the old values.
    let start = surface.knots_u[0];
    for knot in &mut knots {
        let moved = *knot - cut + start;
        *knot = surface.knots_u.iter().copied().find(|old| (old - moved).abs() <= 1e-12 * period).unwrap_or(moved);
    }
    let mut net: Vec<Vec<Vec4>> = first.control_points.clone();
    net.extend(second.control_points[1..].iter().cloned());
    NurbsSurface::new(surface.degree_u, surface.degree_v, knots, surface.knots_v.clone(), net)
}

/// `face_id`'s seam `seam_id` moved to the chart's knot line farthest from
/// `ends`; the body and the two-edge rims re-cut.
fn reseam_face(solid: &BrepSolid, face_id: u64, seam_id: u64, ends: &[Vec3]) -> Result<(BrepSolid, Vec<[u64; 2]>), String> {
    let face = solid.shells.iter().flat_map(|shell| &shell.faces).find(|face| face.id == face_id).ok_or("no face")?;
    let surface = &face.surface;
    if face.surface.degree_u == 0 {
        return Err("a degenerate chart".into());
    }
    let [u0, u1] = surface.domain_u()?;
    let period = u1 - u0;
    let tolerance = 1e-9 * period;
    let seam = solid.edges.iter().find(|edge| edge.id == seam_id).ok_or("no seam edge")?;
    // Its two uses: constant u, at the two ends of the chart.
    let uses: Vec<&CoedgeRecord> = face.loops.iter().flat_map(|loop_record| &loop_record.coedges).filter(|coedge| coedge.edge_id == seam_id).collect();
    if uses.len() != 2 {
        return Err("the seam is not used twice".into());
    }
    for coedge in &uses {
        let [a, b] = ends_uv(&coedge.pcurve)?;
        let samples = u_samples(&coedge.pcurve)?;
        let on_end = |u: f64| (u - u0).abs() <= tolerance || (u - u1).abs() <= tolerance;
        if (a.0 - b.0).abs() > tolerance || !on_end(a.0) || samples.iter().any(|(_, u)| (u - a.0).abs() > tolerance) {
            return Err("the seam is not a u line at an end of the chart".into());
        }
    }
    let seam_v: Vec<(u64, f64)> = {
        let [a, b] = ends_uv(&uses[0].pcurve)?;
        let start = solid.vertices.iter().find(|vertex| vertex.id == seam.start_vertex_id).ok_or("no vertex")?.point;
        let at_a = surface.evaluate(a.0, a.1)?;
        if at_a.sub(start).length() <= surface.evaluate(b.0, b.1)?.sub(start).length() {
            vec![(seam.start_vertex_id, a.1), (seam.end_vertex_id, b.1)]
        } else {
            vec![(seam.start_vertex_id, b.1), (seam.end_vertex_id, a.1)]
        }
    };
    // The candidate lines: interior knots of full multiplicity.
    let degree = surface.degree_u;
    let mut candidates: Vec<f64> = Vec::new();
    for knot in &surface.knots_u {
        let count = surface.knots_u.iter().filter(|other| (*other - knot).abs() <= tolerance).count();
        if count >= degree && *knot > u0 + tolerance && *knot < u1 - tolerance && !candidates.iter().any(|c| (c - knot).abs() <= tolerance) {
            candidates.push(*knot);
        }
    }
    let score = |u: f64| -> Result<f64, String> {
        let mut nearest = f64::INFINITY;
        for (_, v) in &seam_v {
            let at = surface.evaluate(u, *v)?;
            for end in ends {
                nearest = nearest.min(end.sub(at).length());
            }
        }
        Ok(nearest)
    };
    let current = score(u0)?;
    // The coedges of the face that are not the seam's, and which of them end
    // at a seam vertex (the rims the new line may cross).
    let edge_of = |id: u64| solid.edges.iter().find(|edge| edge.id == id);
    let vertices_of = |coedge: &CoedgeRecord| -> Result<(u64, u64), String> {
        let edge = edge_of(coedge.edge_id).ok_or("no edge")?;
        Ok(if coedge.forward { (edge.start_vertex_id, edge.end_vertex_id) } else { (edge.end_vertex_id, edge.start_vertex_id) })
    };
    let others: Vec<&CoedgeRecord> = face.loops.iter().flat_map(|loop_record| &loop_record.coedges).filter(|coedge| coedge.edge_id != seam_id).collect();
    let mut ranked: Vec<(f64, f64)> = Vec::new();
    for candidate in candidates {
        ranked.push((score(candidate)?, candidate));
    }
    ranked.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut chosen: Option<(f64, Vec<(u64, f64)>)> = None;
    'candidates: for (value, candidate) in ranked {
        if value <= current {
            break;
        }
        // Only a rim coedge at a seam vertex may cross the line, once each.
        let mut crossings: Vec<(u64, f64)> = Vec::new();
        for coedge in &others {
            match crossing(&coedge.pcurve, candidate, tolerance) {
                Ok(None) => {}
                Ok(Some(q)) => {
                    let (from, to) = vertices_of(coedge)?;
                    if !seam_v.iter().any(|(vertex, _)| *vertex == from || *vertex == to) {
                        continue 'candidates;
                    }
                    crossings.push((coedge.id, q));
                }
                Err(_) => continue 'candidates,
            }
        }
        if crossings.len() != 2 {
            continue;
        }
        chosen = Some((candidate, crossings));
        break;
    }
    let (cut, crossings) = chosen.ok_or("no knot line farther from the corners crosses the face only at its rims")?;
    // Where each rim crosses the new line, read on its own trim: the new
    // seam vertex there, and its v on the new line.
    let mut new_ends: Vec<(u64, Vec3, f64)> = Vec::new();
    for (vertex, _) in &seam_v {
        let mut found: Option<(Vec3, f64)> = None;
        for (coedge_id, q) in &crossings {
            let coedge = others.iter().find(|coedge| coedge.id == *coedge_id).ok_or("no coedge")?;
            let (from, to) = vertices_of(coedge)?;
            if from == *vertex || to == *vertex {
                let (u, v) = uv(&coedge.pcurve, *q)?;
                found = Some((surface.evaluate(u, v)?, v));
            }
        }
        let (point, v) = found.ok_or("a seam vertex's rim does not cross the new line")?;
        new_ends.push((*vertex, point, v));
    }
    let low = cut;
    let new_surface = chart_from(surface, cut, period)?;
    let mut body = solid.clone();
    let mut moved_rims: Vec<[u64; 2]> = Vec::new();
    let band = crate::KernelTolerances::for_solid(solid, 1e-7).pcurve_consistency;
    // The face's coedges, by id, rewritten below.
    let mut face_pcurves: rustc_hash::FxHashMap<u64, NurbsCurve> = rustc_hash::FxHashMap::default();
    // Other faces' coedges of re-cut edges: (face id, coedge id) -> pcurve.
    let mut other_pcurves: rustc_hash::FxHashMap<(u64, u64), NurbsCurve> = rustc_hash::FxHashMap::default();
    let face_of = |id: u64| solid.shells.iter().flat_map(|shell| &shell.faces).find(|face| face.id == id);
    let uses_elsewhere = |edge_id: u64| -> Vec<(u64, &CoedgeRecord)> {
        solid
            .shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .filter(|other| other.id != face_id)
            .flat_map(|other| other.loops.iter().flat_map(|loop_record| &loop_record.coedges).map(move |coedge| (other.id, coedge)))
            .filter(|(_, coedge)| coedge.edge_id == edge_id)
            .collect()
    };
    // The new seam point stands on the rim's own curve (read on the face's
    // trim); the rim's 3D curve must pass within this of it.
    let on_rim = |target: Vec3| 1e-8 * (1.0 + target.length());
    for (vertex, target, _) in &new_ends {
        let (vertex, target) = (vertex, *target);
        let at_vertex: Vec<&CoedgeRecord> = others
            .iter()
            .copied()
            .filter(|coedge| vertices_of(coedge).is_ok_and(|(from, to)| from == *vertex || to == *vertex))
            .collect();
        let edges_at: Vec<u64> = solid
            .edges
            .iter()
            .filter(|edge| edge.id != seam_id && (edge.start_vertex_id == *vertex || edge.end_vertex_id == *vertex))
            .map(|edge| edge.id)
            .collect();
        match (at_vertex.as_slice(), edges_at.as_slice()) {
            // A closed rim, started again at the new line.
            ([rim], [rim_edge]) if *rim_edge == rim.edge_id => {
                let rim: &CoedgeRecord = rim;
                let edge = edge_of(rim.edge_id).ok_or("no rim edge")?;
                if edge.start_vertex_id != edge.end_vertex_id || edge.degenerate {
                    return Err("a one-edge rim that is not closed".into());
                }
                let q = crossing(&rim.pcurve, cut, tolerance)?.ok_or("the closed rim does not cross the new line")?;
                let (head, tail) = rim.pcurve.split(q)?;
                let [_, tail_end] = ends_uv(&tail)?;
                let [head_start, _] = ends_uv(&head)?;
                let tail = shifted(&tail, head_start.0 - tail_end.0);
                let joined = into_window(&crate::join_curve_chain(&[tail, head])?, low, period)?;
                face_pcurves.insert(rim.id, joined);
                let full = traversal(edge, true)?;
                let t = crate::project_point_to_curve(&full, target)?;
                if t.distance > on_rim(target) {
                    return Err(format!("the new seam point is {:.3e} off the closed rim", t.distance));
                }
                let curve = as_circle(&full, started_at(&full, t.u)?);
                for (other, coedge) in uses_elsewhere(edge.id) {
                    let carrier = &face_of(other).ok_or("no face")?.surface;
                    let [q0, q1] = coedge.pcurve.domain()?;
                    let along = (t.u - full.domain()?[0]) / (full.domain()?[1] - full.domain()?[0]);
                    let seed = if coedge.forward { q0 + (q1 - q0) * along } else { q1 - (q1 - q0) * along };
                    let q = crate::blend::edge::trim_parameter_at_point(carrier, &coedge.pcurve, seed, target, band).map_err(|refusal| refusal.to_string())?;
                    other_pcurves.insert((other, coedge.id), started_at(&coedge.pcurve, q)?);
                }
                let record = body.edges.iter_mut().find(|record| record.id == edge.id).ok_or("no rim edge")?;
                let [d0, d1] = curve.domain()?;
                record.curve = curve;
                record.t0 = d0;
                record.t1 = d1;
            }
            // Two rim edges through the vertex: joined, cut at the new line.
            ([x, y], [_, _]) => {
                let (x, y): (&CoedgeRecord, &CoedgeRecord) = (x, y);
                let (first, second) = if vertices_of(x)?.1 == *vertex { (x, y) } else { (y, x) };
                if vertices_of(first)?.1 != *vertex || vertices_of(second)?.0 != *vertex || first.edge_id == second.edge_id {
                    return Err("the rim at a seam vertex is not two edges through it".into());
                }
                let (edge_a, edge_b) = (edge_of(first.edge_id).ok_or("no edge")?, edge_of(second.edge_id).ok_or("no edge")?);
                if edge_a.degenerate || edge_b.degenerate {
                    return Err("a degenerate rim edge".into());
                }
                // Both edges border the same other face, run end to start
                // there too (reversed).
                let elsewhere_a = uses_elsewhere(edge_a.id);
                let elsewhere_b = uses_elsewhere(edge_b.id);
                let ([(face_g, use_a)], [(face_g_b, use_b)]) = (elsewhere_a.as_slice(), elsewhere_b.as_slice()) else {
                    return Err("a rim edge without exactly one other face".into());
                };
                if face_g != face_g_b {
                    return Err("the two rim edges border different faces".into());
                }
                // In the face: first's pcurve then second's, a period on.
                let [_, first_end] = ends_uv(&first.pcurve)?;
                let [second_start, _] = ends_uv(&second.pcurve)?;
                let run = crate::join_curve_chain(&[first.pcurve.clone(), shifted(&second.pcurve, first_end.0 - second_start.0)])?;
                let span = u_samples(&run)?;
                let (low_u, high_u) = span.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), (_, u)| (a.min(*u), b.max(*u)));
                let turns = ((low_u - cut) / period).ceil();
                let line = cut + turns * period;
                if !(line > low_u + tolerance && line < high_u - tolerance) {
                    return Err("the joined rim does not cross the new line".into());
                }
                let q = crossing(&run, line, tolerance)?.ok_or("the joined rim does not cross the new line")?;
                let (head, tail) = run.split(q)?;
                face_pcurves.insert(first.id, into_window(&head, low, period)?);
                face_pcurves.insert(second.id, into_window(&tail, low, period)?);
                // In 3D, along the face's traversal.
                let joined = crate::join_curve_chain(&[traversal(edge_a, first.forward)?, traversal(edge_b, second.forward)?])?;
                let t = crate::project_point_to_curve(&joined, target)?;
                if t.distance > on_rim(target) {
                    return Err(format!("the new seam point is {:.3e} off the joined rim", t.distance));
                }
                let (piece_a, piece_b) = joined.split(t.u)?;
                for (edge, coedge, piece) in [(edge_a, first, piece_a), (edge_b, second, piece_b)] {
                    let curve = as_circle(&edge.curve, if coedge.forward { piece } else { piece.reversed()? });
                    let [d0, d1] = curve.domain()?;
                    let record = body.edges.iter_mut().find(|record| record.id == edge.id).ok_or("no rim edge")?;
                    record.curve = curve;
                    record.t0 = d0;
                    record.t1 = d1;
                }
                // The other face runs second's use, then first's.
                let carrier = &face_of(*face_g).ok_or("no face")?.surface;
                let other_run = crate::join_curve_chain(&[use_b.pcurve.clone(), use_a.pcurve.clone()])?;
                let [r0, r1] = other_run.domain()?;
                let [j0, j1] = joined.domain()?;
                let seed = r1 - (r1 - r0) * (t.u - j0) / (j1 - j0);
                let r = crate::blend::edge::trim_parameter_at_point(carrier, &other_run, seed, target, band).map_err(|refusal| refusal.to_string())?;
                let (other_head, other_tail) = other_run.split(r)?;
                other_pcurves.insert((*face_g, use_b.id), other_head);
                other_pcurves.insert((*face_g, use_a.id), other_tail);
                moved_rims.push([edge_a.id, edge_b.id]);
            }
            _ => return Err("a seam vertex that is not a rim of one closed edge or two edges".into()),
        }
        body.vertices.iter_mut().find(|record| record.id == *vertex).ok_or("no vertex")?.point = target;
    }
    // The seam: the new chart's first line, between its two vertices.
    {
        let line = NurbsCurve::new(new_surface.degree_v, new_surface.knots_v.clone(), new_surface.control_points.first().ok_or("empty net")?.clone())?;
        let (v_start, v_end) = (new_ends[0].2, new_ends[1].2);
        let [l0, l1] = line.domain()?;
        let (low_v, high_v) = (v_start.min(v_end), v_start.max(v_end));
        let mut piece = line;
        if high_v < l1 - tolerance {
            piece = piece.split(high_v)?.0;
        }
        if low_v > l0 + tolerance {
            piece = piece.split(low_v)?.1;
        }
        let curve = if v_start <= v_end { piece } else { piece.reversed()? };
        let [d0, d1] = curve.domain()?;
        let record = body.edges.iter_mut().find(|record| record.id == seam_id).ok_or("no seam")?;
        record.curve = curve;
        record.t0 = d0;
        record.t1 = d1;
        for coedge in &uses {
            let [a, _] = ends_uv(&coedge.pcurve)?;
            let to = if (a.0 - u0).abs() <= tolerance { cut } else { cut + period };
            face_pcurves.insert(coedge.id, shifted(&coedge.pcurve, to - a.0));
        }
    }
    // Every other trim of the face: moved a period on when it lay before the line.
    for coedge in &others {
        if !face_pcurves.contains_key(&coedge.id) {
            if crossing(&coedge.pcurve, cut, tolerance)?.is_some() {
                return Err("a trim crosses the new line".into());
            }
            face_pcurves.insert(coedge.id, into_window(&coedge.pcurve, low, period)?);
        }
    }
    // The trims were laid out on the chart from `cut`; the chart itself runs
    // from the surface's own start.
    let back = u0 - cut;
    for shell in &mut body.shells {
        for record in &mut shell.faces {
            if record.id == face_id {
                record.surface = new_surface.clone();
                for coedge in record.loops.iter_mut().flat_map(|loop_record| &mut loop_record.coedges) {
                    coedge.pcurve = shifted(face_pcurves.get(&coedge.id).ok_or("a trim of the face was not moved")?, back);
                }
            } else {
                let id = record.id;
                for coedge in record.loops.iter_mut().flat_map(|loop_record| &mut loop_record.coedges) {
                    if let Some(pcurve) = other_pcurves.get(&(id, coedge.id)) {
                        coedge.pcurve = pcurve.clone();
                    }
                }
            }
        }
    }
    if surface.analytic().is_some() != new_surface.analytic().is_some() {
        return Err("the turned chart is no longer recognised as the analytic carrier it was".into());
    }
    body.mass_properties_cache = Default::default();
    let issues = body.validate();
    if !issues.is_empty() {
        return Err(format!("the re-seamed body does not validate: {issues:?}"));
    }
    Ok((body, moved_rims))
}
