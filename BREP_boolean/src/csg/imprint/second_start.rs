//! SECOND START (`BREP_SSI_SECOND_START`, default on; =0 restores the march alone): a face pair the march found nothing for,
//! that provably overlaps, is marched again from a seed on its section, below the start gate.
//!
//! The march starts a trace only where the two surfaces cross at more than
//! `TRANSVERSE_SEED_CROSS` (1e-2): below it a start may lie in a tangency band, where a trace walks
//! noise. Two bodies overlapping by a hair `δ` across curvature radius `r` meet in a loop along
//! which the surfaces never cross at more than about `√(2δ/r)`, so below `δ ≈ 5e-5 r` the march
//! finds no start and the boolean reads the bodies as apart: an empty intersection, a union of two
//! interpenetrating bodies, a cut that removes nothing.
//!
//! What is PROVEN before any seed is offered, and nothing less:
//!
//! * a point `p` of the first face's carrier, found by descending the depth below the second
//!   face's carrier from the deepest of a grid of samples (the grid only finds where to look;
//!   the proof is the point the descent ends on); a depth is read only where the offset to the
//!   foot on the other carrier lies along that carrier's normal, so a point beyond the other
//!   patch's end (its foot on the boundary) is never read as inside;
//! * `p` lies inside the first face's trim, and its projection onto the second face's carrier lies
//!   inside the second face's trim (the test every marched station is clipped by);
//! * `p` lies below the second face, against its outward normal, by more than `DEPTH_BAR`
//!   tolerances: deeper than any tangency band, so a contact the march rightly leaves alone (within
//!   the tolerance) is never seeded.
//!
//! The grid and the descent run on each face's trim window (the surfaces the march itself is
//! given), not on the whole carrier. Before any of it: two windows whose control boxes overlap by
//! less than the depth bar along an axis cannot overlap that deep (a control box holds its
//! surface), and are left as they are. A sample of the grid deeper than a hair (`HAIR`, a
//! thousandth of the window's extent; first on every third row and column against four times the
//! box diagonal) is an overlap with no need of the ascent: the trim check and the walk start from
//! it at once (`Deep`), and the rest of the grid is skipped.
//!
//! A sliver between the CARRIERS that lies outside either trim is therefore never seeded: its
//! deepest point fails the trim test and the pair stays as it was. Only then is a seed found, by
//! walking from `p` on the first face until the depth changes sign and bisecting onto the zero,
//! a point of the first face within a hundredth of the tolerance of the second; and the march
//! runs from it alone with its start admitted down to `√(tol / 2R)` (the bound the explicit-seed
//! option documents: where the corrector still tells a crossing from the band). Both faces are
//! tried as the first.
//!
//! It is asked in two places, and only where nothing else found a section: after the march
//! returned nothing, and at the skip of a pair whose every sample reads tangential (a rod lying
//! on a ring by a hair classifies so), once the supplemental detector has found no transverse curve
//! there; a proven and seeded overlap takes the pair off the skip and into the march, which keeps
//! the branches. A pair with a transverse curve keeps its tangency check, so a tangent node the
//! imprint cannot refine is refused as with the switch off. No pair that marches today changes, and a
//! contact within the tolerance is never proven, so every tangential skip that stands today stands.
//! `BREP_SSI_SECOND_START_CENSUS=<dir>` appends one line per pair it is asked about to
//! `<dir>/second-start-<pid>.txt`: the outcome and the microseconds it took.
use super::*;
use crate::{KernelRefusal, KernelStage, OrRefuse};

/// `BREP_SSI_SECOND_START`: off by default; `=1` marches a provably overlapping pair again.
pub(super) fn second_start_enabled() -> bool {
    crate::switch!("BREP_SSI_SECOND_START", true)
}

/// The overlap must be deeper than this many tolerances to be seeded.
const DEPTH_BAR: f64 = 4.0;
/// Samples a side of the grid the descent starts from.
const GRID: usize = 12;
/// A hair: an overlap no deeper than this fraction of the face window's extent.
const HAIR: f64 = 1e-3;

/// The box of a surface's control points (which holds the surface).
fn control_box(surface: &NurbsSurface) -> Option<[Vec3; 2]> {
    let mut low = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut high = low.scale(-1.0);
    for control in surface.control_points.iter().flatten() {
        let point = control.point().ok()?;
        low = Vec3::new(low.x.min(point.x), low.y.min(point.y), low.z.min(point.z));
        high = Vec3::new(high.x.max(point.x), high.y.max(point.y), high.z.max(point.z));
    }
    Some([low, high])
}

/// Where a pair's second start ended, for the census.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Outcome {
    /// Every sample stands clear of the other face by more than the grid can miss.
    Clear,
    /// The descent ended above the depth bar: touching at most.
    Shallow,
    /// The deepest point, or its projection, lies outside a trim: a sliver of the carriers only.
    OutsideTrim,
    /// Proven, but no seed was found on the section.
    NoSeed,
    /// Proven and seeded from a sample deeper than a hair, without the ascent; the march's
    /// branch count follows.
    Deep,
    /// Proven and seeded; the march's branch count follows.
    Seeded,
}

/// The depth of `point` below `face`'s carrier against the face's outward normal (positive below,
/// that is, inside the body locally), or `None` where the projection or the normal fails, or where
/// the offset to the foot is not along the normal there: a foot on the patch's boundary (the point
/// lies beyond the carrier's end) says nothing about which side of the surface the point is on.
fn depth_below(face: TaggedFace<'_>, surface: &NurbsSurface, point: Vec3) -> Option<f64> {
    let foot = project_point_to_surface(surface, point).ok()?;
    let mut normal = surface.normal(foot.u, foot.v).ok()?;
    if !face.face.same_sense {
        normal = normal.scale(-1.0);
    }
    let offset = point.sub(surface.evaluate(foot.u, foot.v).ok()?);
    let along = offset.dot(normal);
    if offset.sub(normal.scale(along)).length() > 1e-12 + 1e-6 * offset.length() {
        return None;
    }
    Some(-along)
}

thread_local! {
    /// The census's note on each direction tried: the grid's deepest sample, the descent's, and
    /// the grid's extent.
    static NOTE: std::cell::RefCell<String> = const { std::cell::RefCell::new(String::new()) };
}

fn note(text: String) {
    NOTE.with(|cell| cell.borrow_mut().push_str(&text));
}

/// Seeds on the section of `first`'s carrier with `second`'s, from a proven overlap, or why not.
fn seeds_from(
    first: TaggedFace<'_>,
    second: TaggedFace<'_>,
    surface: &NurbsSurface,
    other: &NurbsSurface,
    tolerance: f64,
) -> Result<(Outcome, Vec<Vec3>), KernelRefusal> {
    let ([u0, u1], [v0, v1]) = (
        surface.domain_u().or_refuse(KernelStage::Intersect, "second_start")?,
        surface.domain_v().or_refuse(KernelStage::Intersect, "second_start")?,
    );
    let at = |u: f64, v: f64| surface.evaluate(u.clamp(u0, u1), v.clamp(v0, v1)).ok();
    let depth = |u: f64, v: f64| at(u, v).and_then(|p| depth_below(second, other, p));
    // The grid: where to look, never what is proven.
    let (du, dv) = ((u1 - u0) / GRID as f64, (v1 - v0) / GRID as f64);
    // First every third row and column of it, against the hair of four times the window's box
    // diagonal (the window's size read from its box, where the full grid reads it from its
    // spacing; on an evenly parametrized convex row the box's is the larger, as a convex curve is
    // at most pi times its diameter): from a sample deeper than that the walk starts at once, with
    // neither the rest of the grid nor the ascent.
    let mut start: Option<(f64, f64, f64)> = None;
    if let Some([low, high]) = control_box(surface) {
        let bar = HAIR * 4.0 * high.sub(low).length();
        'coarse: for i in (0..=GRID).step_by(3) {
            for j in (0..=GRID).step_by(3) {
                if let Some(d) = depth(u0 + du * i as f64, v0 + dv * j as f64) {
                    if d > bar {
                        note(format!(" {d:.2e}/deep/box"));
                        start = Some((u0 + du * i as f64, v0 + dv * j as f64, d));
                        break 'coarse;
                    }
                }
            }
        }
    }
    let mut best: Option<(f64, f64, f64)> = start;
    let mut spacing = 0.0f64;
    for i in (0..=GRID).filter(|_| start.is_none()) {
        for j in 0..=GRID {
            let (u, v) = (u0 + du * i as f64, v0 + dv * j as f64);
            let Some(d) = depth(u, v) else { continue };
            if best.is_none_or(|(_, _, b)| d > b) {
                best = Some((u, v, d));
            }
            if let (Some(p), Some(q), Some(r)) = (at(u, v), at(u + du, v), at(u, v + dv)) {
                spacing = spacing.max(q.sub(p).length()).max(r.sub(p).length());
            }
        }
    }
    let Some((mut u, mut v, mut d)) = best else { return Ok((Outcome::Clear, Vec::new())) };
    let grid_depth = d;
    // A grid this coarse can miss a dip of at most about its spacing: farther than that, clear.
    if start.is_none() && d < -spacing {
        return Ok((Outcome::Clear, Vec::new()));
    }
    // Deeper than a hair at a sample: the walk starts there, without the ascent (which serves to
    // find a hair's thin overlap at all).
    let deep = start.is_some() || d > HAIR * spacing * GRID as f64;
    if deep && start.is_none() {
        note(format!(" {grid_depth:.2e}/deep/{:.2e}", spacing * GRID as f64));
    }
    // Descend (ascend the depth) by pattern search in the face's parameters.
    let (mut hu, mut hv) = (du, dv);
    for _ in 0..if deep { 0 } else { 200 } {
        let mut moved = false;
        for (su, sv) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0), (1.0, 1.0), (-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0)] {
            let (cu, cv) = ((u + su * hu).clamp(u0, u1), (v + sv * hv).clamp(v0, v1));
            if let Some(c) = depth(cu, cv) {
                if c > d {
                    (u, v, d) = (cu, cv, c);
                    moved = true;
                }
            }
        }
        if !moved {
            hu *= 0.5;
            hv *= 0.5;
            if hu <= (u1 - u0) * 1e-14 && hv <= (v1 - v0) * 1e-14 {
                break;
            }
        }
    }
    if brep_geometry::env_read::var("BREP_DEBUG_SECOND_START").is_ok() {
        eprintln!("second start {}x{}: deepest {d:.3e} at ({u:.6},{v:.6}) grid spacing {spacing:.3e}", first.face.id, second.face.id);
    }
    if !deep {
        note(format!(" {grid_depth:.2e}/{d:.2e}/{:.2e}", spacing * GRID as f64));
    }
    if d <= DEPTH_BAR * tolerance {
        return Ok((Outcome::Shallow, Vec::new()));
    }
    let Some(deepest) = at(u, v) else { return Ok((Outcome::Shallow, Vec::new())) };
    if !super::sections::inside_both_trims(deepest, first, second)? {
        return Ok((Outcome::OutsideTrim, Vec::new()));
    }
    // Walk out from the deepest point along each parameter direction until the depth changes
    // sign, then bisect onto the zero: a point of this face within 1e-2 tol of the other.
    let mut seeds = Vec::new();
    for (su, sv) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
        let mut step = (du * du + dv * dv).sqrt() * 1e-6;
        let reach = (du * du + dv * dv).sqrt() * 4.0;
        let mut outside = None;
        while step <= reach {
            let (cu, cv) = (u + su * step * du / (du * du + dv * dv).sqrt(), v + sv * step * dv / (du * du + dv * dv).sqrt());
            if cu < u0 || cu > u1 || cv < v0 || cv > v1 {
                break;
            }
            match depth(cu, cv) {
                Some(c) if c < 0.0 => {
                    outside = Some((cu, cv));
                    break;
                }
                _ => step *= 2.0,
            }
        }
        let Some((mut ou, mut ov)) = outside else { continue };
        let (mut iu, mut iv) = (u, v);
        for _ in 0..80 {
            let (mu, mv) = (0.5 * (iu + ou), 0.5 * (iv + ov));
            match depth(mu, mv) {
                Some(c) if c.abs() <= 1e-2 * tolerance => {
                    (iu, iv, ou, ov) = (mu, mv, mu, mv);
                    break;
                }
                Some(c) if c > 0.0 => (iu, iv) = (mu, mv),
                Some(_) => (ou, ov) = (mu, mv),
                None => break,
            }
        }
        if let Some(seed) = at(0.5 * (iu + ou), 0.5 * (iv + ov)) {
            if super::sections::inside_both_trims(seed, first, second)? {
                seeds.push(seed);
            }
        }
    }
    Ok((
        match (seeds.is_empty(), deep) {
            (true, _) => Outcome::NoSeed,
            (false, true) => Outcome::Deep,
            (false, false) => Outcome::Seeded,
        },
        seeds,
    ))
}

/// The second start for a pair the march returned nothing for: its branches, empty where the
/// overlap is not proven (see the module). `options` are the march's own; `scale` the model's.
pub(super) fn second_start(
    first: TaggedFace<'_>,
    second: TaggedFace<'_>,
    first_march: &NurbsSurface,
    second_march: &NurbsSurface,
    options: &SurfaceIntersectionOptions,
    scale: f64,
) -> Result<Vec<crate::SurfaceIntersectionCurve>, KernelRefusal> {
    let started = Instant::now();
    NOTE.with(|cell| cell.borrow_mut().clear());
    let tolerance = options.tolerance;
    // Two windows whose control boxes overlap by less than the depth bar along any axis cannot
    // overlap that deep: nothing to prove, and no descent.
    let boxes = control_box(first_march).zip(control_box(second_march));
    let apart = boxes.is_none_or(|([a0, a1], [b0, b1])| {
        let overlap = |l0: f64, h0: f64, l1: f64, h1: f64| h0.min(h1) - l0.max(l1);
        overlap(a0.x, a1.x, b0.x, b1.x).min(overlap(a0.y, a1.y, b0.y, b1.y)).min(overlap(a0.z, a1.z, b0.z, b1.z)) < DEPTH_BAR * tolerance
    });
    let (mut outcome, mut seeds) = (Outcome::Clear, Vec::new());
    if !apart {
        (outcome, seeds) = seeds_from(first, second, first_march, second_march, tolerance)?;
        if !matches!(outcome, Outcome::Seeded | Outcome::Deep) {
            let (other, other_seeds) = seeds_from(second, first, second_march, first_march, tolerance)?;
            if matches!(other, Outcome::Seeded | Outcome::Deep) || outcome == Outcome::Clear {
                (outcome, seeds) = (other, other_seeds);
            }
        }
    }
    if brep_geometry::env_read::var("BREP_DEBUG_SECOND_START").is_ok() {
        eprintln!("second start {}x{}: {outcome:?}, {} seeds", first.face.id, second.face.id, seeds.len());
    }
    let mut branches = Vec::new();
    if matches!(outcome, Outcome::Seeded | Outcome::Deep) {
        let bound = (tolerance / (2.0 * scale.max(1.0))).sqrt();
        if brep_geometry::env_read::var("BREP_DEBUG_SECOND_START").is_ok() {
            for seed in &seeds {
                let crossing = [first_march, second_march].map(|surface| {
                    project_point_to_surface(surface, *seed).ok().and_then(|foot| surface.normal(foot.u, foot.v).ok().map(|n| (n, foot.distance)))
                });
                if let [Some((na, da)), Some((nb, db))] = crossing {
                    eprintln!("second start seed ({:.6},{:.6},{:.6}): crossing {:.3e} bound {bound:.3e} tol {tolerance:.1e} off {da:.1e}/{db:.1e}", seed.x, seed.y, seed.z, na.cross(nb).length());
                }
            }
        }
        branches = super::work_profile::trace(
            first_march,
            second_march,
            &SurfaceIntersectionOptions { seed_points: seeds, seed_only: true, seed_start_cross: Some(bound), ..options.clone() },
        )
        .unwrap_or_default();
    }
    if let Some(dir) = brep_geometry::env_read::var_os("BREP_SSI_SECOND_START_CENSUS") {
        use std::io::Write;
        let path = std::path::Path::new(&dir).join(format!("second-start-{}.txt", std::process::id()));
        if let Ok(mut file) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
            let line = format!("{:?} {} {}{}\n", outcome, branches.len(), started.elapsed().as_micros(), NOTE.with(|cell| cell.borrow().clone()));
            let _ = file.write_all(line.as_bytes());
        }
    }
    Ok(branches)
}
