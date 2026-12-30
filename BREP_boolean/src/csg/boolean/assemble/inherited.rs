//! The DERIVED inherited-trim challenger (D, 2026-10-05; root's authorization
//! "derived inherited challenger", corrected on review). A
//! boolean output use of an operand's own edge carries the operand's trim
//! restricted to the piece (`csg/edge_split.rs::subcurve_by_fraction`):
//! nothing refits it, and when the file's trim does not track its own edge,
//! the output inherits that. On fixture 25 the operand edges 5 and 9 (shipped
//! edges 2 and 3) stand 3.388e-4 / 8.965e-4 off their curved carriers and their
//! four output uses track their edges only to 1.422e-4 .. 4.262e-4 (every-use
//! control).
//!
//! What may change: only the OUTPUT body's coedge pcurves of an inherited
//! edge. Raw operands, edge curves, ranges, senses, carriers, vertices and
//! endpoints are never written. Inherited means: the edge was created from an
//! operand BOUNDARY source (`Assembler::edge_boundary_key`: the operand and
//! the operand-side edge id AFTER `apply_edge_splits`, printed per decision
//! with the edge's `name`, which splits carry with `_1`/`_2` suffixes back to
//! the raw operand edge) and is not a constructed section
//! (`Assembler::imprint_edges`).
//!
//! ELIGIBLE: two uses on distinct faces, BOTH carriers non-affine (an affine
//! carrier has its exact affine lane and is not this challenger's).
//!
//! READ: every use by `pcurve::common_station_read` (one shared admitted foot
//! per probe, finite readings or it errors) at the probes
//! [`use_probes`]: the pcurves' native spans (endpoints, quarters, 16 interior
//! points) and exact knots, and the EDGE's own native spans clipped to its
//! range and mapped through the use's sense (exact knots, quarters, 16
//! interior points).
//!
//! PAIR, atomic: when EITHER use reads over the bar, BOTH uses get a candidate
//! (the range lane on the edge's own range and sense, aligned to the old
//! trim's period branch, on [0, 1]) and BOTH must be admitted by
//! `pcurve::floor_admits` on the common reader's tracking, deviation and
//! pointwise excess (`pcurve::common_station_read_with_excess`): every reading
//! finite, strictly better tracking, and EITHER a deviation no worse than the
//! old trim's OR the candidate within the original 1e-7 floor on both tracking
//! and excess (the standoff itself is diagnostic only), or the pair is left
//! unchanged. Both on the bar: nothing is done.
//!
//! LOOP and BODY, fail closed: per loop the worst joint gap, read finite at
//! every joint ([`checked_loop_gap`]), may not grow past `max(before, bar)`
//! with every accepted override in place; per body every closed shell's trim
//! vector-area residual must be finite before and after and no worse (under
//! `BREP_REFIT_GROWS_WITHIN_BAR`: by no more than a small part of its bar;
//! [`shell_residuals_admit`]), or every refit trim goes back. An unread
//! reading anywhere declines (nothing in here aborts the operation). The
//! caller's stage transaction (validate, then restore) covers the result too.
//! `BREP_INHERITED_TRIM_REFIT=0` is a diagnostic A/B hatch: nothing is read
//! or changed.

pub use super::joints::{replaced_trim, restore_trims, ReplacedTrim};
use super::vertices::align_period_branch;
pub use crate::{BrepSolid, KernelRefusal, KernelTolerances, NurbsCurve, Vec3};
pub use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};

/// One use's candidate outcome.
#[derive(Clone, Debug)]
pub enum UseRead {
    /// An admitted candidate, with (old tracking, new tracking).
    Admitted(NurbsCurve, f64, f64),
    /// No admitted candidate (named).
    Declined(String),
}

/// The pair decision: every use must carry an admitted candidate, or nothing
/// changes. Returns the indices (into `reads`) to replace.
pub fn edge_decision(reads: &[UseRead]) -> Option<Vec<usize>> {
    if reads.is_empty() || reads.iter().any(|read| matches!(read, UseRead::Declined(_))) {
        return None;
    }
    Some((0..reads.len()).collect())
}


/// The loop admission: both gaps read finite, and the gap does not grow past
/// `max(before, bar)`.
pub fn loop_admits(before: Option<f64>, after: Option<f64>, bar: f64) -> bool {
    matches!((before, after), (Some(b), Some(a)) if b.is_finite() && a.is_finite() && a <= b.max(bar))
}

/// The body admission on the closed shells' trim residual lengths, in shell
/// order: the same number, every one finite before and after, none worse; or,
/// with `part` over 0, worse by no more than that part of the shell's own
/// closure bar ([`grew_within_bar`]).
///
/// A refit moves a trim onto its edge; where the trim's strip cancelled
/// another in the shell's sum, that sum grows by next to nothing. On one
/// measured shell eight trims went from 1.07e-4 mm off their edges to
/// 1.1e-7 and all went back, for a sum of 1.20945e-6 that read 1.20978e-6 mm2
/// after, under a bar of 5.1e-5.
pub fn shell_residuals_admit(before: &[ShellResidual], after: &[ShellResidual], part: f64) -> bool {
    before.len() == after.len()
        && before.iter().zip(after).all(|(b, a)| {
            b.residual.is_finite() && a.residual.is_finite() && (a.residual <= b.residual || grew_within_bar(b, a, part))
        })
}

/// The same shell, scanned to its end both times, grew by at most `part` of
/// its bar and stays under it. A refit moves no edge, so the bar is the same
/// before and after; the smaller is asked, and both have to be numbers.
fn grew_within_bar(before: &ShellResidual, after: &ShellResidual, part: f64) -> bool {
    let bar = before.bar.min(after.bar);
    part > 0.0
        && before.shell == after.shell
        && before.whole
        && after.whole
        && before.bar.is_finite()
        && after.bar.is_finite()
        && bar > 0.0
        && after.residual <= bar
        && after.residual - before.residual <= part * bar
}

/// What the closure scan reads of one closed shell, areas in mm2.
#[derive(Clone, Copy, Debug)]
pub struct ShellResidual {
    pub shell: u64,
    pub residual: f64,
    /// The area bar the shell's closure is read against.
    pub bar: f64,
    /// The scan's own estimate of its integration error.
    pub error: f64,
    /// Every face was read.
    pub whole: bool,
}

impl ShellResidual {
    fn of(shell: &crate::ShellVectorArea) -> Self {
        Self { shell: shell.shell, residual: shell.trim_residual.length(), bar: shell.bar, error: shell.quadrature_error, whole: !shell.gave_up }
    }
}

/// `BREP_REFIT_GROWS_WITHIN_BAR=1`: a batch of refits may raise a shell's
/// closure residual by this part of its bar. Default off: not at all.
fn admitted_growth() -> f64 {
    if crate::switch!("BREP_REFIT_GROWS_WITHIN_BAR", false) { 0.01 } else { 0.0 }
}

/// The worst joint gap around `face`'s loop `loop_index` with `overrides`
/// (coedge index -> pcurve) in place, or None when any joint cannot be read
/// finite (unread is never clean).
pub fn checked_loop_gap(face: &crate::FaceRecord, loop_index: usize, overrides: &HashMap<usize, NurbsCurve>) -> Option<f64> {
    let coedges = &face.loops.get(loop_index)?.coedges;
    let n = coedges.len();
    let mut worst = 0.0f64;
    for i in 0..n {
        let here = overrides.get(&i).unwrap_or(&coedges[i].pcurve);
        let next = overrides.get(&((i + 1) % n)).unwrap_or(&coedges[(i + 1) % n].pcurve);
        let [_, p1] = here.domain().ok()?;
        let [q0, _] = next.domain().ok()?;
        let a = here.evaluate(p1).ok()?;
        let b = next.evaluate(q0).ok()?;
        let ia = face.surface.evaluate_extended(a.x, a.y).ok()?;
        let ib = face.surface.evaluate_extended(b.x, b.y).ok()?;
        let gap = ia.sub(ib).length();
        if !gap.is_finite() {
            return None;
        }
        worst = worst.max(gap);
    }
    Some(worst)
}

/// A cylinder range fit interpolates the analytic projections of its two
/// edge endpoints. Branch repair preserves those stations; periodic alignment
/// changes only their chart branch. Test these fixed endpoints against their
/// loop neighbours before fitting the interior: if either joint would exceed
/// the existing loop bar, the completed candidate would be discarded anyway.
/// Other carriers keep the full fitting and admission path.
pub fn endpoint_join_blocked(
    face: &crate::FaceRecord,
    loop_index: usize,
    coedge_index: usize,
    edge: &crate::topology::EdgeRecord,
    overrides: Option<&HashMap<usize, NurbsCurve>>,
    bar: f64,
) -> bool {
    let Some(analytic @ crate::AnalyticSurface::RuledRevolution { rho0, rho1, .. }) = face.surface.analytic() else {
        return false;
    };
    // A rigidly transformed cylinder's two reconstructed radii can differ
    // by a few ulps. This rounding band excludes cones and their apex repair.
    let radial_rounding = 64.0 * f64::EPSILON * rho0.abs().max(rho1.abs());
    if !(*rho0 > 0.0 && *rho1 > 0.0 && (rho0 - rho1).abs() <= radial_rounding)
        || !matches!(face.surface.closed_directions(), Ok((true, false)))
    {
        return false;
    }
    let coedges = &face.loops[loop_index].coedges;
    let count = coedges.len();
    // A one-coedge loop replaces both sides of its own joint.
    if count < 2 { return false; }
    let forward = coedges[coedge_index].forward;
    for (index, at_end, parameter) in [
        ((coedge_index + count - 1) % count, true, if forward { edge.t0 } else { edge.t1 }),
        ((coedge_index + 1) % count, false, if forward { edge.t1 } else { edge.t0 }),
    ] {
        let trim = overrides.and_then(|m| m.get(&index)).unwrap_or(&coedges[index].pcurve);
        let Ok([start, end]) = trim.domain() else { continue };
        let Ok(uv) = trim.evaluate(if at_end { end } else { start }) else { continue };
        let Ok(neighbour) = face.surface.evaluate_extended(uv.x, uv.y) else { continue };
        let Ok(point) = edge.curve.evaluate(parameter) else { continue };
        let Some(projected) = analytic.project(&face.surface, point) else { continue };
        // Allow rounding from interpolation and periodic chart alignment.
        let rounding = 64.0 * f64::EPSILON * (1.0 + neighbour.length() + projected.point.length());
        let gap = neighbour.sub(projected.point).length();
        // Most unchanged endpoints already meet the bare bar. Only read
        // the whole loop when its existing gap could affect the decision.
        if gap.is_finite() && gap > bar + rounding {
            let Some(before) = checked_loop_gap(face, loop_index, &HashMap::default()) else { continue };
            let allowed = before.max(bar);
            if allowed.is_finite() && gap > allowed + rounding {
                return true;
            }
        }
    }
    false
}

/// `curve` reparameterised affinely onto [0, 1] (the same geometry: the
/// knots mapped, the controls kept), so a restricted trim reads at coedge
/// fractions as the common reader assumes.
pub fn on_unit_domain(curve: &NurbsCurve) -> Option<NurbsCurve> {
    let [q0, q1] = curve.domain().ok()?;
    if !(q1 > q0) {
        return None;
    }
    if q0 == 0.0 && q1 == 1.0 {
        return Some(curve.clone());
    }
    let knots = curve.knots.iter().map(|k| (k - q0) / (q1 - q0)).collect();
    NurbsCurve::new(curve.degree, knots, curve.control_points.clone()).ok()
}

/// The edge's own native probes as coedge fractions: its knots clipped to
/// `[t0, t1]` (with the range ends), and on EVERY span between them the
/// quarter points and 16 interior points; mapped through the use's sense.
pub fn edge_native_fractions(edge: &crate::topology::EdgeRecord, forward: bool) -> Vec<f64> {
    let (low, high) = (edge.t0.min(edge.t1), edge.t0.max(edge.t1));
    let span = edge.t1 - edge.t0;
    if !(span.abs() > 0.0) {
        return Vec::new();
    }
    let mut knots: Vec<f64> = edge.curve.knots.iter().copied().filter(|k| *k >= low && *k <= high).collect();
    knots.push(low);
    knots.push(high);
    knots.sort_by(f64::total_cmp);
    knots.dedup();
    let locals: Vec<f64> = [0.25, 0.5, 0.75].into_iter().chain((1..=16).map(|i| i as f64 / 17.0)).collect();
    let mut ts: Vec<f64> = knots.clone();
    for pair in knots.windows(2).filter(|w| w[1] > w[0]) {
        for &local in &locals {
            ts.push(pair[0] + (pair[1] - pair[0]) * local);
        }
    }
    let mut fractions: Vec<f64> = ts
        .into_iter()
        .map(|t| {
            let along = (t - edge.t0) / span;
            if forward { along } else { 1.0 - along }
        })
        .filter(|f| f.is_finite() && (0.0..=1.0).contains(f))
        .collect();
    fractions.sort_by(f64::total_cmp);
    fractions.dedup();
    fractions
}

/// The probes a use is read at: `curves`' native spans and exact knots plus
/// the edge's own native fractions; finite, in [0, 1], sorted, deduplicated.
fn use_probes(curves: &[&NurbsCurve], edge: &crate::topology::EdgeRecord, forward: bool) -> Option<Vec<f64>> {
    let mut probes = crate::pcurve::native_probe_fractions(curves).ok()?;
    for curve in curves {
        probes.extend(curve.knots.iter().copied());
    }
    probes.extend(edge_native_fractions(edge, forward));
    probes.retain(|f| f.is_finite() && (0.0..=1.0).contains(f));
    probes.sort_by(f64::total_cmp);
    probes.dedup();
    Some(probes)
}

fn edge_point_at(edge: &crate::topology::EdgeRecord, forward: bool) -> impl Fn(f64) -> Result<Vec3, String> + '_ {
    move |fraction: f64| {
        let t = if forward { edge.t0 + fraction * (edge.t1 - edge.t0) } else { edge.t1 - fraction * (edge.t1 - edge.t0) };
        edge.curve.evaluate(t)
    }
}

/// The old trim's tracking at its use's probes, on [0, 1]; None if unread.
/// A memoised tracking bound ([`old_tracking`]) within `bar` answers the same.
pub fn clean_tracking_cached(face: &crate::FaceRecord, edge: &crate::topology::EdgeRecord, coedge: &crate::topology::CoedgeRecord, bar: f64) -> bool {
    let key = crate::mass_properties::coedge_use_identity(&face.surface, &coedge.pcurve, edge, coedge.forward);
    let within = |reading| matches!(crate::reading_memo::lookup(reading, key), Some(Some(value)) if value.is_finite() && value <= bar);
    within(crate::reading_memo::Reading::OldTracking) || within(crate::reading_memo::Reading::OldTrackingBound)
}

/// Reuse the fragmentation proof, with the other operand's full certified
/// box. Unknown provenance, extended trims and uncertified tools stay near.
pub fn separated_faces(solid: &BrepSolid, solids: &HashMap<u8, &BrepSolid>, origins: &[(u64, u8, bool)], tolerance: f64) -> HashSet<u64> {
    if solids.len() != 2 || brep_geometry::env_read::var("BREP_INHERITED_SCOPE_MEMO").as_deref() == Ok("0") { return HashSet::default(); }
    let boxes: HashMap<_, _> = solids.iter().filter(|(_, s)| crate::fragment::bounded_carriers(s))
        .map(|(id, s)| (*id, crate::boolean::operand_bounds(s))).collect();
    let owners: HashMap<_, _> = origins.iter().map(|(face, operand, _)| (*face, *operand)).collect();
    let band = KernelTolerances::for_solid(solid, tolerance).sew_search;
    solid.shells.iter().flat_map(|s| &s.faces).filter(|face| {
        owners.get(&face.id).is_some_and(|owner| boxes.iter().any(|(id, bounds)|
            id != owner && crate::fragment::face_separated(face, *bounds, band)))
    }).map(|f| f.id).collect()
}

#[path = "analytic_bound.rs"]
mod analytic_bound;
#[path = "cylinder_bound.rs"]
mod cylinder_bound;
#[path = "sphere_bound.rs"]
mod sphere_bound;

/// The old trim on [0, 1] and its tracking, or, when the tracking is not
/// memoised and the seeded-foot bound (`pcurve::self_tracking_upper_bound`)
/// already lies within `offer`, that bound: the caller only asks whether the
/// tracking is within `offer`, and where the bound stands the full read
/// succeeds with a tracking no greater, so the answer is the same. The bound
/// occupies a separate memo entry from the exact tracking read.
fn old_tracking(face: &crate::FaceRecord, edge: &crate::topology::EdgeRecord, coedge: &crate::topology::CoedgeRecord, offer: f64) -> Option<(NurbsCurve, f64)> {
    let old = on_unit_domain(&coedge.pcurve)?;
    let key = crate::mass_properties::coedge_use_identity(&face.surface, &coedge.pcurve, edge, coedge.forward);
    if crate::reading_memo::lookup(crate::reading_memo::Reading::OldTracking, key).is_none() {
        // The bound and the seeded tracking read the same seeded feet, so a
        // fresh bound read also yields the seeded tracking (one projection
        // per probe, not two); a memoised bound leaves it to be read below.
        let mut seeded_read: Option<Option<f64>> = None;
        let bound = crate::reading_memo::memoized(crate::reading_memo::Reading::OldTrackingBound, key, || {
            let probes = use_probes(&[&old], edge, coedge.forward)?;
            if crate::switch!("BREP_INHERITED_CYLINDER_BOUND", true) && old.control_points.len() >= 32 {
                if let Some(bound) = cylinder_bound::tracking(&face.surface, &edge_point_at(edge, coedge.forward), &old, &probes, offer) {
                    if crate::imprint::profile_enabled() { profile_line!("assemble.inherited_cylinder_bound probes={}", probes.len()); }
                    return Some(bound);
                }
            }
            let mode = crate::mode_switch!("BREP_INHERITED_SPHERE_BOUND", true);
            if mode != crate::env_read::Mode::Off && old.control_points.len() >= 32 {
                if let Some(bound) = sphere_bound::tracking(mode, &face.surface, &edge_point_at(edge, coedge.forward), &old, &probes, offer) {
                    return Some(bound);
                }
            }
            let (bound, seeded) = crate::pcurve::self_tracking_seeded_reads(&face.surface, &edge_point_at(edge, coedge.forward), &old, &probes);
            seeded_read = Some(seeded);
            bound
        });
        if let Some(bound) = bound.filter(|bound| *bound <= offer) {
            return Some((old, bound));
        }
        // SEEDED TRACKING: a use whose seeded-foot tracking is within the
        // offer reads clean without the global foot. This is a local reading:
        // it answers differently only where the carrier holds a nearer sheet
        // than the trim's own foot. Never memoised.
        let seeded = seeded_read.unwrap_or_else(|| {
            use_probes(&[&old], edge, coedge.forward).and_then(|probes| {
                crate::pcurve::self_tracking_seeded(&face.surface, &edge_point_at(edge, coedge.forward), &old, &probes)
            })
        });
        if let Some(seeded) = seeded.filter(|seeded| *seeded <= offer) {
            return Some((old, seeded));
        }
    }
    // A pure function of this use's content, served from the reading memo
    // when the same use was read before (`reading_memo.rs`).
    let tracking = crate::reading_memo::memoized(
        crate::reading_memo::Reading::OldTracking,
        key,
        || {
            let probes = use_probes(&[&old], edge, coedge.forward)?;
            let evaluate = edge_point_at(edge, coedge.forward);
            let ((tracking, _), _) = crate::pcurve::common_station_read(&face.surface, &evaluate, &old, &old, &probes).ok()?;
            tracking.is_finite().then_some(tracking)
        },
    )?;
    Some((old, tracking))
}


thread_local! {
    /// [`candidate`]'s reading per use, keyed by the use's content
    /// (`coedge_use_identity`: carrier, pcurve, edge curve and range, sense)
    /// and the bar's bits: everything the fit reads. The fillet's cutter
    /// composition hands the same blend-on-blend uses, under new ids, to
    /// boolean after boolean (35 on the sprocket report, every fit
    /// declined or refused at the loop gate). The loop and body gates still
    /// run on a served read. Governed by `reading_memo::memo_on`, bounded by
    /// its capacity and cleared with it.
    pub static CANDIDATE_MEMO: std::cell::RefCell<HashMap<([u64; 2], u64), UseRead>> = std::cell::RefCell::new(HashMap::default());
}

/// Drop every memoised candidate read (`reading_memo::clear`).
pub fn clear_candidate_memo() {
    CANDIDATE_MEMO.with(|memo| memo.borrow_mut().clear());
}

/// [`candidate`], served from [`CANDIDATE_MEMO`] when the same use was read
/// under the same bar; true when served.
pub fn candidate_memoized(face: &crate::FaceRecord, edge: &crate::topology::EdgeRecord, coedge: &crate::topology::CoedgeRecord, old: &NurbsCurve, bar: f64) -> (UseRead, bool) {
    if !crate::reading_memo::memo_on() {
        return (candidate(face, edge, coedge, old, bar), false);
    }
    let key = (crate::mass_properties::coedge_use_identity(&face.surface, &coedge.pcurve, edge, coedge.forward), bar.to_bits());
    if let Some(read) = CANDIDATE_MEMO.with(|memo| memo.borrow().get(&key).cloned()) {
        crate::reading_memo::note(true);
        return (read, true);
    }
    crate::reading_memo::note(false);
    let read = candidate(face, edge, coedge, old, bar);
    CANDIDATE_MEMO.with(|memo| {
        let mut memo = memo.borrow_mut();
        if memo.len() >= crate::reading_memo::capacity() {
            memo.clear();
        }
        memo.insert(key, read.clone());
    });
    (read, false)
}

/// Both trigger readings precede either fit. Keep their exact-input projection
/// memos alive through candidate admission: the fitter's nested scope then
/// shares these feet instead of discarding them before the common read.
/// Unwind the two surface scopes in reverse order; restore the original use
/// order in the returned readings. Fits read immutable geometry and neither
/// use's fit or admission consumes the other's result.
#[derive(Debug)]
pub enum PairRead {
    Unread,
    Clean,
    Candidates(Vec<UseRead>, usize),
}

/// The first use's reading when the second use's candidate already declined
/// the pair ([`read_pair`]).
pub const SKIPPED_FIRST: &str = "not read: the other use declined";

pub fn read_pair(
    faces: [&crate::FaceRecord; 2],
    edge: &crate::topology::EdgeRecord,
    coedges: [&crate::topology::CoedgeRecord; 2],
    bar: f64,
    reuse_feet: bool,
) -> PairRead {
    read_pair_gated(faces, edge, coedges, bar, reuse_feet, || true).expect("an assenting read is never halted")
}

/// [`read_pair`], asking `proceed` before the first candidate fit (with a
/// clean first use, before the far use's fit, after the first use's fit is
/// admitted): when it answers false the read stops there
/// (`None`) and no further fit is made.
pub fn read_pair_gated(
    faces: [&crate::FaceRecord; 2],
    edge: &crate::topology::EdgeRecord,
    coedges: [&crate::topology::CoedgeRecord; 2],
    bar: f64,
    reuse_feet: bool,
    proceed: impl FnOnce() -> bool,
) -> Option<PairRead> {
    // The two tracking reads' feet are kept but not hashed unless a candidate
    // read follows (`pcurve::defer_foot_inserts`): most pairs read clean.
    // A pair is offered for refit only when a use misses its edge by more
    // than the offer margin x the bar ([`REFIT_OFFER_MARGIN`]).
    let offer = bar * REFIT_OFFER_MARGIN;
    let first_feet = reuse_feet.then(|| crate::pcurve::FootMemoScope::open(&faces[0].surface));
    let first = crate::pcurve::defer_foot_inserts(|| old_tracking(faces[0], edge, coedges[0], offer));
    let second_feet = reuse_feet.then(|| crate::pcurve::FootMemoScope::open(&faces[1].surface));
    let second = crate::pcurve::defer_foot_inserts(|| old_tracking(faces[1], edge, coedges[1], offer));
    let (Some((first, first_tracking)), Some((second, second_tracking))) = (first, second) else {
        return Some(PairRead::Unread);
    };
    if first_tracking <= offer && second_tracking <= offer {
        return Some(PairRead::Clean);
    }
    let read_first = || candidate_memoized(faces[0], edge, coedges[0], &first, bar);
    let read_second = || candidate_memoized(faces[1], edge, coedges[1], &second, bar);
    // CLEAN USE FIRST: when only the second use is over the offer, the first
    // already tracks its edge within it, and its candidate must track
    // strictly better to be admitted; such uses typically sit at round-off
    // and are declined, and reading the far use first would pay its fit for
    // nothing. Fit the clean use first and, declined, skip the other: the
    // decision is the same (`edge_decision` needs both). The first use's own
    // feet are back in scope once the second's scope closes; the second use,
    // fitted only when the first is admitted, reads its feet afresh. The
    // clean use's fit is asked of `proceed` only after it is admitted: a
    // declined pair changes nothing whatever the body's scan reads, so the
    // caller's scan is not taken for it (nor can an unreadable scan halt the
    // pass before the far use's fit, the costly one, is made).
    if reuse_feet && first_tracking <= offer {
        drop(second_feet);
        let first = read_first();
        drop(first_feet);
        if matches!(first.0, UseRead::Declined(_)) {
            return Some(PairRead::Candidates(vec![first.0, UseRead::Declined(SKIPPED_FIRST.into())], usize::from(first.1)));
        }
        if !proceed() {
            return None;
        }
        let second = read_second();
        return Some(PairRead::Candidates(vec![first.0, second.0], usize::from(first.1) + usize::from(second.1)));
    }
    if !proceed() {
        return None;
    }
    let (first, second) = if reuse_feet {
        let second = read_second();
        drop(second_feet);
        // `edge_decision` leaves the pair unchanged when EITHER use declines,
        // so once the second use's candidate is declined the first use's fit
        // and common read cannot change the decision: skip them (the
        // elephant's sphere-side trims, already within 1e-8, declined while
        // the fitted side's read cost 110-120 ms, 2026-11-02).
        // The placeholder is never admitted and never memoised.
        if matches!(second.0, UseRead::Declined(_)) {
            drop(first_feet);
            return Some(PairRead::Candidates(vec![UseRead::Declined(SKIPPED_FIRST.into()), second.0], usize::from(second.1)));
        }
        let first = read_first();
        drop(first_feet);
        (first, second)
    } else {
        // The original ordering remains the independent test oracle.
        (read_first(), read_second())
    };
    Some(PairRead::Candidates(vec![first.0, second.0], usize::from(first.1) + usize::from(second.1)))
}


/// A pair whose uses already track their edge within TWICE the bar is not
/// offered for refit. A trim a hair over the bar gains nothing a refit can
/// show, and the closed-shell gate that admits the batch reads the whole
/// body twice: on a CNC raster every cut offered the same ~6-30 such pairs
/// (tracking 1.0-1.24e-7 against 1e-7) and the gate refused them every time,
/// after two 0.75-1.4 s readings of a 330-face body. The decision reads only
/// the pair's own tracking, so it is the same whatever ran before. Twice the
/// bar stays four orders inside validation's own pcurve acceptance (its floor
/// is 4e-3, `KernelTolerances::pcurve_acceptance`).
const REFIT_OFFER_MARGIN: f64 = 2.0;

fn candidate(face: &crate::FaceRecord, edge: &crate::topology::EdgeRecord, coedge: &crate::topology::CoedgeRecord, old: &NurbsCurve, bar: f64) -> UseRead {

    let forward = coedge.forward;
    let Ok(fit) = crate::fit_pcurve_on_surface_range(&face.surface, &edge.curve, edge.t0, edge.t1, forward, bar) else {
        return UseRead::Declined("range lane refused".into());
    };
    if !(fit.report.residual.is_finite() && fit.report.off_surface.is_finite()) {
        return UseRead::Declined("range lane report not finite".into());
    }
    let standoff = fit.report.off_surface;
    let Ok(new) = align_period_branch(&face.surface, fit.curve, old) else { return UseRead::Declined("period branch".into()) };
    if !matches!(new.domain(), Ok([a, b]) if a == 0.0 && b == 1.0) {
        return UseRead::Declined("candidate not on [0, 1]".into());
    }
    let Some(probes) = use_probes(&[old, &new], edge, forward) else { return UseRead::Declined("common probes unreadable".into()) };
    let evaluate = edge_point_at(edge, forward);
    match crate::pcurve::common_station_read_with_excess(&face.surface, &evaluate, old, &new, &probes) {
        Ok((o, n)) if crate::pcurve::floor_admits(o, n) => UseRead::Admitted(new, o[0], n[0]),
        Ok((o, n)) => UseRead::Declined(format!(
            "tracking {:.3e} -> {:.3e}, deviation {:.3e} -> {:.3e}, excess {:.3e} -> {:.3e} (standoff {standoff:.3e}, diagnostic)",
            o[0], n[0], o[1], n[1], o[2], n[2]
        )),
        Err(error) => UseRead::Declined(format!("common read: {error}")),
    }
}

/// Debug only. Per SHELL (by id), an UNWEIGHTED mean of the old and new trim
/// images of that shell's moves in `order`, 33 fractions per move: a rough
/// location of where that shell's strips sit, not an area-weighted centroid.
/// A shell whose images cannot all be read finite maps to None.
fn strip_centroids(solid: &BrepSolid, order: &[(usize, usize, usize)], accepted: &HashMap<(usize, usize), HashMap<usize, NurbsCurve>>) -> HashMap<u64, Option<Vec3>> {
    let mut faces: Vec<(u64, &crate::FaceRecord)> = Vec::new();
    for shell in &solid.shells {
        for face in &shell.faces {
            faces.push((shell.id, face));
        }
    }
    let mut sums: HashMap<u64, Option<(Vec3, usize)>> = HashMap::default();
    for &(face_index, loop_index, coedge_index) in order {
        let Some(&(shell_id, face)) = faces.get(face_index) else { continue };
        let entry = sums.entry(shell_id).or_insert(Some((Vec3::default(), 0)));
        let read = (|| -> Option<(Vec3, usize)> {
            let old = &face.loops.get(loop_index)?.coedges.get(coedge_index)?.pcurve;
            let new = accepted.get(&(face_index, loop_index))?.get(&coedge_index)?;
            let ([o0, o1], [n0, n1]) = (old.domain().ok()?, new.domain().ok()?);
            let (mut sum, mut count) = (Vec3::default(), 0usize);
            for k in 0..=32 {
                let f = k as f64 / 32.0;
                for (curve, a, b) in [(old, o0, o1), (new, n0, n1)] {
                    let uv = curve.evaluate(a + (b - a) * f).ok()?;
                    let point = face.surface.evaluate_extended(uv.x, uv.y).ok()?;
                    if !(point.x.is_finite() && point.y.is_finite() && point.z.is_finite()) {
                        return None;
                    }
                    sum = sum.add(point);
                    count += 1;
                }
            }
            Some((sum, count))
        })();
        *entry = match (*entry, read) {
            (Some((total, n)), Some((sum, count))) => Some((total.add(sum), n + count)),
            _ => None,
        };
    }
    let finite = |p: Vec3| p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
    sums.into_iter()
        .map(|(id, sum)| (id, sum.and_then(|(total, n)| (n > 0).then(|| total.scale(1.0 / n as f64))).filter(|mean| finite(*mean))))
        .collect()
}

/// Debug only. One closed shell as the trace reads it at ONE moment: its trim
/// residual vector, edge length (the shell's edge set, for correspondence)
/// and the volume reference `mass_properties::shell_volume_reference` takes
/// (the first face's first trim start; mirrored here, not shared), None when
/// that reference cannot be read finite.
struct ShellTraceRead {
    closed: bool,
    residual: Vec3,
    edge_length: f64,
    reference: Option<Vec3>,
}

/// Debug only. Every shell's [`ShellTraceRead`], by shell id, or None when
/// the scan is unreadable.
fn shell_trace_reads(solid: &BrepSolid) -> Option<HashMap<u64, ShellTraceRead>> {
    let report = crate::shell_vector_areas(solid);
    if !report.unreadable.is_empty() {
        return None;
    }
    let finite = |p: Vec3| p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
    Some(
        report
            .shells
            .iter()
            .map(|shell| {
                // `mass_properties::shell_volume_reference` takes the FIRST
                // face's first trim start when it reads finite, and otherwise
                // falls back (that face's surface midpoint, then a control
                // point) before trying the next face. Only its first branch is
                // mirrored: the reference is claimed only when the first
                // face's first trim start reads finite; otherwise unread.
                let reference = solid.shells.iter().find(|s| s.id == shell.shell).and_then(|s| {
                    let face = s.faces.first()?;
                    let coedge = face.loops.first()?.coedges.first()?;
                    let [q0, _] = coedge.pcurve.domain().ok()?;
                    let uv = coedge.pcurve.evaluate(q0).ok()?;
                    face.surface.evaluate(uv.x, uv.y).ok()
                });
                (shell.shell, ShellTraceRead { closed: shell.closed, residual: shell.trim_residual, edge_length: shell.edge_length, reference: reference.filter(|c| finite(*c)) })
            })
            .collect(),
    )
}

/// Debug only, deciding nothing, and NOT a volume. A body whose trims do not
/// close has a divergence-theorem volume that depends on its reference point
/// c: V(c) = V(0) - c . R / 3, with R the trims' vector-area residual. A move
/// changes R by its strips' vector area dR = R_after - R_before, and V(0) by
/// the strips' own flux, which for thin strips is APPROXIMATELY x . dR / 3
/// with x where the strips sit. So the volume the kernel reports moves by
/// APPROXIMATELY x . dR / 3 - (c_after . R_after - c_before . R_before) / 3.
/// Printed per closed shell, matched BY SHELL ID with the same closedness
/// and the bit-identical edge length (the same edge set: this stage writes
/// pcurves only), every read finite or the shell is reported unread: R
/// before and after, dR, c before and after, x (the UNWEIGHTED image mean of
/// [`strip_centroids`]) and that approximate predictor, labelled as such.
/// Every derived term must be finite, or nothing is predicted. The 'after'
/// read is the TRIAL state, before the challenger's shell gate, which may
/// roll it back. The reference mirrors only the first branch of
/// `shell_volume_reference` (first face, first trim start); otherwise
/// unread. Omitted and named: the strips' flux covariance about x, the
/// closure's chord terms and the quadrature error. It infers nothing about
/// the physical volume.
fn volume_reference_trace(before: &Option<HashMap<u64, ShellTraceRead>>, after: &Option<HashMap<u64, ShellTraceRead>>, centroids: &HashMap<u64, Option<Vec3>>) {
    let (Some(before), Some(after)) = (before, after) else {
        eprintln!("inherited: volume-reference trace: the closure scan is unreadable before or after; nothing predicted");
        return;
    };
    let finite = |p: Vec3| p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
    let mut ids: Vec<u64> = before.keys().copied().collect();
    ids.sort_unstable();
    for id in ids {
        let b = &before[&id];
        if !b.closed {
            continue;
        }
        let Some(a) = after.get(&id) else {
            eprintln!("inherited: volume-reference trace shell {id}: absent after the moves; unread");
            continue;
        };
        if !b.edge_length.is_finite() || a.closed != b.closed || a.edge_length.to_bits() != b.edge_length.to_bits() {
            eprintln!("inherited: volume-reference trace shell {id}: closedness or edge set differs before/after (edge length {:e} vs {:e}); unread", b.edge_length, a.edge_length);
            continue;
        }
        let centroid = centroids.get(&id).copied().flatten();
        match (b.reference, a.reference, centroid) {
            (Some(cb), Some(ca), Some(x)) if finite(b.residual) && finite(a.residual) => {
                let dr = a.residual.sub(b.residual);
                let strips = x.dot(dr) / 3.0;
                let reference_term = (ca.dot(a.residual) - cb.dot(b.residual)) / 3.0;
                let predicted = strips - reference_term;
                if !(finite(dr) && strips.is_finite() && reference_term.is_finite() && predicted.is_finite()) {
                    eprintln!("inherited: volume-reference trace shell {id}: a derived term is non-finite; nothing predicted");
                    continue;
                }
                eprintln!(
                    "inherited: volume-reference trace shell {id} (APPROXIMATE, not a volume; 'after' is the TRIAL state before the shell gate, which may roll it back): R {:?} -> {:?}, dR {dr:?}; reference c {cb:?} -> {ca:?}{}; strip image mean (unweighted) x {x:?}; x.dR/3 {strips:.6e} - (c_after.R_after - c_before.R_before)/3 {reference_term:.6e} = predicted change {predicted:.6e}; NOT included: the strips' flux covariance (sum of (x_i - x).dA_i, uncontrolled), the closure's chord terms and the vector-area quadrature error",
                    b.residual, a.residual,
                    if cb.x.to_bits() == ca.x.to_bits() && cb.y.to_bits() == ca.y.to_bits() && cb.z.to_bits() == ca.z.to_bits() { " (unchanged)" } else { " (MOVED)" }
                );
            }
            _ => eprintln!("inherited: volume-reference trace shell {id}: a residual, reference or strip location is unread or non-finite; nothing predicted"),
        }
    }
}


/// Distant edges may reuse a clean content reading, but an unseen or changed
/// imported trim must still be challenged. Distance alone certifies no repair.
/// The body is read early (see [`challenge_inherited_trims_scoped`]), and
/// the pass makes up to eight fresh candidate fits (memo-served readings do not count) before it asks for the body's
/// closure scan. The pass writes nothing to the body before its end, which
/// reads the scan when it has not been taken, so only the cost moves: a pass
/// whose fits are all declined or refused at the loop gate never scans (on
/// nist-ctc-02 1.0 s of 1.1 s of such scans, on benchy 0.74 s, a 1368-face
/// body scanned 0.45 s for one pair), and an unreadable body, which halts at
/// the scan, wastes at most eight fits (the helmet fitted 113, 23.5 s).
const INHERITED_SCAN_FIT_BUDGET: usize = 8;

pub fn challenge_inherited_trims_scoped(
    solid: &mut BrepSolid,
    tolerance: f64,
    boundary: &HashMap<u64, (u8, u64)>,
    constructed: &HashSet<u64>,
    enabled: bool,
    scope: Option<&HashSet<u64>>,
    separated: Option<&HashSet<u64>>,
) -> Result<Vec<ReplacedTrim>, KernelRefusal> {
    if !enabled {
        return Ok(Vec::new());
    }
    let policy = KernelTolerances::for_solid(solid, 1e-7);
    let bar = policy.model.min(tolerance.max(1e-12));
    let debug = brep_geometry::env_read::var("BREP_DEBUG_BOOL").is_ok() || brep_geometry::env_read::var("BREP_DEBUG_JOINTS").is_ok();
    let faces: Vec<&crate::FaceRecord> = solid.shells.iter().flat_map(|shell| &shell.faces).collect();
    let mut uses: HashMap<u64, Vec<(usize, usize, usize)>> = HashMap::default();
    for (face_index, face) in faces.iter().enumerate() {
        for (loop_index, loop_record) in face.loops.iter().enumerate() {
            for (coedge_index, coedge) in loop_record.coedges.iter().enumerate() {
                uses.entry(coedge.edge_id).or_default().push((face_index, loop_index, coedge_index));
            }
        }
    }
    let mut edges: Vec<&crate::topology::EdgeRecord> = solid.edges.iter().collect();
    edges.sort_by_key(|edge| edge.id);
    // Accepted overrides, per loop: (face index, loop index) -> coedge index -> pcurve.
    let mut accepted: HashMap<(usize, usize), HashMap<usize, NurbsCurve>> = HashMap::default();
    let mut order: Vec<(usize, usize, usize)> = Vec::new();
    let profile = crate::imprint::profile_enabled();
    let before_memo = crate::reading_memo::counts();
    let (mut eligible, mut endpoints, mut tracking, mut candidates) = (0usize, 0usize, 0usize, 0usize);
    let (mut far_reused, mut far_read, mut fits_served) = (0usize, 0usize, 0usize);
    // The body gate below admits the moves only when the closed shells'
    // residuals read finite BEFORE them, and this loop writes nothing to the
    // solid, so that reading is taken once, when the first pair needs a fit
    // (`read_pair_gated` says which).
    // Unreadable, nothing can be admitted: the fits are not made.
    // Profile only: where the pass's time goes (scans, pair reads, loop gates).
    let scan_ms = std::cell::Cell::new(0.0f64);
    let (mut read_ms, mut gate_ms) = (0.0f64, 0.0f64);
    let clock = || profile.then(web_time::Instant::now);
    let since = |start: Option<web_time::Instant>| start.map_or(0.0, |start| start.elapsed().as_secs_f64() * 1000.0);
    let closed_residuals = |solid: &BrepSolid| -> Option<Vec<ShellResidual>> {
        let started = clock();
        let report = crate::shell_vector_areas(solid);
        scan_ms.set(scan_ms.get() + since(started));
        report.unreadable.is_empty().then(|| report.shells.iter().filter(|shell| shell.closed).map(ShellResidual::of).collect())
    };
    let mut before: Option<Option<Vec<ShellResidual>>> = None;
    // INHERITED READ BEFORE FITS: every body is read before its first
    // fit. The read is still lazy (taken only when a pair asks for a fit), and
    // it costs one scan where fits are declined on a readable body. A helmet
    // whose scan is unreadable fitted 113 pairs (23.5 s of a 53 s subtract),
    // admitted 80 and sent every one back at the body gate; read first, the
    // pass halts before any fit and the result is the same bytes.
    let mut halted = false;
    for edge in edges {
        if edge.degenerate || !(edge.t1 != edge.t0) || constructed.contains(&edge.id) {
            continue;
        }
        let Some(&(operand, source_edge)) = boundary.get(&edge.id) else { continue };
        let Some(edge_uses) = uses.get(&edge.id) else { continue };
        if edge_uses.len() != 2 || edge_uses[0].0 == edge_uses[1].0 {
            continue;
        }
        if scope.is_some_and(|scope| edge_uses.iter().all(|&(face_index, _, _)| !scope.contains(&faces[face_index].id))) {
            continue;
        }
        if edge_uses.iter().any(|&(face_index, _, _)| faces[face_index].surface.is_affine().unwrap_or(true)) {
            continue;
        }
        eligible += 1;
        if separated.is_some_and(|far| edge_uses.iter().all(|u| far.contains(&faces[u.0].id))) {
            if edge_uses.iter().all(|u| clean_tracking_cached(faces[u.0], edge, &faces[u.0].loops[u.1].coedges[u.2], bar * REFIT_OFFER_MARGIN)) {
                far_reused += 1;
                continue;
            }
            far_read += 1;
        }
        if edge_uses.iter().any(|&(face_index, loop_index, coedge_index)| {
            endpoints += 1;
            endpoint_join_blocked(faces[face_index], loop_index, coedge_index, edge,
                accepted.get(&(face_index, loop_index)), bar)
        }) {
            if debug {
                eprintln!("inherited: edge {} {:?} (operand {operand} edge {source_edge}) pair left unchanged: the refit's fixed endpoint would open its loop", edge.id, edge.name);
            }
            continue;
        }
        tracking += edge_uses.len();
        let pair_faces = [faces[edge_uses[0].0], faces[edge_uses[1].0]];
        let pair_coedges = [
            &pair_faces[0].loops[edge_uses[0].1].coedges[edge_uses[0].2],
            &pair_faces[1].loops[edge_uses[1].1].coedges[edge_uses[1].2],
        ];
        // SCAN AFTER FITS: the first few fresh fits are made without the
        // scan (`INHERITED_SCAN_FIT_BUDGET`); past them, as before.
        let fresh_fits = candidates - fits_served;
        let proceed = || fresh_fits < INHERITED_SCAN_FIT_BUDGET
            || before.get_or_insert_with(|| closed_residuals(solid)).is_some();
        let read_started = clock();
        let read = read_pair_gated(pair_faces, edge, pair_coedges, bar, true, proceed);
        read_ms += since(read_started);
        let reads = match read {
            None => {
                if debug {
                    eprintln!("inherited: edge {} {:?} (operand {operand} edge {source_edge}): the body's closure scan is unreadable before any move, so no refit can be admitted; no fits are made", edge.id, edge.name);
                }
                halted = true;
                break;
            }
            Some(PairRead::Unread) => {
                if debug {
                    eprintln!("inherited: edge {} {:?} (operand {operand} edge {source_edge}) declined: an old trim is unread", edge.id, edge.name);
                }
                continue;
            }
            Some(PairRead::Clean) => continue,
            Some(PairRead::Candidates(reads, served)) => {
                // Profile only: a use skipped after the other declined is
                // neither fitted nor served.
                candidates += reads.iter().filter(|read| !matches!(read, UseRead::Declined(why) if why == SKIPPED_FIRST)).count();
                fits_served += served;
                reads
            }
        };
        let Some(taken) = edge_decision(&reads) else {
            if debug {
                eprintln!("inherited: edge {} {:?} (operand {operand} edge {source_edge}) pair left unchanged: {reads:?}", edge.id, edge.name);
            }
            continue;
        };
        // The loop gate, with every accepted override plus this pair, read finite.
        let mut trial = accepted.clone();
        for &index in &taken {
            let (face_index, loop_index, coedge_index) = edge_uses[index];
            if let UseRead::Admitted(pcurve, _, _) = &reads[index] {
                trial.entry((face_index, loop_index)).or_default().insert(coedge_index, pcurve.clone());
            }
        }
        let mut opens = None;
        let gate_started = clock();
        for &index in &taken {
            let (face_index, loop_index, _) = edge_uses[index];
            let before = checked_loop_gap(faces[face_index], loop_index, &HashMap::default());
            let after = checked_loop_gap(faces[face_index], loop_index, &trial[&(face_index, loop_index)]);
            if !loop_admits(before, after, bar) {
                opens = Some((faces[face_index].id, before, after));
                break;
            }
        }
        gate_ms += since(gate_started);
        if let Some((face_id, before, after)) = opens {
            if debug {
                eprintln!("inherited: edge {} {:?} (operand {operand} edge {source_edge}) pair left unchanged: face {face_id}'s loop gap {before:?} -> {after:?}", edge.id, edge.name);
            }
            continue;
        }
        if debug {
            for &index in &taken {
                if let UseRead::Admitted(_, old, new) = &reads[index] {
                    eprintln!("inherited: edge {} {:?} (operand {operand} edge {source_edge}) use on face {}: tracking {old:.3e} -> {new:.3e}", edge.id, edge.name, faces[edge_uses[index].0].id);
                }
            }
        }
        for &index in &taken {
            order.push(edge_uses[index]);
        }
        accepted = trial;
    }
    if profile {
        let after = crate::reading_memo::counts();
        profile_line!("assemble.inherited_reads faces={} scoped={} eligible={eligible} far_reused={far_reused} far_read={far_read} endpoints={endpoints} tracking={tracking} candidates={candidates} fits={} fits_served={fits_served} reused={} reread={} halted={halted}",
            faces.len(), scope.map_or(faces.len(), |s| s.len()), candidates - fits_served, after.0 - before_memo.0, after.1 - before_memo.1);
    }
    if profile {
        profile_line!("assemble.inherited_split read_ms={read_ms:.2} gate_ms={gate_ms:.2} scan_before_ms={:.2} accepted_uses={}", scan_ms.get(), order.len());
    }
    drop(faces);
    if halted || order.is_empty() {
        return Ok(Vec::new());
    }
    // Read when the first pair asked for fits (on a body read early).
    let before = before.unwrap_or_else(|| closed_residuals(solid));
    // Unreadable before the moves: nothing can be admitted, so none is made
    // (the same trims the restore below would put back, to the bit).
    if before.is_none() {
        if profile {
            profile_line!("assemble.inherited_gate scan_total_ms={:.2} uses={} admitted=false", scan_ms.get(), order.len());
        }
        return Ok(Vec::new());
    }
    // Debug only, deciding nothing: per-shell strip locations and every
    // shell's residual vector and volume reference BEFORE the moves, for the
    // volume-reference trace below.
    let traced = debug.then(|| (strip_centroids(solid, &order, &accepted), shell_trace_reads(solid)));
    let mut replaced = Vec::with_capacity(order.len());
    for (face_index, loop_index, coedge_index) in order {
        let pcurve = accepted[&(face_index, loop_index)][&coedge_index].clone();
        let face = solid.shells.iter_mut().flat_map(|shell| &mut shell.faces).nth(face_index).expect("face index");
        let previous = std::mem::replace(&mut face.loops[loop_index].coedges[coedge_index].pcurve, pcurve);
        replaced.push(replaced_trim(face_index, loop_index, coedge_index, previous));
    }
    let after = closed_residuals(solid);
    if let Some((centroids, reads_before)) = &traced {
        volume_reference_trace(reads_before, &shell_trace_reads(solid), centroids);
    }
    let admitted = matches!((&before, &after), (Some(b), Some(a)) if shell_residuals_admit(b, a, admitted_growth()));
    if profile {
        profile_line!("assemble.inherited_gate scan_total_ms={:.2} uses={} admitted={admitted}", scan_ms.get(), replaced.len());
    }
    if !admitted {
        if debug {
            eprintln!("inherited: shell trim residuals {before:?} -> {after:?} not admitted; the {} refit trim(s) go back", replaced.len());
        }
        restore_trims(solid, replaced);
        return Ok(Vec::new());
    }
    Ok(replaced)
}
