//! The soundness scan's chord and triangle budget (findings
//! topo-brep-props-01, props-13 and the meshing note on `display_chord_tolerance`).
//!
//! (b) `BREP_SOUNDNESS_TRIANGLE_BUDGET` (default off). The scan refuses (`truncated`) a mesh over
//! 400,000 triangles, so a body with many features goes unchecked, and the callers that read a
//! truncated report refuse or drop the operation. With the switch on and the caller's cap left at
//! the default, the cap becomes `max(400_000, 2_000 * faces)`, at most 4 M triangles (memory). A
//! mesh only the budget admits also gets a deterministic work bound: past 50 M candidate triangle
//! pairs the report is `truncated`, as today. A mesh under 400,000 triangles is scanned exactly as
//! today: neither bound reads it.
//!
//! (a) `BREP_SOUNDNESS_CHORD_LOCAL` (mode switch, default off). The scan meshes at the display
//! chord, `1.5e-3 * max|coordinate|`, so a body far from the origin is scanned coarser than its own
//! size can resolve. With the switch on and the caller's chord left at the display chord, the
//! general scan (after every certificate) runs at `min(legacy, 1.5e-3 * K * diagonal)`, K = 32 (the
//! recentre distance, `recentre.rs`), so a body within 32 diagonals of the origin never changes.
//! The finer scan falls back to the legacy scan, run exactly as today, when the diagonal is not
//! finite or zero, the finer tessellation errors, or the finer mesh is truncated. `=check` scans
//! at both chords, returns the legacy report, and logs every crossing or fold one reports and the
//! other does not. `display_chord_tolerance` itself is unchanged (the app display reads it).
use super::{BrepSolid, SelfIntersectionOptions, SelfIntersectionReport};
use crate::env_read::Mode;
use std::sync::atomic::{AtomicUsize, Ordering};

/// The scan's default cap (`SelfIntersectionOptions::default`).
pub(crate) const LEGACY_CAP: usize = 400_000;
const PER_FACE: usize = 2_000;
const CEILING: usize = 4_000_000;
/// Candidate triangle-pair tests a budget-admitted mesh may take.
pub(crate) const PAIR_WORK_BOUND: u64 = 50_000_000;

/// The recentre distance in diagonals (`RECENTRE_FACTOR`).
pub(crate) const K: f64 = 32.0;
const CHORD_FRACTION: f64 = 1.5e-3;

static FINER: AtomicUsize = AtomicUsize::new(0);
static FELL_BACK: AtomicUsize = AtomicUsize::new(0);
static DISAGREED: AtomicUsize = AtomicUsize::new(0);

pub(crate) fn chord_mode() -> Mode {
    crate::mode_switch!("BREP_SOUNDNESS_CHORD_LOCAL", false)
}

/// Chord fires so far: (finer scans kept, fallbacks to the legacy scan, check-mode disagreements).
pub fn chord_census() -> (usize, usize, usize) {
    (FINER.load(Ordering::Relaxed), FELL_BACK.load(Ordering::Relaxed), DISAGREED.load(Ordering::Relaxed))
}

/// The local chord when it is finer than the caller's display chord (None: scan as today).
pub(crate) fn local_chord(solid: &BrepSolid, options: &SelfIntersectionOptions) -> Option<f64> {
    let legacy = crate::display_chord_tolerance(solid, 1.0);
    if options.chord_tolerance.to_bits() != legacy.to_bits() {
        return None;
    }
    let diagonal = body_diagonal(solid);
    if !diagonal.is_finite() || diagonal <= 0.0 {
        return None;
    }
    let local = CHORD_FRACTION * K * diagonal;
    (local < legacy).then_some(local)
}

/// The body's size: the larger of its vertex box and its faces' control hulls (`solid_diagonal`
/// reads vertices alone, which undersizes a cylinder or a torus with one or two seam vertices).
fn body_diagonal(solid: &BrepSolid) -> f64 {
    let mut hull = crate::spatial::Aabb::empty();
    for face in solid.shells.iter().flat_map(|shell| &shell.faces) {
        if let Ok(bounds) = crate::spatial::Aabb::from_surface_controls(&face.surface) {
            hull.include(bounds);
        }
    }
    super::solid_diagonal(solid).max(hull.diagonal())
}

/// The general scan (`full`) at the local chord, per the mode; see the module rules.
pub(crate) fn scan(
    solid: &BrepSolid,
    options: SelfIntersectionOptions,
    full: impl Fn(&BrepSolid, SelfIntersectionOptions) -> Result<SelfIntersectionReport, String>,
) -> Result<SelfIntersectionReport, String> {
    let mode = chord_mode();
    if mode == Mode::Off {
        return full(solid, options);
    }
    let Some(local) = local_chord(solid, &options) else {
        return full(solid, options);
    };
    let finer = SelfIntersectionOptions { chord_tolerance: local, ..options };
    if mode == Mode::On {
        return match full(solid, finer) {
            Ok(report) if !report.truncated => {
                FINER.fetch_add(1, Ordering::Relaxed);
                if crate::profile::profile_enabled() { profile_line!("soundness.chord_local finer chord={local:e} legacy={:e}", options.chord_tolerance); }
                Ok(report)
            }
            other => {
                FELL_BACK.fetch_add(1, Ordering::Relaxed);
                let cause = match &other { Ok(_) => "truncated".to_string(), Err(error) => error.clone() };
                if crate::profile::profile_enabled() { profile_line!("soundness.chord_local fallback chord={local:e} cause={cause}"); }
                full(solid, options)
            }
        };
    }
    let legacy = full(solid, options)?;
    match full(solid, finer) {
        Ok(fine) => {
            let differences = differences(&legacy, &fine);
            if !differences.is_empty() {
                DISAGREED.fetch_add(1, Ordering::Relaxed);
            }
            eprintln!(
                "soundness.chord_local check chord={local:e} legacy={:e} triangles={}/{} truncated={}/{} differences={differences:?}",
                options.chord_tolerance, legacy.triangles, fine.triangles, legacy.truncated, fine.truncated
            );
        }
        Err(error) => eprintln!("soundness.chord_local check chord={local:e} finer scan refused: {error}"),
    }
    Ok(legacy)
}

/// The crossings (face pairs) and folds (faces) one report has and the other does not.
fn differences(legacy: &SelfIntersectionReport, fine: &SelfIntersectionReport) -> Vec<String> {
    let pairs = |report: &SelfIntersectionReport| -> Vec<(u64, u64)> {
        let mut pairs: Vec<_> = report.confirmed.iter().map(|c| (c.face_a.min(c.face_b), c.face_a.max(c.face_b))).collect();
        pairs.sort_unstable();
        pairs.dedup();
        pairs
    };
    let folds = |report: &SelfIntersectionReport| -> Vec<u64> {
        let mut faces: Vec<_> = report.folds.iter().map(|f| f.face).collect();
        faces.sort_unstable();
        faces.dedup();
        faces
    };
    let (a, b) = (pairs(legacy), pairs(fine));
    let (fa, fb) = (folds(legacy), folds(fine));
    let mut out = Vec::new();
    out.extend(a.iter().filter(|p| !b.contains(p)).map(|p| format!("crossing {p:?} legacy only")));
    out.extend(b.iter().filter(|p| !a.contains(p)).map(|p| format!("crossing {p:?} local only")));
    out.extend(fa.iter().filter(|f| !fb.contains(f)).map(|f| format!("fold {f} legacy only")));
    out.extend(fb.iter().filter(|f| !fa.contains(f)).map(|f| format!("fold {f} local only")));
    if legacy.undecided != fine.undecided || legacy.fold_undecided != fine.fold_undecided {
        out.push(format!("undecided {}/{} fold_undecided {}/{}", legacy.undecided, fine.undecided, legacy.fold_undecided, fine.fold_undecided));
    }
    out
}

static ADMITTED: AtomicUsize = AtomicUsize::new(0);
static OVER_BUDGET: AtomicUsize = AtomicUsize::new(0);
static OVER_WORK: AtomicUsize = AtomicUsize::new(0);

pub(crate) fn budget_on() -> bool {
    switch!("BREP_SOUNDNESS_TRIANGLE_BUDGET", false)
}

/// Fires so far: (meshes over the legacy cap the budget admitted, meshes over the budget, admitted
/// meshes stopped by the work bound).
pub fn census() -> (usize, usize, usize) {
    (ADMITTED.load(Ordering::Relaxed), OVER_BUDGET.load(Ordering::Relaxed), OVER_WORK.load(Ordering::Relaxed))
}

/// The cap a scan of `faces` faces reads: the caller's, or (switch on, default cap) the budget.
pub(crate) fn triangle_cap(caller_cap: usize, faces: usize) -> usize {
    if caller_cap != LEGACY_CAP || !budget_on() {
        return caller_cap;
    }
    LEGACY_CAP.max(faces.saturating_mul(PER_FACE).min(CEILING))
}

/// Whether a mesh of `triangles` passes `cap`; counts and logs the budget's decisions.
pub(crate) fn over_cap(triangles: usize, cap: usize, faces: usize, profile: bool) -> bool {
    let over = triangles > cap;
    if cap > LEGACY_CAP && triangles > LEGACY_CAP {
        if over {
            OVER_BUDGET.fetch_add(1, Ordering::Relaxed);
        } else {
            ADMITTED.fetch_add(1, Ordering::Relaxed);
        }
    }
    if over && profile {
        profile_line!("soundness.truncated triangles={triangles} cap={cap} faces={faces}");
    }
    over
}

/// Whether a mesh the budget admitted (`budgeted`: the budget raised the caller's cap) has passed
/// the work bound; never for a mesh within 400,000, nor under a caller's own cap.
pub(crate) fn over_work(budgeted: bool, triangles: usize, pair_tests: u64) -> bool {
    let over = budgeted && triangles > LEGACY_CAP && pair_tests > PAIR_WORK_BOUND;
    if over {
        OVER_WORK.fetch_add(1, Ordering::Relaxed);
    }
    over
}

