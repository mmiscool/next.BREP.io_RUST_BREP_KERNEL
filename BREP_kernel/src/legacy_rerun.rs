//! The operation-level legacy rerun for the switches
//! whose decline re-routes work (`BREP_CC_NEWTON_RELATIVE_SINGULAR`,
//! `BREP_CS_SOLVE_RELATIVE_SINGULAR`, `BREP_SSI_OPENING_STEP` and
//! `BREP_NEWTON_RELATIVE_DET`). A newly found hit, branch or foot can lead an operation into a
//! refusal far from the decision; the facade entries for booleans, fillets, chamfers and sweeps
//! then run once more with those switches read off and keep that answer when it passes.
//!
//! Rules (master, 2026-12-19):
//! 1. Inert unless one of those switches is on (`=1`): the default path is one switch read and a
//!    direct call.
//! 2. On a refusal, one rerun with only those switches forced off ([`brep_geometry::tolerance::
//!    legacy_forced` is the shared flag and is not used; [`brep_geometry::relative_floor::
//!    force_legacy`] is read by these four switches alone); the rerun's answer, a build or the
//!    legacy (switches-off) refusal, as `tolerance::legacy_rerun_on_refusal` returns.
//! 3. No rerun after a success: a wrong answer is the switches' own checks' business.
//!
//! The forcing is this thread's ([`force_legacy`]): another operation is never affected. Inside
//! the four operations the only rayon jobs that can reach those switches' reads are the sweep
//! trim's pool rows, which carry the caller's state (`relative_floor::with_forced_state`).
//! [`census`] counts the reruns per entry and how many passed.
use std::sync::atomic::{AtomicUsize, Ordering};

use brep_geometry::relative_floor::{force_legacy, legacy_forced};

/// The facade entry family a rerun is counted under.
#[derive(Clone, Copy)]
pub(crate) enum Entry {
    Boolean,
    Fillet,
    Chamfer,
    Sweep,
}

const ENTRIES: [Entry; 4] = [Entry::Boolean, Entry::Fillet, Entry::Chamfer, Entry::Sweep];

impl Entry {
    fn name(self) -> &'static str {
        match self {
            Entry::Boolean => "boolean",
            Entry::Fillet => "fillet",
            Entry::Chamfer => "chamfer",
            Entry::Sweep => "sweep",
        }
    }
}

static RERUNS: [AtomicUsize; 4] = [const { AtomicUsize::new(0) }; 4];
static PASSED: [AtomicUsize; 4] = [const { AtomicUsize::new(0) }; 4];

/// Per entry family: (name, reruns made, reruns that passed) in this process.
#[doc(hidden)]
pub fn legacy_rerun_census() -> Vec<(&'static str, usize, usize)> {
    ENTRIES
        .iter()
        .map(|entry| {
            let index = *entry as usize;
            (entry.name(), RERUNS[index].load(Ordering::Relaxed), PASSED[index].load(Ordering::Relaxed))
        })
        .collect()
}

/// Runs `run`; see the module rules for when it runs a second time.
pub(crate) fn guarded<T, E>(entry: Entry, run: impl Fn() -> Result<T, E>) -> Result<T, E> {
    if legacy_forced() || !brep_geometry::relative_floor::engaged() {
        return run();
    }
    let first = run();
    if first.is_ok() {
        return first;
    }
    let index = entry as usize;
    RERUNS[index].fetch_add(1, Ordering::Relaxed);
    let rerun = run_forced(&run);
    let passed = rerun.is_ok();
    if passed {
        PASSED[index].fetch_add(1, Ordering::Relaxed);
    }
    if brep_geometry::profile::profile_enabled() {
        brep_geometry::profile_line!("legacy_rerun entry={} passed={passed}", entry.name());
    }
    if crate::switch!("BREP_LEGACY_RERUN_LOG", false) {
        // Unprofiled count for the conformance arms (stderr is the scorer's log).
        eprintln!("legacy_rerun entry={} passed={passed}", entry.name());
    }
    // Master's ruling (2026-12-19): on a double refusal the legacy (switches-off) refusal, so a
    // switch can only turn a refusal into a build, never change which refusal is seen; the same
    // meaning as `tolerance::legacy_rerun_on_refusal`.
    drop(first);
    rerun
}

fn run_forced<T, E>(run: &impl Fn() -> Result<T, E>) -> Result<T, E> {
    let _forced = force_legacy();
    run()
}

