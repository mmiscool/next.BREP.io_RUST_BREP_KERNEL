//! Bound the optional binary fold after an n-ary assembly failure. Exact
//! attempts do not count. The fold shares one sweep of perturbations,
//! independent of the machine, operand count or nesting of binary retries.
use crate::{env_read::Mode, KernelRefusal};
use std::cell::Cell;

#[derive(Clone, Copy)]
struct Progress {
    mode: Mode,
    attempts: usize,
    stop: Option<usize>,
    late_successes: usize,
}

thread_local! {
    static FOLD: Cell<Option<Progress>> = const { Cell::new(None) };
}

struct Restore(Option<Progress>);
impl Drop for Restore {
    fn drop(&mut self) {
        FOLD.with(|slot| slot.set(self.0));
    }
}

pub(super) fn recover<T>(
    mode: Mode,
    original: KernelRefusal,
    fold: impl FnOnce() -> Option<T>,
) -> Result<T, KernelRefusal> {
    if mode == Mode::Off {
        return fold().ok_or(original);
    }
    let progress = Progress {
        mode,
        attempts: 0,
        stop: None,
        late_successes: 0,
    };
    let _restore = Restore(FOLD.with(|slot| slot.replace(Some(progress))));
    let answer = fold();
    if let Some(state) = FOLD.with(Cell::get) {
        if let Some(n) = state.stop {
            if mode == Mode::Check {
                eprintln!("perturb budget check: would_stop={n} attempts={} late_successes={} recovered={}",
                    state.attempts, state.late_successes, answer.is_some());
            } else {
                // The original failure is authoritative even if a secondary
                // recovery (such as windowing) produced another candidate.
                if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                    eprintln!("perturb budget: stopped={n}");
                }
                return Err(original.with_message(|why| {
                    format!("{why}; binary recovery stopped after {n} perturbation attempts")
                }));
            }
        }
    }
    answer.ok_or(original)
}

/// Charge only a trial which can actually start, after skipped directions
/// and failed transforms. The first pass visits each direction once.
pub(super) fn stop_before_trial(directions: usize) -> bool {
    FOLD.with(|slot| {
        let Some(mut state) = slot.get() else {
            return false;
        };
        if state.attempts >= directions {
            state.stop = Some(directions);
            if state.mode == Mode::On {
                slot.set(Some(state));
                return true;
            }
        }
        state.attempts += 1;
        slot.set(Some(state));
        false
    })
}

pub(super) fn accepted() {
    FOLD.with(|slot| {
        if let Some(mut state) = slot.get() {
            if state.stop.is_some() {
                state.late_successes += 1;
                slot.set(Some(state));
            }
        }
    });
}

