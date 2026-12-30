//! Why a fallback route built nothing, when the reason is a corner off its face.
//!
//! The routes tried after a first refusal answer with a body or `None`, and `None` lets the next one
//! run. Where none builds, the user reads the first refusal, which is about something else (an edge
//! the exact tool does not take). A boolean that refused its result for a corner standing off a face
//! (`BREP_ASSEMBLY_VERTEX_OFF_CARRIERS_REFUSED`) is noted here, and [`explained`] tells that instead,
//! once the whole operation has failed.
use crate::{KernelRefusal, RefusalClass};
use std::cell::{Cell, RefCell};

thread_local! {
    static NOTE: RefCell<Option<KernelRefusal>> = const { RefCell::new(None) };
    static DEPTH: Cell<usize> = const { Cell::new(0) };
}

/// The result as the routes read it, a refusal over a corner noted.
pub(super) fn noted<T>(result: Result<T, KernelRefusal>) -> Option<T> {
    result
        .map_err(|refusal| {
            if matches!(&refusal.class, RefusalClass::Internal { what } if what == "vertex_off_carriers") {
                NOTE.with(|note| *note.borrow_mut() = Some(refusal));
            }
        })
        .ok()
}

struct Entered(Option<KernelRefusal>);

impl Drop for Entered {
    fn drop(&mut self) {
        DEPTH.with(|depth| depth.set(depth.get() - 1));
        NOTE.with(|note| *note.borrow_mut() = self.0.take());
    }
}

/// `run`, its refusal given the text of the one noted during it; the class and stage stay, which
/// callers choose their next route by. Only the outermost call does so: a blend asked for by another
/// one keeps its own text and hands the note on. A refusal of the input also keeps its text: it tells
/// the user what to change.
pub(super) fn explained<T>(run: impl FnOnce() -> Result<T, KernelRefusal>) -> Result<T, KernelRefusal> {
    let mut entered = Entered(NOTE.with(|note| note.borrow_mut().take()));
    let outermost = DEPTH.with(|depth| depth.replace(depth.get() + 1)) == 0;
    let result = run();
    match (result, NOTE.with(|note| note.borrow_mut().take())) {
        (Err(refusal), Some(corner)) if outermost => Err(match refusal.class {
            RefusalClass::InvalidInput { .. } => refusal,
            _ => refusal.with_message(|_| corner.message.trim_start_matches("boolean assembly: ").to_string()),
        }),
        (Err(refusal), Some(corner)) => {
            entered.0 = Some(corner);
            Err(refusal)
        }
        (result, _) => result,
    }
}

