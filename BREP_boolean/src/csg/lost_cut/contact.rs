//! Whether the answer a Boolean ships came from an imprint of the two operands as they were given that found no contact.
//!
//! A Boolean has many ways to an answer: closed forms, rungs, windows, other scales, charts and frames, and a run may be thrown away for
//! another. So the mark goes with the answer, in its own diagnostics, and only the one plain return hands it on ([`shipped`]). Contact in any
//! run, and any answer without the mark, silences the call.
use crate::imprint::ImprintResultRecord;
use crate::{BrepSolid, KernelDiagnostics};
use std::cell::Cell;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Seen {
    /// Imprints of the operands as given that found nothing.
    pub empty: usize,
    /// All other imprints, and answers made another way.
    pub other: usize,
}

const MARK: &str = "imprint.no_contact";

thread_local! {
    static SEEN: Cell<Seen> = const { Cell::new(Seen { empty: 0, other: 0 }) };
    /// Whether the answer returned last came by [`shipped`] with the mark.
    static MARKED: Cell<bool> = const { Cell::new(false) };
    /// Where the outermost Boolean's operands are. They are borrowed as long as it runs, so nothing else can be there.
    /// `None` when there are not two, and while nobody listens.
    static GIVEN: Cell<Option<[*const BrepSolid; 2]>> = const { Cell::new(None) };
    static DEPTH: Cell<usize> = const { Cell::new(0) };
}

/// Held by a Boolean while it runs. One entered within another adds to what the outer one saw.
pub(crate) struct Scope;

pub(crate) fn scope<'a>(operands: impl IntoIterator<Item = &'a BrepSolid>) -> Scope {
    if DEPTH.get() == 0 {
        SEEN.set(Seen::default());
        GIVEN.set(None);
        if super::listening() {
            let mut operands = operands.into_iter().map(std::ptr::from_ref);
            if let (Some(first), Some(second), None) = (operands.next(), operands.next(), operands.next()) {
                GIVEN.set(Some([first, second]));
            }
            // A second run after a refused one, which this scope has not seen.
            if brep_geometry::relative_floor::legacy_forced() {
                not_read();
            }
        }
    }
    DEPTH.set(DEPTH.get() + 1);
    Scope
}

impl Drop for Scope {
    fn drop(&mut self) {
        DEPTH.set(DEPTH.get() - 1);
    }
}

/// Whether these are the outermost Boolean's own two operands, and no copy of them, moved, scaled or cut to a window.
pub(crate) fn as_given(first: &BrepSolid, second: &BrepSolid) -> bool {
    GIVEN.get() == Some([std::ptr::from_ref(first), std::ptr::from_ref(second)])
}

/// An imprint ended; an answer made of it carries `diagnostics`.
pub(crate) fn imprinted<E>(record: &Result<ImprintResultRecord, E>, as_given: bool, diagnostics: &mut KernelDiagnostics) {
    if as_given && record.as_ref().is_ok_and(is_empty) {
        diagnostics.count(MARK);
        SEEN.set(Seen { empty: SEEN.get().empty + 1, ..SEEN.get() });
    } else {
        not_read();
    }
}

/// `run`, a Boolean by whichever way answers: it calls [`shipped`] on the plain way only.
pub(crate) fn answered<T, E>(run: impl FnOnce() -> Result<T, E>) -> Result<T, E> {
    MARKED.set(false);
    let answer = run();
    // Taken, so that it cannot speak for the answer of a Boolean around this one.
    if !MARKED.take() && answer.is_ok() {
        not_read();
    }
    answer
}

/// The plain way returns the answer that carries `diagnostics`.
pub(crate) fn shipped(diagnostics: &KernelDiagnostics) {
    MARKED.set(diagnostics.counters.contains_key(MARK));
}

/// An imprint or an answer was made that this check does not read.
pub(crate) fn not_read() {
    SEEN.set(Seen { other: SEEN.get().other + 1, ..SEEN.get() });
}

/// What the last outermost Boolean saw; asked once.
pub(super) fn take() -> Seen {
    SEEN.take()
}


/// Every field is named, so that one added later has to be decided here.
fn is_empty(record: &ImprintResultRecord) -> bool {
    let ImprintResultRecord {
        resolved_rims, vertices, pieces, by_face, edge_splits, barrier_edges, tangent_nodes, section_evidence, cosurface_pairs,
        operand_sliver_regions, tangent_sections,
        // Pairs not proven apart: a question left open, no contact found.
        faces_in_unproved_pairs: _,
    } = record;
    let bare = resolved_rims.is_empty() && vertices.is_empty() && pieces.is_empty() && by_face.iter().all(|face| face.piece_ids.is_empty());
    let untouched = edge_splits.is_empty() && barrier_edges.is_empty() && tangent_nodes.is_empty() && tangent_sections.is_empty();
    bare && untouched && !section_evidence && cosurface_pairs.is_empty() && operand_sliver_regions.is_empty()
}
