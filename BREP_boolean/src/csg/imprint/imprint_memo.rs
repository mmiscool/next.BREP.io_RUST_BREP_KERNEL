//! `BREP_IMPRINT_MEMO` (default on, `=0` off; read once): a whole imprint reused
//! across operations on the same ordered operand pair.
//!
//! A board case runs about ten booleans on one operand pair (a ∪ b, a ∩ b,
//! a ∖ b, again, ...), and the imprint of (a, b) does not depend on the
//! operation: on 400 random strict board cases 54% of imprint time was an
//! exact repeat of an earlier imprint in the same process. A miss builds the
//! imprint inside its own pcurve and polyline fit-ledger scopes and keeps the
//! record with what the imprint left for its caller ([`Effects`]: both
//! ledgers, which the boolean reports, and the rescue firings it reads right
//! after); a hit returns a clone of the record and leaves those effects again.
//! Nothing else an imprint does reaches a caller: the cull and skip counters
//! are read by tests only, the second-start note feeds a census file, the
//! work counts and profiles are `BREP_PROFILE` only, and every other
//! thread-local it touches is a pure memo.
//!
//! The key is a 128-bit content hash of both solids walked from their nets
//! and topology (every id, kind, vertex, curve and surface bit, imported
//! flag, loop and cell; never a cached content hash or any other lazy cell),
//! the options, any distinct merge base, the active working resolution,
//! the open-carrier and tree-seed flags, the boolean's tangent
//! cylinder filter, every `BREP_*` variable, whether switches are read once,
//! and in test builds the switches forced on the thread and the overrides an
//! imprint reads outside the switch table. An entry also holds both
//! operands' vertex, edge, shell, face and coedge counts, compared on a hit,
//! so a hash collision cannot return a record of another shape. The pair is
//! ORDERED: (b, a) is a different imprint (operand tags and ids swap). Only
//! an `Ok` imprint is kept. Bypassed while switches are read live
//! (`BREP_ENV_READ_ONCE=0`) and on the self-pairs path
//! ([`super::build_carrier_imprints_within`], whose admit closure cannot be
//! keyed).
//!
//! Memory: each thread keeps at most [`ENTRIES`] imprints, and all threads
//! together at most [`BUDGET_BYTES`] (192 MB; with the fit memo's 64 MB, 256 MB
//! for both) by an estimate taken at insert (one atomic count for the
//! process, so a many-core app holds no more than one machine's worth): an
//! insert that would pass it first clears this thread's entries, and is
//! skipped if it still would. A thread's entries leave the count when the
//! thread ends, and [`clear_imprint_memo`] (the kernel's reading-memo clear)
//! empties this thread's.
use super::*;
use crate::KernelRefusal;
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::atomic::{AtomicUsize, Ordering};

fn memo_enabled() -> bool {
    switch!("BREP_IMPRINT_MEMO", true)
}

/// Imprints one thread keeps.
const ENTRIES: usize = 16;
/// Estimated bytes all threads' entries may hold together.
const BUDGET_BYTES: usize = 192 << 20;

static USED_BYTES: AtomicUsize = AtomicUsize::new(0);

struct Entry {
    key: [u64; 2],
    counts: [usize; 10],
    record: Rc<ImprintResultRecord>,
    effects: Effects,
    bytes: usize,
}

/// What an imprint leaves on its thread for its caller besides the record:
/// the pcurve and polyline fits it made (the boolean reports both ledgers as
/// `pcurve.unmet_floor` and `fit.polyline.unmet_tolerance`) and the rescue
/// firings the boolean reads right after it (`intersect.*_swap_rescue`), and
/// whether the rules `settled_first` asks after acted.
#[derive(Clone, Copy, PartialEq)]
struct Effects {
    pcurve_fits: crate::pcurve::PcurveFitLedger,
    polyline_fits: crate::fit::PolylineFitLedger,
    rescue_firings: (u64, u64),
    settled_run_end: bool,
    /// What `boolean/bent_rim_first.rs` asks after.
    bent_rim: super::bent_rim::Noted,
}

impl Effects {
    /// Leaves these effects on this thread as the imprint that made them did.
    fn replay(&self) {
        crate::pcurve::fold_into_open_fit_scope(&self.pcurve_fits);
        crate::fit::fold_into_open_polyline_scope(&self.polyline_fits);
        super::driver::set_rescue_firings(self.rescue_firings);
        if self.settled_run_end {
            super::settled_run_end::acted();
        }
        super::bent_rim::note(self.bent_rim);
    }
}

#[derive(Default)]
struct Memo {
    entries: Vec<Entry>,
    bytes: usize,
}

impl Memo {
    fn clear(&mut self) {
        USED_BYTES.fetch_sub(self.bytes, Ordering::Relaxed);
        self.entries.clear();
        self.bytes = 0;
    }
}

impl Drop for Memo {
    fn drop(&mut self) {
        self.clear();
    }
}

thread_local! {
    static MEMO: RefCell<Memo> = RefCell::new(Memo::default());
}

/// Empties this thread's imprint memo (with the other reading memos).
pub fn clear_imprint_memo() {
    MEMO.with(|memo| memo.borrow_mut().clear());
}


fn counts(solid: &BrepSolid) -> [usize; 5] {
    let faces = solid.shells.iter().map(|shell| shell.faces.len()).sum();
    let coedges = solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .flat_map(|face| &face.loops)
        .map(|loop_record| loop_record.coedges.len())
        .sum();
    [solid.vertices.len(), solid.edges.len(), solid.shells.len(), faces, coedges]
}

fn hash_name(lane: &mut crate::mass_properties::TwoLane, name: &Option<String>) {
    match name {
        None => lane.u64(u64::MAX),
        Some(name) => {
            lane.usize(name.len());
            name.bytes().for_each(|byte| lane.u64(byte as u64));
        }
    }
}

/// Every field of every record of `solid`, in order, each float by its bits
/// (the walk of heal's refit memo key).
fn hash_solid(lane: &mut crate::mass_properties::TwoLane, solid: &BrepSolid) {
    use crate::mass_properties::{hash_curve, hash_surface};
    lane.u64(solid.id);
    lane.u64(solid.genus as u64);
    format!("{:?}", solid.kind).bytes().for_each(|byte| lane.u64(byte as u64));
    lane.usize(solid.vertices.len());
    for vertex in &solid.vertices {
        lane.u64(vertex.id);
        lane.f64(vertex.point.x);
        lane.f64(vertex.point.y);
        lane.f64(vertex.point.z);
    }
    lane.usize(solid.edges.len());
    for edge in &solid.edges {
        lane.u64(edge.id);
        hash_curve(lane, &edge.curve);
        lane.bool(edge.curve.is_imported());
        lane.f64(edge.t0);
        lane.f64(edge.t1);
        lane.u64(edge.start_vertex_id);
        lane.u64(edge.end_vertex_id);
        lane.bool(edge.degenerate);
        hash_name(lane, &edge.name);
    }
    lane.usize(solid.shells.len());
    for shell in &solid.shells {
        lane.u64(shell.id);
        lane.usize(shell.faces.len());
        for face in &shell.faces {
            lane.u64(face.id);
            hash_surface(lane, &face.surface);
            lane.bool(face.same_sense);
            hash_name(lane, &face.name);
            lane.usize(face.loops.len());
            for loop_record in &face.loops {
                lane.u64(loop_record.id);
                lane.usize(loop_record.coedges.len());
                for coedge in &loop_record.coedges {
                    lane.u64(coedge.id);
                    lane.u64(coedge.edge_id);
                    lane.bool(coedge.forward);
                    hash_curve(lane, &coedge.pcurve);
                    lane.bool(coedge.pcurve.is_imported());
                }
            }
        }
    }
    lane.usize(solid.cells.len());
    for cell in &solid.cells {
        lane.u64(cell.id);
        lane.bool(cell.void);
        lane.usize(cell.faces.len());
        for &(face, sense) in &cell.faces {
            lane.u64(face);
            lane.bool(sense);
        }
    }
}

fn hash_bytes(lane: &mut crate::mass_properties::TwoLane, bytes: &[u8]) {
    lane.usize(bytes.len());
    bytes.iter().for_each(|&byte| lane.u64(byte as u64));
}

fn memo_key(a: &BrepSolid, b: &BrepSolid, options: &ImprintOptions, open_carriers: bool, tree_seeds: bool, merge_tolerance: f64) -> [u64; 2] {
    let mut lane = crate::mass_properties::TwoLane::new();
    hash_bytes(&mut lane, format!("{options:?}").as_bytes());
    lane.bool(open_carriers);
    lane.bool(tree_seeds);
    // The boolean's cylinder re-seat retry holds this around its imprint, and
    // the point classifier's check mode the degree-2 closed form.
    lane.bool(super::driver::tangent_cylinder_filter_on());
    lane.u64(crate::poly::quadratic_closed_form_forcing().map_or(0, |on| 1 + on as u64));
    // Every BREP_* variable as the environment holds it now, as heal's refit
    // memo keys it. wasm32-unknown-unknown has no environment.
    #[cfg(not(target_arch = "wasm32"))]
    let mut environment: Vec<(std::ffi::OsString, std::ffi::OsString)> = std::env::vars_os()
        .filter(|(name, _)| name.to_str().is_some_and(|name| name.starts_with("BREP_")))
        .collect();
    #[cfg(target_arch = "wasm32")]
    let mut environment: Vec<(std::ffi::OsString, std::ffi::OsString)> = Vec::new();
    environment.sort();
    lane.usize(environment.len());
    for (name, value) in &environment {
        hash_bytes(&mut lane, name.as_encoded_bytes());
        hash_bytes(&mut lane, value.as_encoded_bytes());
    }
    hash_solid(&mut lane, a);
    hash_solid(&mut lane, b);
    // The default base is already part of options. Preserve that key
    // exactly, but never replay a different registry policy for this fit.
    if merge_tolerance.to_bits() != options.tolerance.to_bits() {
        lane.u64(merge_tolerance.to_bits());
    }
    // An n-ary solve can reuse the same pair with a different source
    // diagonal. Nested solves can also change units. Tag the active frame
    // separately from the optional merge base, leaving unframed keys alone.
    if super::settled_run_end::enabled() {
        hash_bytes(&mut lane, b"settled_run_end");
    }
    if super::bent_rim::enabled() {
        hash_bytes(&mut lane, b"bent_rim");
    }
    if let Some(r) = super::loopback::working_resolution() {
        hash_bytes(&mut lane, b"working_resolution");
        lane.u64(r.to_bits());
        if super::contact::active() {
            hash_bytes(&mut lane, b"contact_retry");
        }
        if super::plane_identity::stock_lip::active() {
            hash_bytes(&mut lane, b"stock_first");
        }
        if super::scaled_fit::frame().is_some() {
            hash_bytes(&mut lane, b"scaled_midpoints");
        }
    }
    lane.finish()
}

fn curve_bytes(curve: &NurbsCurve) -> usize {
    96 + 8 * curve.knots.len() + 32 * curve.control_points.len()
}

/// The entry's size, counted from its vectors (an estimate for the budget,
/// not an allocator reading).
fn record_bytes(record: &ImprintResultRecord) -> usize {
    let pieces: usize = record
        .pieces
        .iter()
        .map(|piece| 256 + curve_bytes(&piece.curve) + piece.pcurves.iter().map(|p| 32 + curve_bytes(&p.pcurve)).sum::<usize>())
        .sum();
    let faces: usize = record.by_face.iter().map(|face| 48 + 8 * face.piece_ids.len()).sum();
    let splits: usize = record.edge_splits.iter().map(|split| 48 + 8 * split.parameters.len()).sum();
    512 + pieces + faces + splits
        + std::mem::size_of_val(record.resolved_rims.as_slice())
        + 32 * record.vertices.len()
        + 16 * record.barrier_edges.len()
        + 24 * record.tangent_nodes.len()
        + 64 * record.cosurface_pairs.len()
        + 48 * record.operand_sliver_regions.len()
        + 256 * record.tangent_sections.len()
        + 32 * record.faces_in_unproved_pairs.as_ref().map_or(0, Vec::len)
}

/// Builds `build`'s imprint inside its own fit-ledger scopes and reads what
/// it left; `close` also folds each ledger into the caller's scope, so the
/// caller sees what it would have without them (both folds are sums and
/// maxima).
fn fresh(build: impl FnOnce() -> Result<ImprintResultRecord, KernelRefusal>) -> (Result<ImprintResultRecord, KernelRefusal>, Effects) {
    let pcurve_scope = crate::pcurve::PcurveFitScope::open();
    let polyline_scope = crate::fit::PolylineFitScope::open();
    let ((result, settled_run_end), bent_rim) = super::bent_rim::noting(|| super::settled_run_end::noting(build));
    let polyline_fits = polyline_scope.close();
    let pcurve_fits = pcurve_scope.close();
    (result, Effects { pcurve_fits, polyline_fits, rescue_firings: super::driver::peek_rescue_firings(), settled_run_end, bent_rim })
}

/// The imprint of the ordered pair (`a`, `b`): from this thread's memo when
/// it is on and holds it, else built by `build`.
pub(super) fn reuse(
    a: &BrepSolid,
    b: &BrepSolid,
    options: &ImprintOptions,
    open_carriers: bool,
    tree_seeds: bool,
    merge_tolerance: f64,
    build: impl FnOnce() -> Result<ImprintResultRecord, KernelRefusal>,
) -> Result<ImprintResultRecord, KernelRefusal> {
    if !memo_enabled() || !crate::env_read::read_once_enabled() {
        return build();
    }
    let key = memo_key(a, b, options, open_carriers, tree_seeds, merge_tolerance);
    let [a0, a1, a2, a3, a4] = counts(a);
    let [b0, b1, b2, b3, b4] = counts(b);
    let counts = [a0, a1, a2, a3, a4, b0, b1, b2, b3, b4];
    let hit = MEMO.with(|memo| {
        memo.borrow()
            .entries
            .iter()
            .find(|entry| entry.key == key && entry.counts == counts)
            .map(|entry| (entry.record.clone(), entry.effects))
    });
    if let Some((record, effects)) = hit {
        effects.replay();
        return Ok((*record).clone());
    }
    let (result, effects) = fresh(build);
    let record = result?;
    let bytes = record_bytes(&record);
    MEMO.with(|memo| {
        let mut memo = memo.borrow_mut();
        if memo.entries.len() >= ENTRIES {
            let oldest = memo.entries.remove(0);
            memo.bytes -= oldest.bytes;
            USED_BYTES.fetch_sub(oldest.bytes, Ordering::Relaxed);
        }
        if USED_BYTES.load(Ordering::Relaxed) + bytes > BUDGET_BYTES {
            memo.clear();
        }
        if USED_BYTES.load(Ordering::Relaxed) + bytes <= BUDGET_BYTES {
            USED_BYTES.fetch_add(bytes, Ordering::Relaxed);
            memo.bytes += bytes;
            memo.entries.push(Entry { key, counts, record: Rc::new(record.clone()), effects, bytes });
        }
    });
    Ok(record)
}
