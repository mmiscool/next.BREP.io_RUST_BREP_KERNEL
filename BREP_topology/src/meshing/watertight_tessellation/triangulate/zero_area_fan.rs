//! `BREP_EARCLIP_ZERO_AREA_FAN` (default on; found on a shelled bore at scale 1e4). A face
//! whose two loops run over the same edges reversed is bridged into one ring that doubles back on
//! itself: every ear has zero area, the clip stalls, and `find_split_diagonal` then tries every
//! vertex pair against every edge (2,050 vertices: about 4e9 segment tests, repeated per stall),
//! with no valid diagonal to prune on. The soundness scan never returned.
//!
//! With the switch on, a stalled ring PROVEN doubled back (every directed segment `a -> b` has a
//! twin `b -> a`, by exact UV coordinates, so every edge cancels; a bow-tie whose signed area
//! cancels between two real lobes fails this test) goes straight to the clip's existing
//! degenerate-remainder fan. The fan changes meshing only, and it is counted. Refusing a body with
//! a twin-loop face is the twin-loop check's (`BREP_VALIDATE_TWIN_LOOPS`, in validate and in
//! `soundness::solid_self_intersections`), so a caller that recovers from such intermediate faces
//! reads one switch. Every other ring takes today's path.
use std::cell::Cell;
use std::collections::HashMap;

use super::FaceVertex;

pub(crate) fn enabled() -> bool {
    switch!("BREP_EARCLIP_ZERO_AREA_FAN", true)
}

/// `BREP_EARCLIP_ZERO_AREA_FAN_LARGE_ONLY` (default off): the fan is for the large
/// rings it was built for. On two paraboloid tips intersected, one doubled-back remainder
/// of five vertices was fanned; its triangles crossed, and the soundness fold check spent 157 of
/// 229 ms on 3,242 same-face crossings without finding a fold. Today's split search finishes that
/// ring in two searches. The search tries every vertex pair against every segment, so it costs
/// at most count^3 segment tests: about 2.6e5 at 64 vertices, against 8.6e9 for the 2,050-vertex
/// bore ring. With the switch on, a ring of at most `SMALL_RING` vertices keeps today's path.
fn large_only() -> bool {
    switch!("BREP_EARCLIP_ZERO_AREA_FAN_LARGE_ONLY", true)
}

/// The largest ring the split search takes in place of the fan under `large_only`.
const SMALL_RING: usize = 64;

/// Whether the stalled ring `indices` goes straight to the fan.
pub(super) fn fans(vertices: &[FaceVertex], indices: &[usize]) -> bool {
    enabled() && !(large_only() && indices.len() <= SMALL_RING) && doubled_back(vertices, indices)
}

thread_local! {
    static FANS: Cell<u64> = const { Cell::new(0) };
}

/// Doubled-back rings fanned on this thread since the last call.
pub fn take_fans() -> u64 {
    FANS.with(|fans| fans.replace(0))
}

pub(super) fn counted() {
    FANS.with(|fans| fans.set(fans.get() + 1));
}

/// Whether the ring `indices` over `vertices` traverses every segment once each way.
pub(super) fn doubled_back(vertices: &[FaceVertex], indices: &[usize]) -> bool {
    let count = indices.len();
    if count < 4 {
        return false;
    }
    let key = |i: usize| {
        let uv = vertices[indices[i % count]].uv;
        (uv[0].to_bits(), uv[1].to_bits())
    };
    let mut balance: HashMap<((u64, u64), (u64, u64)), i64> = HashMap::with_capacity(count);
    for i in 0..count {
        let (a, b) = (key(i), key(i + 1));
        if a == b {
            continue; // a coincident duplicate (the bridge's) is no segment
        }
        if a < b {
            *balance.entry((a, b)).or_default() += 1;
        } else {
            *balance.entry((b, a)).or_default() -= 1;
        }
    }
    !balance.is_empty() && balance.values().all(|&net| net == 0)
}

