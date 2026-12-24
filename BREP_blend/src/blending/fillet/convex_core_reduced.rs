//! A convex polyhedron with every edge rounded by a ball that no longer
//! reaches one of its faces. Moved in by the radius, that face's plane misses
//! the core the ball's centre can visit, so the rounds swallow the face and
//! its edges whole. The rounded body is still the parallel body of the core;
//! the core only has fewer faces than the source, and it may have an edge
//! between two faces that shared none (a block that tapers to a ridge below
//! its own top).
//!
//! `convex_core` proves the source and assembles the body. This module says
//! which reduced cores it may use and which picks a new wall comes from.

use crate::Vec3;
use rustc_hash::FxHashMap as HashMap;

/// `BREP_FILLET_CONVEX_CORE_REDUCED`, default off: accept a core that lost
/// faces or changed its edges.
pub(super) fn enabled() -> bool {
    crate::switch!("BREP_FILLET_CONVEX_CORE_REDUCED", false)
}

/// Whether every edge of the core is longer than `clearance`. A face about to
/// vanish leaves a facet too small to tell from a point, and sewing could
/// identify its corners; such a core declines.
pub(super) fn resolved(centres: &[Vec3], facets: &[Vec<usize>], clearance: f64) -> bool {
    facets.iter().all(|facet| {
        (0..facet.len()).all(|i| {
            let (a, b) = (centres[facet[i]], centres[facet[(i + 1) % facet.len()]]);
            a.sub(b).length() > clearance
        })
    })
}

/// The picks a wall between `supports` replaces where the two faces shared no
/// edge: the swallowed edges that lay on either face, in input order.
/// `swallowed` holds the picks no wall was built for, by the faces they joined.
pub(super) fn replaced_picks(swallowed: &HashMap<[usize; 2], usize>, supports: [usize; 2]) -> Vec<usize> {
    let mut picks: Vec<_> = swallowed.iter()
        .filter(|(faces, _)| faces.iter().any(|face| supports.contains(face)))
        .map(|(_, &pick)| pick)
        .collect();
    picks.sort_unstable();
    picks
}
