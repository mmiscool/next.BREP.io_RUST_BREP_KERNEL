//! Resolve shallow crossings that the surface classifier called coincident.
//! The same trim bound must keep the planes distinct at imprint and healing.
//! Only imprints gaining such a crossing need the two rule A.1 snap limits.
use super::{ThinPair, FRACTION};
use crate::imprint::{loopback, plane_identity};
use crate::FaceRecord;

#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct ResolvedWedges {
    resolution: Option<f64>,
}

/// Apply the new limits only as a set. Resolving one pair while an
/// adjacent crossing still exchanges its entire boundary can leave an
/// incomplete shell. Every proposed pair must have room for the normal
/// quarter-height band at source resolution (rules A.1 and C).
#[derive(Default)]
pub(super) struct Pending {
    pairs: Vec<((u64, u64), ThinPair)>,
    blocked: bool,
}

impl Pending {
    pub(super) fn consider(&mut self, first: &FaceRecord, second: &FaceRecord, pair: ThinPair) {
        if self.blocked || !ResolvedWedges::enabled() {
            return;
        }
        let Some(r) = loopback::working_resolution() else {
            return;
        };
        let Some(gap) = plane_identity::tilt_gap(first, second) else {
            return;
        };
        if gap <= r {
            return;
        }
        if FRACTION * pair.height < r {
            self.blocked = true;
            return;
        }
        self.pairs.push(((first.id, second.id), pair));
    }

    pub(super) fn finish(self, ids: &mut Vec<(u64, u64)>, thin: &mut Vec<ThinPair>) -> ResolvedWedges {
        if self.blocked || self.pairs.is_empty() {
            return ResolvedWedges::default();
        }
        let Some(r) = loopback::working_resolution() else {
            return ResolvedWedges::default();
        };
        for ((a,b),pair) in self.pairs {
            if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!("resolved wedge {a}x{b} height={:e} r={r:e}", pair.height);
            }
            ids.push((a,b));
            thin.push(pair);
        }
        ResolvedWedges { resolution: Some(r) }
    }
}

impl ResolvedWedges {
    /// The registry requires the same separation checks at classification
    /// and face merging that permit an imprint to resolve a shallow wedge.
    pub(crate) fn enabled() -> bool {
        if !crate::switch!("BREP_BOOLEAN_RESOLVED_WEDGES", true)
            || !crate::pair_classification::hull_separation_enabled()
            || !loopback::enabled()
            || !crate::face_merge::face_merge_plane::enabled()
        {
            return false;
        }
        true
    }

    /// A nearby pierce can substitute the wrong end of a short edge before
    /// registration. The residual merge can independently collapse that edge,
    /// including through a third junction, so check every pair across groups.
    pub(crate) fn separate(self, distance: f64, site: &str) -> bool {
        let Some(r) = self.resolution else {
            return false;
        };
        if distance <= r {
            return false;
        }
        if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
            eprintln!("resolved wedge {site} gap={distance:e} r={r:e}");
        }
        true
    }
}

