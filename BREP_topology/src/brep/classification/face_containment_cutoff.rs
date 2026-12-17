//! Bound the chord search when generic containment needs only the far-field
//! result. The original distance and crossing tests decide every kept chord.

use super::{
    CHORD_INDEX_LEAF, CHORD_INDEX_MIN_CHORDS, GenericPrep, Vec2, in_index_range,
    point_segment_distance,
};
use std::cell::Cell;

struct ChordRun {
    first: usize,
    last: usize,
    low: Vec2,
    high: Vec2,
}

pub(super) struct PreparedDistanceCutoff {
    longest_chord: f64,
    largest_coordinate: f64,
    linear_runs: Vec<Vec<ChordRun>>,
}

pub(super) struct TrimDistanceCutoff<'a> {
    prepared: &'a PreparedDistanceCutoff,
    cap: f64,
    limit: f64,
    check: bool,
    bad_prune: Cell<bool>,
}

impl PreparedDistanceCutoff {
    pub(super) fn new(generic: &GenericPrep) -> Option<Self> {
        let mut longest_chord = 0.0_f64;
        let mut largest_coordinate = 0.0_f64;
        let mut linear_runs = Vec::new();
        for samples in &generic.loops {
            let polygon = samples.polygon.as_slice();
            for (index, &start) in polygon.iter().enumerate() {
                if !in_index_range(start) {
                    return None;
                }
                let end = polygon[(index + 1) % polygon.len()];
                let length = end.sub(start).length();
                if !length.is_finite() {
                    return None;
                }
                longest_chord = longest_chord.max(length);
                largest_coordinate = largest_coordinate.max(start.x.abs()).max(start.y.abs());
            }
            if generic.chord_count >= CHORD_INDEX_MIN_CHORDS {
                continue;
            }
            let mut runs = Vec::with_capacity(polygon.len().div_ceil(CHORD_INDEX_LEAF));
            for first in (0..polygon.len()).step_by(CHORD_INDEX_LEAF) {
                let last = (first + CHORD_INDEX_LEAF).min(polygon.len());
                let mut low = polygon[first];
                let mut high = low;
                for index in first + 1..=last {
                    let p = polygon[index % polygon.len()];
                    low = Vec2 {
                        x: low.x.min(p.x),
                        y: low.y.min(p.y),
                    };
                    high = Vec2 {
                        x: high.x.max(p.x),
                        y: high.y.max(p.y),
                    };
                }
                runs.push(ChordRun {
                    first,
                    last,
                    low,
                    high,
                });
            }
            linear_runs.push(runs);
        }
        Some(Self {
            longest_chord,
            largest_coordinate,
            linear_runs,
        })
    }

    pub(super) fn query(
        &self,
        point: Vec2,
        tolerance: f64,
        check: bool,
    ) -> Option<TrimDistanceCutoff<'_>> {
        if !in_index_range(point) || !tolerance.is_finite() || tolerance < 0.0 {
            return None;
        }
        // The old boundary predicate uses the query tolerance. The old
        // pcurve refinement requires the nearest distance to be at most the
        // length of its own chord. Both are at most this cap.
        let cap = tolerance.max(self.longest_chord);
        // The segment foot lies on its chord, hence inside the run's box.
        // Even the largest component of the box distance is a lower bound.
        // The index's scale-dependent slack covers rounding of the box
        // distance, the computed foot, and the comparison at the cap.
        let slack = 1e-12 * (1.0 + self.largest_coordinate)
            + 1e-12 * point.x.abs().max(point.y.abs())
            + 1e-12 * cap;
        let limit = cap + slack;
        limit.is_finite().then_some(TrimDistanceCutoff {
            prepared: self,
            cap,
            limit,
            check,
            bad_prune: Cell::new(false),
        })
    }
}

impl TrimDistanceCutoff<'_> {
    pub(super) fn excludes(&self, box_distance: f64) -> bool {
        box_distance > self.limit
    }

    pub(super) fn keep_nearest(
        &self,
        nearest: Option<(usize, usize, f64)>,
    ) -> Option<(usize, usize, f64)> {
        nearest.filter(|&(_, _, distance)| distance <= self.cap)
    }

    pub(super) fn audit_prune(&self, polygon: &[Vec2], point: Vec2, first: usize, last: usize) {
        if self.check
            && (first..last).any(|index| {
                point_segment_distance(point, polygon[index], polygon[(index + 1) % polygon.len()])
                    <= self.cap
            })
        {
            self.bad_prune.set(true);
        }
    }

    pub(super) fn observed_bad_prune(&self) -> bool {
        self.bad_prune.get()
    }

    pub(super) fn visit_linear(
        &self,
        loop_index: usize,
        polygon: &[Vec2],
        point: Vec2,
        mut visit: impl FnMut(usize),
    ) {
        let Some(runs) = self.prepared.linear_runs.get(loop_index) else {
            (0..polygon.len()).for_each(visit);
            return;
        };
        for run in runs {
            let dx = (run.low.x - point.x).max(point.x - run.high.x).max(0.0);
            let dy = (run.low.y - point.y).max(point.y - run.high.y).max(0.0);
            if self.excludes(dx.max(dy)) {
                self.audit_prune(polygon, point, run.first, run.last);
            } else {
                (run.first..run.last).for_each(&mut visit);
            }
        }
    }
}
