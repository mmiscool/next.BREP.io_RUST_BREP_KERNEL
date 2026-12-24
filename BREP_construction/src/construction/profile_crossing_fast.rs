//! Conservative shortcuts for the legacy projected crossing scan. A hit
//! here is never a refusal. Only the original scan can give that evidence.
use super::{dist, Sample};
use crate::{env_read::Mode, NurbsCurve};

pub(super) fn mode() -> Mode {
    crate::mode_switch!("BREP_PROFILE_CROSSING_FAST", true)
}

/// A clamped affine segment is its endpoint chord, also in the actual
/// projection chosen by the scan. Require exact joins, well resolved
/// coordinates and a separating axis for every non-neighbour. The guard
/// around a joint is the original scan's joint exclusion radius.
pub(super) fn polygon_clear(curves: &[NurbsCurve], joints: &[[f64; 2]], perimeter: f64) -> bool {
    let n = curves.len();
    if n < 3 || joints.len() != n || !(1e-60..1e60).contains(&perimeter) {
        return false;
    }
    let guard = 1e-7 * perimeter;
    for (i, c) in curves.iter().enumerate() {
        let [a, b] = c.control_points.as_slice() else {
            return false;
        };
        if c.degree != 1 || c.knots != [0., 0., 1., 1.] || a.w != 1. || b.w != 1. {
            return false;
        }
        let Some(next) = curves[(i + 1) % n].control_points.first() else {
            return false;
        };
        if b.x != next.x
            || b.y != next.y
            || b.z != next.z
            || ![a.x, a.y, a.z]
                .iter()
                .all(|v| v.abs() * (128. * f64::EPSILON) < 1e-10 * perimeter)
        {
            return false;
        }
    }
    let delta = |a: [f64; 2], b: [f64; 2]| [b[0] - a[0], b[1] - a[1]];
    let dot = |a: [f64; 2], b: [f64; 2]| a[0] * b[0] + a[1] * b[1];
    for i in 0..n {
        let (a, b, c) = (joints[i], joints[(i + 1) % n], joints[(i + 2) % n]);
        let length = dist(a, b);
        // Adjacent segments meet only at their joint. Even at the edge
        // of its exclusion disc, keep their rays far outside the 1e-9
        // overlap band. A sharp return or short edge goes to the scan.
        if !(length > 16. * guard && dot(delta(b, a), delta(b, c)) < 0.95 * length * dist(b, c)) {
            return false;
        }
        for j in i + 2..n {
            if i == 0 && j + 1 == n {
                continue;
            }
            let (p, q) = (joints[j], joints[(j + 1) % n]);
            let separated = |axis: [f64; 2]| {
                let (x, y) = (dot(axis, delta(a, p)), dot(axis, delta(a, q)));
                let z = dot(axis, delta(a, b));
                let gap = guard * (axis[0].abs() + axis[1].abs());
                x.min(y) > z.max(0.) + gap || x.max(y) < z.min(0.) - gap
            };
            let normal = |[x, y]: [f64; 2]| [-y, x];
            if ![
                delta(a, b),
                delta(p, q),
                normal(delta(a, b)),
                normal(delta(p, q)),
            ]
            .into_iter()
            .any(separated)
            {
                return false;
            }
        }
    }
    true
}

/// Small contiguous blocks keep sample order, including ties. A block's
/// nearest possible point is the target clamped to its box. Distance is
/// monotone in each absolute coordinate difference, with the same rounding
/// as the original dist(). No squared-distance tie breaking or approximate
/// spatial search. This pruning needs no assumption about rational weights.
pub(super) struct Block<'a> {
    lo: [f64; 2],
    hi: [f64; 2],
    points: &'a [Sample],
}

impl<'a> Block<'a> {
    pub(super) fn index(samples: &'a [Sample]) -> Vec<Self> {
        samples
            .chunks(12)
            .map(|points| {
                let mut lo = points[0].p;
                let mut hi = lo;
                for s in points {
                    for k in 0..2 {
                        lo[k] = lo[k].min(s.p[k]);
                        hi[k] = hi[k].max(s.p[k]);
                    }
                }
                Self { lo, hi, points }
            })
            .collect()
    }

    pub(super) fn nearest(
        blocks: &[Self],
        sample: &Sample,
        far: impl Fn(&Sample) -> bool,
    ) -> Option<&'a Sample> {
        let mut nearest = None;
        let mut best = f64::INFINITY;
        for block in blocks {
            let lower = [0, 1].map(|k| sample.p[k].clamp(block.lo[k], block.hi[k]));
            if dist(sample.p, lower) >= best {
                continue;
            }
            for candidate in block.points {
                let d = dist(candidate.p, sample.p);
                if d < best && far(candidate) {
                    best = d;
                    nearest = Some(candidate);
                }
            }
        }
        nearest
    }
}

pub(super) fn signature(
    hit: Option<(crate::Vec3, &'static str)>,
) -> Option<([u64; 3], &'static str)> {
    hit.map(|(p, why)| ([p.x.to_bits(), p.y.to_bits(), p.z.to_bits()], why))
}
