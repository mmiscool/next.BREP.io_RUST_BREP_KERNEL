//! The first two pieces of a face's sampled boundary that cross each other.

use crate::watertight_tessellation::triangulate::box_index::BoxIndex;
use crate::Vec2;

/// What `segments_cross` takes for parallel, and how far inside both pieces a
/// crossing must be, as a part of the piece.
const TOLERANCE: f64 = 1e-10;

/// Up to here, 20 edges of eight pieces, all pairs are tested: it costs no
/// more than building the index.
const ALL_PAIRS: usize = 160;

/// Nor does the index pay where the boxes are grown, on average, by more than
/// this part of the whole wire: it then rules out too few pairs.
const LARGEST_GROWTH: f64 = 0.125;

/// Beyond this a product of three lengths could overflow.
const LARGEST: f64 = 1e100;

/// More than products too small for a number can add to the reach: a few times
/// 5e-324, by a length of at most 3 `LARGEST`, over `TOLERANCE`.
const UNDERFLOW: f64 = 1e-200;

fn segments_cross(a: Vec2, b: Vec2, c: Vec2, d: Vec2, tolerance: f64) -> bool {
    let cross = |first: Vec2, second: Vec2| first.x * second.y - first.y * second.x;
    let ab = b.sub(a);
    let cd = d.sub(c);
    let denominator = cross(ab, cd);
    if denominator.abs() <= tolerance {
        return false;
    }
    let ac = c.sub(a);
    let t = cross(ac, cd) / denominator;
    let u = cross(ac, ab) / denominator;
    t > tolerance && t < 1.0 - tolerance && u > tolerance && u < 1.0 - tolerance
}

/// Of the pieces between neighbouring `points`, the two that cross: the pair
/// with the smallest first index, and of those the smallest second. Pieces
/// that follow each other are not asked, nor the last with the first.
pub(super) fn first_crossing(points: &[Vec2]) -> Option<(usize, usize)> {
    let pieces = points.len().saturating_sub(1);
    if pieces > ALL_PAIRS {
        if let Some((boxes, reached, growth)) = reach_boxes(points) {
            if growth <= LARGEST_GROWTH {
                return first_crossing_in_reach(points, &boxes, &reached);
            }
        }
    }
    for first in 0..pieces {
        for second in first + 2..pieces {
            if first == 0 && second + 1 == pieces {
                continue;
            }
            if segments_cross(points[first], points[first + 1], points[second], points[second + 1], TOLERANCE) {
                return Some((first, second));
            }
        }
    }
    None
}

fn first_crossing_in_reach(points: &[Vec2], boxes: &[[f64; 4]], reached: &[[f64; 4]]) -> Option<(usize, usize)> {
    let index = BoxIndex::new(reached);
    (0..boxes.len()).find_map(|first| {
        let mut nearest = None;
        index.visit(boxes[first], 0.0, |second| {
            if second >= first + 2
                && !(first == 0 && second + 1 == boxes.len())
                && nearest.is_none_or(|n| second < n)
                && segments_cross(points[first], points[first + 1], points[second], points[second + 1], TOLERANCE)
            {
                nearest = Some(second);
            }
            false
        });
        nearest.map(|second| (first, second))
    })
}

/// The box of each piece, and the same boxes grown so far that
/// `segments_cross` denies every pair of a box and a grown box that lie apart;
/// then the mean growth as a part of the diagonal of all points.
/// `None` where that is not proven: a point that is not finite or is huge.
///
/// Say it affirms the pieces a + t ab and c + u cd. Then the t and u it has
/// computed are between 0 and 1, so P = a + t ab and Q = c + u cd are in the
/// pieces' boxes, and no two boxes are farther apart along an axis than P and Q.
/// With exact numbers P = Q, by
///   (ac x cd) ab - (ac x ab) cd = (ab x cd) ac.
/// Each of the three products is computed to 5 e |first| |second|, e = 2^-53
/// (two differences, a multiplication, the last difference, and what is of
/// second order), and each division to e more. Put into the line above:
///   |P - Q| <= 18 e |ac| |ab| |cd| / |computed ab x cd|,
/// and it affirms nothing where the divisor is not above the tolerance. |ac|
/// is at most the diagonal of all points, and the longer of |ab| and |cd| at
/// most the longest piece. For these three lengths stands the sum of the box's
/// two sides, each step rounded up. 32 e, which is 16 `EPSILON`, in place of
/// 18 e covers the rounding of the margin itself. The sum of a coordinate and
/// the margin is rounded to the nearest number, which never passes a
/// coordinate the exact sum had reached.
fn reach_boxes(points: &[Vec2]) -> Option<(Vec<[f64; 4]>, Vec<[f64; 4]>, f64)> {
    if !points.iter().all(|p| p.x.abs() <= LARGEST && p.y.abs() <= LARGEST) {
        return None;
    }
    let around = |points: &[Vec2]| {
        points.iter().fold([f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY], |b, p| {
            [b[0].min(p.x), b[1].max(p.x), b[2].min(p.y), b[3].max(p.y)]
        })
    };
    // At least the diagonal of a box, whatever the rounding.
    let bound = |b: [f64; 4]| ((b[1] - b[0]).next_up() + (b[3] - b[2]).next_up()).next_up();
    let boxes: Vec<_> = points.windows(2).map(around).collect();
    let all = around(points);
    let longest = boxes.iter().map(|&b| bound(b)).fold(0.0, f64::max);
    let reach = 16.0 * f64::EPSILON * bound(all) * longest / TOLERANCE;
    let mut growth = 0.0;
    let grown: Vec<_> = boxes
        .iter()
        .map(|&b| {
            let margin = reach * bound(b) + UNDERFLOW;
            growth += margin;
            [b[0] - margin, b[1] + margin, b[2] - margin, b[3] + margin]
        })
        .collect();
    // Only to choose the way: an estimate will do.
    let growth = growth / boxes.len() as f64 / (all[1] - all[0]).hypot(all[3] - all[2]);
    Some((boxes, grown, growth))
}

