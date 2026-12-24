//! Drawn courtyards as outlines, and whether two of them overlap, as KiCad 9
//! and 10 judge it: by the drawn shape, not its box, and only past a small
//! depth, so outlines that touch or meet within a few micrometres do not.

use crate::Point;

/// The closed outlines a footprint's strokes on one courtyard layer make: each
/// closed stroke is one, and open strokes are joined end to end. `None` when an
/// open stroke is left over, so the caller keeps the box round the strokes.
pub(super) fn outlines(strokes: Vec<Vec<Point>>) -> Option<Vec<Vec<Point>>> {
    let mut closed = vec![];
    let mut open = vec![];
    for stroke in strokes {
        if stroke.len() < 2 {
            continue;
        }
        if stroke.first() == stroke.last() {
            closed.push(stroke);
        } else {
            open.push(stroke);
        }
    }
    while let Some(mut chain) = open.pop() {
        loop {
            if chain.first() == chain.last() {
                break;
            }
            let end = *chain.last()?;
            let next = open.iter().position(|s| s.first() == Some(&end) || s.last() == Some(&end))?;
            let mut stroke = open.swap_remove(next);
            if stroke.first() != Some(&end) {
                stroke.reverse();
            }
            chain.extend(stroke.into_iter().skip(1));
        }
        closed.push(chain);
    }
    for ring in &mut closed {
        ring.pop();
    }
    closed.retain(|ring| ring.len() >= 3);
    (!closed.is_empty()).then_some(closed)
}

/// How deep inside both courtyards a point must lie for them to overlap, in
/// micrometres. KiCad 9 and 10 pass two rectangles that overlap by 9.5 µm and
/// flag them at 10 µm, so they share a strip of about twice this.
const OVERLAP_DEPTH: f64 = 4.9;

/// Whether two sets of outlines overlap: some point lies [`OVERLAP_DEPTH`]
/// inside an outline of each. Such a region, shrunk by that depth, is bounded
/// by pieces of the edges moved in by it, so it is enough to look that far in
/// from each edge, within the box the two share.
pub(super) fn overlap(a: &[Vec<Point>], b: &[Vec<Point>]) -> bool {
    let (Some(ab), Some(bb)) = (bounds(a), bounds(b)) else { return false };
    let shared = (ab.0.max(bb.0) - OVERLAP_DEPTH, ab.1.max(bb.1) - OVERLAP_DEPTH, ab.2.min(bb.2) + OVERLAP_DEPTH, ab.3.min(bb.3) + OVERLAP_DEPTH);
    if shared.0 > shared.2 || shared.1 > shared.3 {
        return false;
    }
    let probe = |own: &[Vec<Point>], other: &[Vec<Point>]| {
        for ring in own {
            for (k, &s) in ring.iter().enumerate() {
                let e = ring[(k + 1) % ring.len()];
                let (s, e) = ((f64::from(s.x), f64::from(s.y)), (f64::from(e.x), f64::from(e.y)));
                let Some((t0, t1)) = clip(s, e, shared) else { continue };
                let (dx, dy) = (e.0 - s.0, e.1 - s.1);
                let length = dx.hypot(dy);
                let step = (OVERLAP_DEPTH / 4. / length).max(1e-6);
                let (nx, ny) = (-dy / length * (OVERLAP_DEPTH + 0.01), dx / length * (OVERLAP_DEPTH + 0.01));
                let mut t = t0;
                while t <= t1 {
                    let m = (s.0 + t * dx, s.1 + t * dy);
                    for side in [1., -1.] {
                        let p = (m.0 + side * nx, m.1 + side * ny);
                        if depth(own, p) >= OVERLAP_DEPTH && depth(other, p) >= OVERLAP_DEPTH {
                            return true;
                        }
                    }
                    t += step;
                }
            }
        }
        false
    };
    probe(a, b) || probe(b, a)
}

fn bounds(rings: &[Vec<Point>]) -> Option<(f64, f64, f64, f64)> {
    let mut points = rings.iter().flatten();
    let first = points.next()?;
    Some(points.fold((f64::from(first.x), f64::from(first.y), f64::from(first.x), f64::from(first.y)), |b, p| {
        (b.0.min(f64::from(p.x)), b.1.min(f64::from(p.y)), b.2.max(f64::from(p.x)), b.3.max(f64::from(p.y)))
    }))
}

/// The part of `s`–`e` (as fractions) inside a box, if any.
fn clip(s: (f64, f64), e: (f64, f64), b: (f64, f64, f64, f64)) -> Option<(f64, f64)> {
    let (mut t0, mut t1) = (0., 1.);
    for (p, d, lo, hi) in [(s.0, e.0 - s.0, b.0, b.2), (s.1, e.1 - s.1, b.1, b.3)] {
        if d.abs() < 1e-12 {
            if p < lo || p > hi {
                return None;
            }
        } else {
            let (a, c) = ((lo - p) / d, (hi - p) / d);
            t0 = f64::max(t0, a.min(c));
            t1 = f64::min(t1, a.max(c));
        }
    }
    (t0 <= t1).then_some((t0, t1))
}

/// How far inside the courtyard `p` lies, to the nearest edge of any of its
/// outlines; 0 outside it. A point is inside when an odd number of outlines
/// hold it, so a courtyard drawn as a frame round a group of parts is the frame,
/// and the parts in its hole are outside it.
fn depth(rings: &[Vec<Point>], p: (f64, f64)) -> f64 {
    if rings.iter().filter(|ring| inside(ring, p)).count() % 2 == 0 {
        return 0.;
    }
    rings.iter().map(|ring| distance(ring, p)).fold(f64::INFINITY, f64::min)
}

/// Whether `p` lies inside `ring` (crossing rule).
fn inside(ring: &[Point], p: (f64, f64)) -> bool {
    let mut inside = false;
    for (k, &a) in ring.iter().enumerate() {
        let b = ring[(k + 1) % ring.len()];
        let (a, b) = ((f64::from(a.x), f64::from(a.y)), (f64::from(b.x), f64::from(b.y)));
        if (a.1 > p.1) != (b.1 > p.1) && p.0 < a.0 + (p.1 - a.1) / (b.1 - a.1) * (b.0 - a.0) {
            inside = !inside;
        }
    }
    inside
}

/// The distance from `p` to the nearest edge of `ring`.
fn distance(ring: &[Point], p: (f64, f64)) -> f64 {
    let mut best = f64::INFINITY;
    for (k, &a) in ring.iter().enumerate() {
        let b = ring[(k + 1) % ring.len()];
        let (a, b) = ((f64::from(a.x), f64::from(a.y)), (f64::from(b.x), f64::from(b.y)));
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / (dx * dx + dy * dy).max(1e-12)).clamp(0., 1.);
        best = best.min((a.0 + t * dx - p.0).hypot(a.1 + t * dy - p.1));
    }
    best
}
