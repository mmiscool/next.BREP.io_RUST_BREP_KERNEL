//! A `linear_extrude` whose `scale` is zero along one axis or both: every
//! corner of the outline runs straight to its scaled place at the top, so the
//! solid ends in an edge or a point. With straight sides that stay flat it is
//! a polyhedron, exactly.

/// The corners and the faces (clockwise seen from outside, as a program lists
/// a polyhedron's) of `rings` drawn from `z[0]` to `z[1]`, where they are
/// scaled by `scale`, zero along at least one axis. Each ring is an outline of
/// its own, with no holes. `None` when a side is not flat: ending in an edge,
/// a side is flat only where its outline runs along that edge or across it.
pub(super) fn tapered(rings: &[Vec<[f64; 2]>], z: [f64; 2], scale: [f64; 2]) -> Option<(Vec<[f64; 3]>, Vec<Vec<usize>>)> {
    let (mut points, mut faces) = (Vec::new(), Vec::new());
    for ring in rings {
        let mut ring = ring.clone();
        ring.dedup();
        while ring.len() > 1 && ring.first() == ring.last() {
            ring.pop();
        }
        if ring.len() < 3 {
            return None;
        }
        // Clockwise seen from above.
        if super::openscad_history::area2(&ring) > 0.0 {
            ring.reverse();
        }
        let n = ring.len();
        let first = points.len();
        points.extend(ring.iter().map(|p| [p[0], p[1], z[0]]));
        // Seen from below, the outline runs the other way round.
        faces.push((first..first + n).rev().collect());
        // The top corners, by their place along the edge the solid ends in;
        // a point is an edge of one.
        let along = scale.iter().position(|s| *s != 0.0);
        let place = |p: &[f64; 2]| along.map_or(0.0, |k| p[k]);
        let size = ring.iter().flatten().fold(0.0_f64, |m, c| m.max(c.abs()));
        let same = |a: f64, b: f64| (a - b).abs() <= 1e-12 * size;
        let mut places: Vec<f64> = ring.iter().map(place).collect();
        places.sort_by(f64::total_cmp);
        places.dedup_by(|a, b| same(*a, *b));
        let top = points.len();
        points.extend(places.iter().map(|&t| {
            let mut p = [0.0, 0.0, z[1]];
            if let Some(k) = along {
                p[k] = scale[k] * t;
            }
            p
        }));
        let level = |p: &[f64; 2]| places.iter().position(|&t| same(t, place(p)));
        for i in 0..n {
            let j = (i + 1) % n;
            let (a, b) = (level(&ring[i])?, level(&ring[j])?);
            if along.is_some_and(|k| a != b && !same(ring[i][1 - k], ring[j][1 - k])) {
                return None;
            }
            // Every top corner between the side's two is a corner of it too:
            // the side it meets there may end at one.
            let mut face = vec![first + j, first + i];
            if a <= b {
                face.extend((a..=b).map(|t| top + t));
            } else {
                face.extend((b..=a).rev().map(|t| top + t));
            }
            // Clockwise seen from outside, the ring running clockwise from above.
            face.reverse();
            faces.push(face);
        }
    }
    Some((points, faces))
}
