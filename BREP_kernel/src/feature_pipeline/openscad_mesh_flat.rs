//! Triangles of no area in a mesh file that is closed all the same: a program
//! that cuts a side at a point of its neighbour writes one to fill the gap.
//! They are taken out without moving a point, and the mesh stays closed.

use std::collections::HashMap;

/// A closed mesh, and how many triangles of no area it was given with.
pub(super) struct Closed {
    pub positions: Vec<f64>,
    pub indices: Vec<u32>,
    pub flat: usize,
}

/// The mesh without its triangles of no area, or `None` when it has none or is
/// not closed (every edge used once each way by the triangles left).
pub(super) fn without_flat_triangles(positions: &[f64], indices: Option<&[u32]>) -> Option<Closed> {
    // One corner for each place.
    let mut places: HashMap<[u64; 3], u32> = HashMap::new();
    let mut points: Vec<[f64; 3]> = Vec::new();
    let mut corner = |p: &[f64]| {
        // Adding zero makes one of the two zeros.
        let p = [p[0] + 0.0, p[1] + 0.0, p[2] + 0.0];
        *places.entry(p.map(f64::to_bits)).or_insert_with(|| {
            points.push(p);
            points.len() as u32 - 1
        })
    };
    let soup: Vec<u32> = match indices {
        Some(indices) => indices.iter().map(|&i| positions.get(3 * i as usize..3 * i as usize + 3).map(&mut corner)).collect::<Option<_>>()?,
        None => positions.chunks_exact(3).map(&mut corner).collect(),
    };
    let mut triangles: Vec<[u32; 3]> = soup.chunks_exact(3).map(|t| [t[0], t[1], t[2]]).collect();
    let mut flat: Vec<[u32; 3]> = Vec::new();
    triangles.retain(|t| {
        let is_flat = middle(&points, *t).is_some();
        if is_flat {
            flat.push(*t);
        }
        !is_flat
    });
    if flat.is_empty() {
        return None;
    }
    let count = flat.len();
    // From the middle corner round: the middle, then the two ends.
    let from_middle = |t: [u32; 3]| middle(&points, t).map(|k| [t[k], t[(k + 1) % 3], t[(k + 2) % 3]]);
    // Two of them on one long side: the side between them is taken from one
    // middle to the other instead, which leaves two with shorter sides.
    let mut by_long_side: HashMap<(u32, u32), Vec<[u32; 3]>> = HashMap::new();
    while let Some(t) = flat.pop() {
        let [b, c, a] = from_middle(t)?;
        if a == b || b == c || c == a {
            continue;
        }
        match by_long_side.get_mut(&(a, c)).and_then(Vec::pop) {
            Some([other, _, _]) => flat.extend([[b, c, other], [other, a, b]]),
            None => by_long_side.entry((c, a)).or_default().push([b, c, a]),
        }
    }
    let mut flat: Vec<[u32; 3]> = by_long_side.into_values().flatten().collect();
    // Taking one out leaves its long side to the neighbour there, which is
    // parted at the middle corner. The longest go first, so that a neighbour
    // that was one of them is gone, with its short sides handed on.
    let length = |t: &[u32; 3]| (0..3).map(|k| (points[t[1] as usize][k] - points[t[2] as usize][k]).powi(2)).sum::<f64>();
    flat.sort_by(|s, t| length(t).total_cmp(&length(s)).then(s.cmp(t)));
    let mut sides: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (i, t) in triangles.iter().enumerate() {
        for k in 0..3 {
            sides.entry((t[k], t[(k + 1) % 3])).or_default().push(i);
        }
    }
    for [b, c, a] in flat {
        // Its long side runs from c to a; the neighbour's from a to c.
        let n = sides.get_mut(&(a, c)).and_then(Vec::pop)?;
        let at = (0..3).find(|&k| triangles[n][k] == a && triangles[n][(k + 1) % 3] == c)?;
        let d = triangles[n][(at + 2) % 3];
        let new = triangles.len();
        triangles[n] = [a, b, d];
        triangles.push([b, c, d]);
        if let Some(list) = sides.get_mut(&(c, d)) {
            list.iter_mut().filter(|i| **i == n).for_each(|i| *i = new);
        }
        for (side, i) in [((a, b), n), ((b, d), n), ((d, b), new), ((b, c), new)] {
            sides.entry(side).or_default().push(i);
        }
    }
    let mut uses: HashMap<(u32, u32), i32> = HashMap::new();
    for t in &triangles {
        for k in 0..3 {
            *uses.entry((t[k], t[(k + 1) % 3])).or_default() += 1;
        }
    }
    let closed = uses.iter().all(|(&(a, b), &n)| n == 1 && uses.get(&(b, a)) == Some(&1));
    closed.then(|| Closed { positions: points.into_iter().flatten().collect(), indices: triangles.into_iter().flatten().collect(), flat: count })
}

/// Of a triangle of no area, the corner between the two others (either of two
/// that are one).
fn middle(points: &[[f64; 3]], t: [u32; 3]) -> Option<usize> {
    let p = t.map(|i| points[i as usize]);
    let to = |a: [f64; 3], b: [f64; 3]| [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    // The corner across from the longest side.
    let across = |k: usize| to(p[(k + 1) % 3], p[(k + 2) % 3]);
    let k = (0..3).max_by(|&a, &b| dot(across(a), across(a)).total_cmp(&dot(across(b), across(b))))?;
    let (long, side) = (across(k), to(p[(k + 1) % 3], p[k]));
    let n = [long[1] * side[2] - long[2] * side[1], long[2] * side[0] - long[0] * side[2], long[0] * side[1] - long[1] * side[0]];
    // Off the long side by no more than the numbers' own rounding.
    (dot(n, n).sqrt() <= 1e-14 * dot(long, long)).then_some(k)
}
