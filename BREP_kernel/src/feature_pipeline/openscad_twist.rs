//! A twisted `linear_extrude` whose program says its `slices`: OpenSCAD's own
//! flat steps, exactly. Each step is a prism whose top is turned; each side of
//! it is two flat triangles. The sides of the section are cut into pieces
//! first, as `segments`, `$fn`, `$fs` and `$fa` ask.

type P = [f64; 2];

/// The most `slices` read as flat steps; more are meant as a smooth twist.
pub(super) const MOST_STEPS: f64 = 8.0;

/// How finely a program asks for the sides of a twisted section to be cut.
#[derive(Clone, Copy)]
pub(super) enum Pieces {
    /// So many in all, but at least one to a side.
    Total(f64),
    /// None longer than `length`, unless that makes `most` or more: then `most`.
    Length { length: f64, most: f64 },
}

impl Pieces {
    /// As `segments`, or without it `$fn`, `$fs` and `$fa` say.
    pub(super) fn of(segments: Option<f64>, fn_: f64, fs: f64, fa: f64) -> Pieces {
        match segments {
            Some(n) => Pieces::Total(n.trunc()),
            None if fn_ > 0.0 => Pieces::Total(fn_.trunc()),
            None => Pieces::Length { length: fs.max(0.01), most: (360.0 / fa.max(0.01)).ceil() },
        }
    }
}

/// The corner from which an outline's equal sides are counted.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Count {
    /// Its first: a shape drawn by itself.
    First,
    /// The one after its lowest point.
    Lowest,
    Unknown,
}

/// The most pieces one outline is cut into.
const MOST_PIECES: f64 = 2000.0;

/// The outline without the points that lie on a straight side of it.
pub(super) fn corners(ring: &[P]) -> Vec<P> {
    let mut ring = ring.to_vec();
    let size = ring.iter().flatten().fold(0.0f64, |m, c| m.max(c.abs()));
    let mut k = 0;
    while ring.len() > 2 && k < ring.len() {
        let n = ring.len();
        let (p, q, r) = (ring[(k + n - 1) % n], ring[k], ring[(k + 1) % n]);
        if turn(p, q, r).abs() <= 1e-12 * size * distance(p, r) {
            ring.remove(k);
            k = k.saturating_sub(1);
        } else {
            k += 1;
        }
    }
    ring
}

/// The outline with its sides, of the given `lengths`, cut into equal pieces. Where pieces are to be
/// shared, each further one goes to the side with the largest length /
/// (its pieces + 1/2). Of sides that stand equal there, where not all get
/// one, those at even steps get it, counted from the corner `count` names.
/// `Err` where that corner is not certain and the pieces depend on it.
pub(super) fn cut_sides(ring: &[P], lengths: &[f64], pieces: Pieces, count: Count) -> Result<Vec<P>, String> {
    let n = ring.len();
    let (mut counts, total) = match pieces {
        Pieces::Total(total) => (vec![1.0; n], total),
        Pieces::Length { length, most } => {
            let counts: Vec<f64> = lengths.iter().map(|l| (l / length * (1.0 - 1e-12)).ceil().max(1.0)).collect();
            if counts.iter().sum::<f64>() < most { (counts, 0.0) } else { (vec![1.0; n], most) }
        }
    };
    if total.max(counts.iter().sum()) > MOST_PIECES {
        return Err(format!("its sides are cut into more than {MOST_PIECES} pieces"));
    }
    let mut left = (total - counts.iter().sum::<f64>()).max(0.0) as usize;
    while left > 0 {
        let share = |i: usize| lengths[i] / (counts[i] + 0.5);
        let top = (0..n).map(share).fold(0.0, f64::max);
        let equal: Vec<usize> = (0..n).filter(|&i| share(i) >= 0.999 * top).collect();
        if equal.len() <= left {
            left -= equal.len();
            equal.into_iter().for_each(|i| counts[i] += 1.0);
            continue;
        }
        let from = |begin: usize| {
            let equal: Vec<usize> = (0..n).map(|j| (begin + j) % n).filter(|i| equal.contains(i)).collect();
            let mut given: Vec<usize> = (0..left).map(|j| equal[j * equal.len() / left]).collect();
            given.sort_unstable();
            given
        };
        let mut given: Vec<Vec<usize>> = match count {
            Count::First => vec![from(0)],
            Count::Lowest => after_lowest(ring).into_iter().map(from).collect(),
            Count::Unknown => (0..n).map(from).collect(),
        };
        given.dedup();
        let [given] = &given[..] else { return Err("which of its equal sides are cut depends on the corner they are counted from, which is not certain".into()) };
        given.iter().for_each(|&i| counts[i] += 1.0);
        break;
    }
    let mut out = Vec::new();
    for i in 0..n {
        let (a, b, k) = (ring[i], ring[(i + 1) % n], counts[i]);
        out.extend((0..k as usize).map(|j| [a[0] + (b[0] - a[0]) * j as f64 / k, a[1] + (b[1] - a[1]) * j as f64 / k]));
    }
    Ok(out)
}

/// The corner after the lowest point of the outline, of a level lowest side
/// after its right end; both where the side is level but for a last digit,
/// none when corners apart are equally low.
fn after_lowest(ring: &[P]) -> Vec<usize> {
    let n = ring.len();
    let size = ring.iter().flatten().fold(0.0f64, |m, c| m.max(c.abs()));
    let low = ring.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    let at: Vec<usize> = (0..n).filter(|&i| ring[i][1] <= low + 1e-9 * size).collect();
    let lowest = match at[..] {
        [i] => vec![i],
        [i, j] if j == i + 1 || (i == 0 && j == n - 1) => {
            if ring[i][1] != ring[j][1] { vec![i, j] } else if ring[i][0] > ring[j][0] { vec![i] } else { vec![j] }
        }
        _ => Vec::new(),
    };
    lowest.into_iter().map(|i| (i + 1) % n).collect()
}

/// The turning steps of an extrusion: `z` its ends, `twist` in degrees, the
/// `scale` at the top, laid along the axes after the turn.
pub(super) struct Steps {
    pub z: [f64; 2],
    pub twist: f64,
    pub scale: [f64; 2],
    pub count: usize,
}

impl Steps {
    fn at(&self, p: P, k: usize) -> P {
        let part = k as f64 / self.count as f64;
        let (s, c) = (-self.twist * part).to_radians().sin_cos();
        let f = self.scale.map(|s| 1.0 + (s - 1.0) * part);
        [f[0] * (c * p[0] - s * p[1]), f[1] * (s * p[0] + c * p[1])]
    }

    /// The length of each side of the outline, the greatest it has at any
    /// level, turned and scaled: so OpenSCAD measures a side it cuts.
    pub(super) fn lengths(&self, ring: &[P]) -> Vec<f64> {
        let n = ring.len();
        if self.scale[0] == self.scale[1] {
            return (0..n).map(|i| distance(ring[i], ring[(i + 1) % n]) * self.scale[0].max(1.0)).collect();
        }
        (0..n).map(|i| (0..=self.count).map(|k| distance(self.at(ring[i], k), self.at(ring[(i + 1) % n], k))).fold(0.0, f64::max)).collect()
    }

    /// Whether the side from `a[0]` to `a[1]`, at `b` a step up, is cut from
    /// `a[0]` to `b[1]`: the shorter way, of equal ones as the twist goes.
    fn first_way(&self, a: [P; 2], b: [P; 2]) -> bool {
        let (d, e) = (distance(a[0], b[1]), distance(a[1], b[0]));
        if (d - e).abs() <= 1e-9 * (d + e) { self.twist > 0.0 } else { d < e }
    }

    /// Whether a step of the outlines `rings`, each counter-clockwise, runs through itself. Its level
    /// section has a corner on each edge and on each side's cut, and each
    /// moves straight as the level rises: so it is found out exactly where
    /// one first comes to lie on another side.
    pub(super) fn cross(&self, rings: &[Vec<P>]) -> bool {
        (0..self.count).any(|k| {
            let mut corners: Vec<[P; 2]> = Vec::new();
            let mut sides: Vec<[usize; 2]> = Vec::new();
            for ring in rings {
                let (n, first) = (ring.len(), corners.len());
                for i in 0..n {
                    let (p, q) = (ring[i], ring[(i + 1) % n]);
                    let (a, b) = ([self.at(p, k), self.at(q, k)], [self.at(p, k + 1), self.at(q, k + 1)]);
                    corners.push([a[0], b[0]]);
                    corners.push(if self.first_way(a, b) { [a[0], b[1]] } else { [a[1], b[0]] });
                }
                sides.extend((0..2 * n).map(|i| [first + i, first + (i + 1) % (2 * n)]));
            }
            meets_itself(&corners, &sides)
        })
    }

    /// The corners and faces (clockwise seen from outside, as a program lists
    /// a polyhedron's) of the outline `ring`, counter-clockwise, through the
    /// steps: the bottom, the top, then the sides.
    pub(super) fn polyhedron(&self, ring: &[P]) -> (Vec<[f64; 3]>, Vec<Vec<usize>>) {
        let n = ring.len();
        let rise = (self.z[1] - self.z[0]) / self.count as f64;
        let rows: Vec<Vec<P>> = (0..=self.count).map(|k| ring.iter().map(|&p| self.at(p, k)).collect()).collect();
        let level = |k: usize| if k == self.count { self.z[1] } else { self.z[0] + rise * k as f64 };
        let points = rows.iter().enumerate().flat_map(|(k, row)| row.iter().map(move |p| [p[0], p[1], level(k)])).collect();
        let mut faces: Vec<Vec<usize>> = vec![(0..n).collect(), (self.count * n..rows.len() * n).rev().collect()];
        for l in 0..self.count {
            for i in 0..n {
                let j = (i + 1) % n;
                let (a, b, c, d) = (l * n + i, l * n + j, (l + 1) * n + j, (l + 1) * n + i);
                if self.first_way([rows[l][i], rows[l][j]], [rows[l + 1][i], rows[l + 1][j]]) {
                    faces.extend([vec![c, b, a], vec![d, c, a]]);
                } else {
                    faces.extend([vec![d, b, a], vec![d, c, b]]);
                }
            }
        }
        (points, faces)
    }

    /// The corners, the faces and the holes in them of the outline `ring`
    /// less the outlines `holes`, all counter-clockwise; the faces run
    /// counter-clockwise seen from outside, the holes in them clockwise.
    pub(super) fn pierced(&self, ring: &[P], holes: &[&Vec<P>]) -> (Vec<[f64; 3]>, Vec<Vec<usize>>, Vec<(usize, Vec<usize>)>) {
        let (mut points, mut faces) = self.polyhedron(ring);
        faces.iter_mut().for_each(|f| f.reverse());
        let mut loops = Vec::new();
        for hole in holes {
            let first = points.len();
            let (more, walls) = self.polyhedron(hole);
            points.extend(more);
            // Seen from inside the hole, its walls and ends run the other way.
            let mut walls = walls.into_iter().map(|f| f.into_iter().map(|i| first + i).collect::<Vec<_>>());
            loops.extend((0..2).zip(walls.by_ref()));
            faces.extend(walls);
        }
        (points, faces, loops)
    }
}

/// Whether outlines whose corners run straight from one place to another
/// touch or cross on the way, the ends themselves left out: whether they do
/// half way, or a corner comes onto a side it is no end of.
fn meets_itself(corners: &[[P; 2]], sides: &[[usize; 2]]) -> bool {
    const END: f64 = 1e-9;
    // Exact at both ends, where corners stand on one another.
    let at = |c: usize, t: f64| -> P {
        let [from, to] = corners[c];
        if t == 1.0 { to } else { std::array::from_fn(|k| from[k] + (to[k] - from[k]) * t) }
    };
    let boxed = |ends: &[usize]| {
        ends.iter().flat_map(|&c| corners[c]).fold([[f64::INFINITY; 2], [f64::NEG_INFINITY; 2]], |b, p| [[b[0][0].min(p[0]), b[0][1].min(p[1])], [b[1][0].max(p[0]), b[1][1].max(p[1])]])
    };
    let size = corners.iter().flatten().flatten().fold(0.0f64, |m, c| m.max(c.abs()));
    let apart = |a: &[P; 2], b: &[P; 2]| (0..2).any(|k| a[1][k] < b[0][k] - 1e-12 * size || b[1][k] < a[0][k] - 1e-12 * size);
    let side_boxes: Vec<[P; 2]> = sides.iter().map(|s| boxed(s)).collect();
    let corner_boxes: Vec<[P; 2]> = (0..corners.len()).map(|c| boxed(&[c])).collect();
    for (&[a, b], reach) in sides.iter().zip(&side_boxes) {
        for c in 0..corners.len() {
            if c == a || c == b || apart(reach, &corner_boxes[c]) {
                continue;
            }
            // Twice the area of the corner and the side, and how far the
            // corner lies past the side's ends: both of degree two in t.
            let area = |t: f64| turn(at(a, t), at(b, t), at(c, t));
            let past = |t: f64| {
                let (a, b, c) = (at(a, t), at(b, t), at(c, t));
                (c[0] - a[0]) * (c[0] - b[0]) + (c[1] - a[1]) * (c[1] - b[1])
            };
            let (times, always) = match zeros(&area, 1e-12 * size * size) {
                Some(times) => (times, false),
                None => (zeros(&past, 1e-12 * size * size).unwrap_or_else(|| vec![0.5]), true),
            };
            if times.into_iter().any(|t| t > END && t < 1.0 - END && (always || past(t) <= 1e-12 * size * size)) || (always && past(0.5) <= 0.0) {
                return true;
            }
        }
    }
    let half: Vec<P> = (0..corners.len()).map(|c| at(c, 0.5)).collect();
    sides.iter().enumerate().any(|(i, &[a, b])| {
        sides[..i].iter().zip(&side_boxes).any(|(&[c, d], reach)| {
            a != d && b != c && !apart(reach, &side_boxes[i]) && {
                let [a, b, c, d] = [a, b, c, d].map(|k| half[k]);
                turn(a, b, c) * turn(a, b, d) < 0.0 && turn(c, d, a) * turn(c, d, b) < 0.0
            }
        })
    })
}

/// Where a function of degree two or less in t is zero; `None` when it is
/// nowhere more than `none` from it. A zero at an end that is exact there
/// does not blur into the inside.
fn zeros(f: &dyn Fn(f64) -> f64, none: f64) -> Option<Vec<f64>> {
    let (f0, f1, f2) = (f(0.0), f(0.5), f(1.0));
    let (a, b, c) = (2.0 * (f0 + f2) - 4.0 * f1, 4.0 * f1 - 3.0 * f0 - f2, f0);
    if f0.abs().max(f1.abs()).max(f2.abs()) <= none {
        return None;
    }
    if f2 == 0.0 && f0 != 0.0 {
        return zeros(&|t| f(1.0 - t), none).map(|times| times.into_iter().map(|t| 1.0 - t).collect());
    }
    let d = b * b - 4.0 * a * c;
    if d < 0.0 {
        return Some(Vec::new());
    }
    let q = -0.5 * (b + if b < 0.0 { -d.sqrt() } else { d.sqrt() });
    Some([q / a, c / q].into_iter().filter(|t| t.is_finite()).collect())
}

/// Twice the area of the triangle, positive when it turns left.
fn turn(a: P, b: P, c: P) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn distance(a: P, b: P) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}
