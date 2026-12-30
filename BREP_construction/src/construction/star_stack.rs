//! Bodies that cannot pass through themselves, proved from their control
//! points as they are built.
//!
//! **A stack.** Side skins S(u, v) run from a section in one plane, v = 0, to
//! one in a parallel plane, v = 1. Let z be the height over the first plane.
//! Where z rises strictly with v all over every skin, each height between the
//! planes meets each skin in one arc running from side to side, and the arcs
//! close up into one curve. Where that curve turns strictly one way about the
//! point of a fixed line at its height, and once round in all, it is star
//! shaped, so simple. Curves at different heights do not meet, and the caps
//! lie in the end planes, which the skins reach only along the caps' own rims.
//!
//! With P = (X, Y, Z, W) a skin in homogeneous coordinates sheared to put the
//! line on the z axis, the rise is the sign of Z_v W − Z W_v, and the turn
//! that of det[(X, Y, 0, 0), P, P_u, P_v]. Both are polynomials, positive
//! where their Bernstein coefficients are; a patch where some are not is
//! halved, a bounded number of times. On a patch whose rows are level, with
//! weights that are products a(u) b(v), the turn has the sign of X Y_u − Y X_u.
//!
//! A row drawn as one point (a corner carried to a side or an arc) has no turn
//! of its own: there the determinant is zero, and it is asked to be positive
//! next to it. The curve at that height is what the other skins make of it.
//!
//! **A section turned about an axis** it stays clear of, through less than a
//! full turn, passes through itself only if the section does; the same reading
//! in its plane, X Y_u − Y X_u, proves it simple.
//!
//! **A mitred run** is a chain of prisms, each along its own direction from one
//! ring to the next. A leg whose rulings all run forward, about a section that
//! is star shaped seen along them, is simple. Legs that share a ring lie on the
//! two sides of its plane, and legs that share none are parted by some plane
//! between their control points, so by one between the legs.
//!
//! Nothing here says a body is wrong. What is not proved is read as before.
use crate::topology::BrepSolid;
use crate::{NurbsCurve, NurbsSurface, Vec3, Vec4};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

pub(crate) fn enabled() -> bool {
    crate::switch!("BREP_CONSTRUCTION_STAR_STACK", true)
}

/// Halvings of one patch, and patches read in all.
const DEEPEST: usize = 8;
const MOST: usize = 2048;
/// Neighbours share their side to this part of the body's size, or the curves
/// round it are not known to close.
const SEAM: f64 = 1e-12;
/// A coefficient counts as positive above this part of its terms' size.
const MARGIN: f64 = 1e-9;

/// A polynomial patch: Bernstein coefficients of degree (m, n), row by row,
/// each times its two binomials, so that products are plain convolutions.
#[derive(Clone)]
struct Poly {
    m: usize,
    n: usize,
    c: Vec<f64>,
}

fn binomial(n: usize, k: usize) -> f64 {
    (0..k).fold(1.0, |b, i| b * (n - i) as f64 / (i + 1) as f64)
}

impl Poly {
    fn new(m: usize, n: usize, at: impl Fn(usize, usize) -> f64) -> Self {
        let c = (0..=m).flat_map(|i| (0..=n).map(move |j| (i, j))).map(|(i, j)| at(i, j) * binomial(m, i) * binomial(n, j)).collect();
        Self { m, n, c }
    }
    fn times(&self, other: &Self) -> Self {
        let (m, n) = (self.m + other.m, self.n + other.n);
        let mut c = vec![0.0; (m + 1) * (n + 1)];
        for i in 0..=self.m {
            for j in 0..=self.n {
                let a = self.c[i * (self.n + 1) + j];
                for k in 0..=other.m {
                    for l in 0..=other.n {
                        c[(i + k) * (n + 1) + j + l] += a * other.c[k * (other.n + 1) + l];
                    }
                }
            }
        }
        Self { m, n, c }
    }
    fn plus(mut self, other: &Self, by: f64) -> Self {
        debug_assert_eq!((self.m, self.n), (other.m, other.n));
        self.c.iter_mut().zip(&other.c).for_each(|(a, b)| *a += by * b);
        self
    }
    /// The least and greatest Bernstein coefficients, which bound it.
    fn range(&self) -> [f64; 2] {
        self.range_between([false; 2])
    }
    /// The same without the first or the last column in v, where the
    /// polynomial is known to vanish.
    fn range_between(&self, vanishes: [bool; 2]) -> [f64; 2] {
        let mut range = [f64::INFINITY, f64::NEG_INFINITY];
        for i in 0..=self.m {
            for j in usize::from(vanishes[0])..=self.n - usize::from(vanishes[1]) {
                let c = self.c[i * (self.n + 1) + j] / (binomial(self.m, i) * binomial(self.n, j));
                if !c.is_finite() {
                    return [f64::NEG_INFINITY, f64::INFINITY];
                }
                range = [range[0].min(c), range[1].max(c)];
            }
        }
        range
    }
}

/// a₀(b₁c₂ − b₂c₁) − …: the determinant of three rows.
fn det3(a: [&Poly; 3], b: [&Poly; 3], c: [&Poly; 3]) -> Poly {
    let minor = |i: usize, j: usize| b[i].times(c[j]).plus(&b[j].times(c[i]), -1.0);
    a[0].times(&minor(1, 2)).plus(&a[1].times(&minor(0, 2)), -1.0).plus(&a[2].times(&minor(0, 1)), 1.0)
}

/// A Bézier patch, `net[i][j]` with i along u.
type Net = Vec<Vec<Vec4>>;

fn blend(a: Vec4, b: Vec4, t: f64) -> Vec4 {
    a.scale(1.0 - t).add(b.scale(t))
}

fn spans(knots: &[f64], points: &[Vec4], degree: usize) -> Option<Vec<Vec<Vec4>>> {
    // It hands over the upper of two points first, with the share of the upper.
    let zero = Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };
    crate::curve::bezier_decompose_raw(knots, points, degree, zero, |upper, lower, share| blend(lower, upper, share))
}

fn transposed(net: &Net) -> Net {
    (0..net[0].len()).map(|j| net.iter().map(|row| row[j]).collect()).collect()
}

/// The Bézier patches of a surface.
fn patches(surface: &NurbsSurface) -> Option<Vec<Net>> {
    let columns = transposed(&surface.control_points);
    // [column][span][i]
    let along_u = columns.iter().map(|column| spans(&surface.knots_u, column, surface.degree_u)).collect::<Option<Vec<_>>>()?;
    let mut nets = Vec::new();
    for span in 0..along_u[0].len() {
        // [i][span][j]
        let rows = (0..=surface.degree_u)
            .map(|i| {
                let row = along_u.iter().map(|column| column[span][i]).collect::<Vec<_>>();
                spans(&surface.knots_v, &row, surface.degree_v)
            })
            .collect::<Option<Vec<_>>>()?;
        nets.extend((0..rows[0].len()).map(|k| rows.iter().map(|row| row[k].clone()).collect::<Net>()));
    }
    Some(nets)
}

/// Both halves of every row.
fn halved(net: &Net) -> [Net; 2] {
    let mut halves = [Vec::new(), Vec::new()];
    for row in net {
        let (mut work, mut low, mut high) = (row.clone(), Vec::new(), Vec::new());
        while !work.is_empty() {
            low.push(work[0]);
            high.push(work[work.len() - 1]);
            work = work.windows(2).map(|pair| blend(pair[0], pair[1], 0.5)).collect();
        }
        high.reverse();
        halves[0].push(low);
        halves[1].push(high);
    }
    halves
}

/// Whether a row of a patch is one point.
fn collapsed(net: &Net, j: usize) -> bool {
    let first = net[0][j];
    let size = first.x.abs().max(first.y.abs()).max(first.z.abs());
    net.iter().all(|row| {
        let (a, b) = (first.scale(row[j].w), row[j].scale(first.w));
        (a.x - b.x).abs().max((a.y - b.y).abs()).max((a.z - b.z).abs()) <= 4.0 * f64::EPSILON * size * row[j].w
    })
}

/// Whether every row of a patch is level and the weights are products
/// a(u) b(v), so that the height does not depend on u.
fn level(net: &Net) -> bool {
    let first = &net[0];
    let size = first.iter().map(|p| (p.z / p.w).abs()).fold(0.0, f64::max);
    net.iter().all(|row| {
        row.iter().zip(first).all(|(p, q)| {
            (p.z / p.w - q.z / q.w).abs() <= 1e-13 * size && (p.w * first[0].w - q.w * row[0].w).abs() <= 8.0 * f64::EPSILON * p.w * first[0].w
        })
    })
}

/// Whether the skin rises and turns the way `sense` says all over `net`;
/// `None` where the coefficients do not tell.
fn holds(net: &Net, sense: f64) -> Option<bool> {
    let (p, q) = (net.len() - 1, net[0].len() - 1);
    let vanishes = [collapsed(net, 0), collapsed(net, q)];
    let turns = |turn: &Poly, margin: f64| {
        let [least, most] = turn.range_between(vanishes);
        let (near, far) = if sense > 0.0 { (least, most) } else { (-most, -least) };
        if near > margin.max(MARGIN * far) {
            return Some(true);
        }
        // The corner coefficients are values: one of the wrong sign ends it.
        let corners = [0, turn.n].into_iter().filter(|&j| !vanishes[usize::from(j > 0)]).flat_map(|j| [j, turn.m * (turn.n + 1) + j]);
        corners.into_iter().any(|at| turn.c[at] * sense < -margin).then_some(false)
    };
    let part = |pick: fn(Vec4) -> f64| {
        let along_u = Poly::new(p - 1, q, |i, j| p as f64 * (pick(net[i + 1][j]) - pick(net[i][j])));
        let along_v = Poly::new(p, q - 1, |i, j| q as f64 * (pick(net[i][j + 1]) - pick(net[i][j])));
        [Poly::new(p, q, |i, j| pick(net[i][j])), along_u, along_v]
    };
    let size = |poly: &Poly| poly.range().iter().fold(0.0f64, |most, c| most.max(c.abs()));
    if level(net) {
        let row = |pick: fn(Vec4) -> f64| {
            [Poly::new(0, q, |_, j| pick(net[0][j])), Poly::new(0, q - 1, |_, j| q as f64 * (pick(net[0][j + 1]) - pick(net[0][j])))]
        };
        let (z, w) = (row(|c| c.z), row(|c| c.w));
        let rise = z[1].times(&w[0]).plus(&z[0].times(&w[1]), -1.0);
        let along = |pick: fn(Vec4) -> f64| {
            [Poly::new(p, q, |i, j| pick(net[i][j])), Poly::new(p - 1, q, |i, j| p as f64 * (pick(net[i + 1][j]) - pick(net[i][j])))]
        };
        let (x, y) = (along(|c| c.x), along(|c| c.y));
        let margin = 16.0 * f64::EPSILON * (size(&x[0]) * size(&y[1]) + size(&y[0]) * size(&x[1]));
        let turned = turns(&x[0].times(&y[1]).plus(&y[0].times(&x[1]), -1.0), margin);
        let rises = rise.range()[0] > MARGIN * (size(&z[1]) * size(&w[0]) + size(&z[0]) * size(&w[1]));
        return turned.filter(|&turned| rises || !turned);
    }
    let [x, y, z, w] = [part(|c| c.x), part(|c| c.y), part(|c| c.z), part(|c| c.w)];
    let rise = z[2].times(&w[0]).plus(&z[0].times(&w[2]), -1.0);
    if !(rise.range()[0] > MARGIN * (size(&z[2]) * size(&w[0]) + size(&z[0]) * size(&w[2]))) {
        return None;
    }
    let rows = |a: &'_ [Poly; 3]| [size(&a[0]), size(&a[1]), size(&a[2])];
    let minor = |a: &[Poly; 3]| det3([&a[0], &z[0], &w[0]], [&a[1], &z[1], &w[1]], [&a[2], &z[2], &w[2]]);
    let turn = x[0].times(&minor(&y)).plus(&y[0].times(&minor(&x)), -1.0);
    let [sx, sy, sz, sw] = [rows(&x), rows(&y), rows(&z), rows(&w)];
    // Every term of the determinant, by size.
    let terms = |a: [f64; 3]| {
        [(0, 1, 2), (0, 2, 1), (1, 0, 2), (1, 2, 0), (2, 0, 1), (2, 1, 0)].iter().map(|&(i, j, k)| a[i] * sz[j] * sw[k]).sum::<f64>()
    };
    let margin = 16.0 * f64::EPSILON * (sx[0] * terms(sy) + sy[0] * terms(sx));
    turns(&turn, margin)
}

/// The same for a whole skin of one span along u whose rows are level, each
/// at one height, and whose weights do not change on the way up. At a height
/// the curve is Σ N_j(v) row_j, so its turn is Σ N_j N_k of the turns between
/// pairs of rows that act together: it has one sign where each of those has.
fn rows_turn(skin: &NurbsSurface, sense: f64) -> bool {
    let (p, q, net) = (skin.degree_u, skin.degree_v, &skin.control_points);
    let count = net[0].len();
    if net.len() != p + 1 || p > 3 || count < 2 {
        return false;
    }
    let size = net[0].iter().map(|c| (c.z / c.w).abs()).fold(0.0, f64::max);
    let level = net.iter().all(|column| {
        column.iter().zip(&net[0]).all(|(c, d)| c.w == column[0].w && (c.z / c.w - d.z / d.w).abs() <= 1e-13 * size)
    });
    // The spline rises where its heights do, and by more than rounding.
    let step = |j: usize| net[0][j + 1].z / net[0][j + 1].w - net[0][j].z / net[0][j].w;
    if !level || !(0..count - 1).all(|j| step(j) > MARGIN * size) {
        return false;
    }
    // Bernstein weights of the product of degrees p and p − 1.
    let mut weight = [[0.0; 3]; 4];
    for (i, row) in weight.iter_mut().enumerate().take(p + 1) {
        for (k, w) in row.iter_mut().enumerate().take(p) {
            *w = p as f64 * binomial(p, i) * binomial(p - 1, k) / binomial(2 * p - 1, i + k);
        }
    }
    let ends = [collapsed(net, 0), collapsed(net, count - 1)];
    let (mut near, mut far, mut reach) = (f64::INFINITY, 0.0f64, 0.0f64);
    for column in net {
        for c in column {
            reach = reach.max(c.x.abs()).max(c.y.abs());
        }
    }
    for j in 0..count {
        for k in j..count.min(j + q + 1) {
            if j == k && (j == 0 && ends[0] || j == count - 1 && ends[1]) {
                continue;
            }
            let mut turn = [0.0; 6];
            for i in 0..=p {
                for l in 0..p {
                    let between = |a: usize, b: usize| {
                        let (at, from, to) = (net[i][a], net[l][b], net[l + 1][b]);
                        at.x * (to.y - from.y) - at.y * (to.x - from.x)
                    };
                    turn[i + l] += weight[i][l] * (between(j, k) + between(k, j));
                }
            }
            for value in &turn[..2 * p] {
                // Written so that a value that is no number is not passed.
                if !(value * sense > 0.0) {
                    return false;
                }
                near = near.min(value.abs());
                far = far.max(value.abs());
            }
        }
    }
    near > (64.0 * f64::EPSILON * reach * reach).max(MARGIN * far)
}

fn proved(net: Net, sense: f64, depth: usize, left: &mut usize) -> bool {
    if *left == 0 {
        return false;
    }
    *left -= 1;
    match holds(&net, sense) {
        Some(true) => return true,
        Some(false) => return false,
        None if depth == 0 => return false,
        None => {}
    }
    let quarters = halved(&net).into_iter().flat_map(|half| halved(&transposed(&half)).map(|quarter| transposed(&quarter)));
    quarters.into_iter().all(|quarter| proved(quarter, sense, depth - 1, left))
}

/// The angle Bézier arcs turn through about the z axis, or `None` where some
/// step is too long to be read, or a point is on the axis.
fn turn(arcs: &[Vec<Vec4>]) -> Option<f64> {
    let mut total = 0.0;
    for arc in arcs {
        let at = |t: f64| {
            let mut work = arc.clone();
            while work.len() > 1 {
                work = work.windows(2).map(|pair| blend(pair[0], pair[1], t)).collect();
            }
            work[0]
        };
        let mut before = at(0.0);
        for k in 1..=8 {
            let next = at(k as f64 / 8.0);
            let step = (before.x * next.y - before.y * next.x).atan2(before.x * next.x + before.y * next.y);
            if !(step.abs() < FRAC_PI_2) || !(before.x.hypot(before.y) > 0.0) {
                return None;
            }
            total += step;
            before = next;
        }
    }
    Some(total)
}

fn once_round(total: f64) -> bool {
    (total.abs() - TAU).abs() < 1e-6 * PI
}

/// Whether the body between the planes through `from` and `to` square to
/// `normal`, its sides `skins` (u along the sections, v from the first plane to
/// the second) and its ends plane caps, is proved not to pass through itself.
/// `from` and `to` are any points well inside the end sections.
pub(crate) fn stack_is_simple(skins: &[NurbsSurface], from: Vec3, to: Vec3, normal: Vec3) -> bool {
    stack(skins, from, to, normal).unwrap_or(false)
}

fn stack(skins: &[NurbsSurface], from: Vec3, to: Vec3, normal: Vec3) -> Option<bool> {
    let run = to.sub(from);
    let up = if run.dot(normal) < 0.0 { normal.scale(-1.0) } else { normal };
    let height = run.dot(up);
    let e1 = up.perpendicular().ok()?;
    let e2 = up.cross(e1);
    let lean = run.scale(1.0 / height);
    let mut extent = height;
    let mut worst = 0.0f64;
    let mut sheared = Vec::with_capacity(skins.len());
    for skin in skins {
        let last = skin.control_points.first()?.len() - 1;
        let mut moved = skin.clone();
        for row in &mut moved.control_points {
            for (j, point) in row.iter_mut().enumerate() {
                if !(point.w > 0.0) {
                    return None;
                }
                let place = point.point().ok()?.sub(from);
                let z = place.dot(up);
                extent = extent.max(place.length());
                if j == 0 {
                    worst = worst.max(z.abs());
                } else if j == last {
                    worst = worst.max((z - height).abs());
                }
                let across = place.sub(lean.scale(z));
                *point = Vec4::from_point(Vec3::new(across.dot(e1), across.dot(e2), z), point.w);
            }
        }
        sheared.push(moved);
    }
    // The end rows lie in the end planes, and those stand apart.
    if !(height > 1e-6 * extent) || worst > 1e-9 * extent {
        return None;
    }
    let closed = (0..sheared.len()).all(|k| {
        let (skin, next) = (&sheared[k], &sheared[(k + 1) % sheared.len()]);
        skin.degree_v == next.degree_v
            && skin.knots_v == next.knots_v
            && match (skin.control_points.last(), next.control_points.first()) {
                (Some(side), Some(other)) => same_points(side, other, SEAM * extent),
                _ => false,
            }
    });
    if !closed {
        return None;
    }
    let first = sheared.iter().map(|skin| spans(&skin.knots_u, &transposed(&skin.control_points)[0], skin.degree_u)).collect::<Option<Vec<_>>>()?;
    let total = turn(&first.concat())?;
    if !once_round(total) {
        return None;
    }
    // Level walls are mostly shown from their own rows, without a patch cut.
    let rest = sheared.iter().filter(|skin| !rows_turn(skin, total)).collect::<Vec<_>>();
    let nets = rest.into_iter().map(patches).collect::<Option<Vec<_>>>()?;
    let mut left = MOST;
    Some(nets.into_iter().flatten().all(|net| proved(net, total, DEEPEST, &mut left)))
}

fn same_points(a: &[Vec4], b: &[Vec4], within: f64) -> bool {
    a.len() == b.len()
        && a.iter().zip(b).all(|(a, b)| {
            matches!((a.point(), b.point()), (Ok(p), Ok(q)) if p.sub(q).length() <= within) && (a.w - b.w).abs() <= SEAM * a.w.abs()
        })
}

/// Whether the closed plane section `solid` was turned from is proved simple,
/// and is the one its own edges carry (the turn may have levelled an edge).
pub(crate) fn turned_section_is_simple(solid: &BrepSolid, section: &[NurbsCurve], normal: Vec3) -> bool {
    let points = section.iter().flat_map(|curve| &curve.control_points).filter_map(|point| point.point().ok()).collect::<Vec<_>>();
    if points.is_empty() {
        return false;
    }
    let inside = points.iter().fold(Vec3::new(0.0, 0.0, 0.0), |sum, &p| sum.add(p)).scale(1.0 / points.len() as f64);
    let extent = points.iter().map(|p| p.sub(inside).length()).fold(0.0, f64::max);
    let carried = |curve: &NurbsCurve| {
        let mut back = curve.control_points.clone();
        back.reverse();
        solid.edges.iter().any(|edge| {
            let points = &edge.curve.control_points;
            edge.curve.degree == curve.degree
                && (same_points(points, &curve.control_points, SEAM * extent) || same_points(points, &back, SEAM * extent))
                && matches!(edge.curve.domain(), Ok([a, b]) if edge.t0.min(edge.t1) == a && edge.t0.max(edge.t1) == b)
        })
    };
    section.iter().all(carried) && star(section, inside, normal, extent).unwrap_or(false)
}

/// Whether a run of straight walls is proved not to pass through itself: leg k
/// runs from ring k to the next, corner to corner, the last one back to ring 0
/// where the run is `closed`; an open run is capped in its end rings' planes.
pub(crate) fn mitred_run_is_simple(rings: &[Vec<NurbsCurve>], closed: bool) -> bool {
    mitred(rings, closed).unwrap_or(false)
}

fn mitred(rings: &[Vec<NurbsCurve>], closed: bool) -> Option<bool> {
    let points = rings
        .iter()
        .map(|ring| ring.iter().flat_map(|curve| &curve.control_points).map(|p| if p.w > 0.0 { p.point().ok() } else { None }).collect())
        .collect::<Option<Vec<Vec<Vec3>>>>()?;
    let mean = |ring: &[Vec3]| ring.iter().fold(Vec3::new(0.0, 0.0, 0.0), |sum, &p| sum.add(p)).scale(1.0 / ring.len() as f64);
    let origin = mean(points.first()?);
    let extent = points.iter().flatten().map(|p| p.sub(origin).length()).fold(0.0, f64::max);
    let count = if closed { rings.len() } else { rings.len() - 1 };
    let next = |leg: usize| (leg + 1) % rings.len();
    let mut along = Vec::with_capacity(count);
    for leg in 0..count {
        let (from, to) = (&points[leg], &points[next(leg)]);
        let alike = |(a, b): (&NurbsCurve, &NurbsCurve)| {
            a.degree == b.degree
                && a.knots == b.knots
                && a.control_points.len() == b.control_points.len()
                && a.control_points.iter().zip(&b.control_points).all(|(p, q)| (p.w - q.w).abs() <= SEAM * p.w)
        };
        if rings[leg].len() != rings[next(leg)].len() || !rings[leg].iter().zip(&rings[next(leg)]).all(alike) {
            return None;
        }
        let way = mean(to).sub(mean(from)).normalized().ok()?;
        let forward = from.iter().zip(to).all(|(p, q)| {
            let run = q.sub(*p);
            let length = run.dot(way);
            length > 1e-6 * extent && run.sub(way.scale(length)).length() <= 1e-10 * extent
        });
        let ring = mean(from);
        let size = from.iter().map(|p| p.sub(ring).length()).fold(0.0, f64::max);
        if !forward || star(&rings[leg], ring, way, size) != Some(true) {
            return None;
        }
        along.push(way);
    }
    let level = |ring: usize, normal: Vec3| {
        points[ring].iter().map(|p| p.sub(origin).dot(normal)).fold([f64::INFINITY, f64::NEG_INFINITY], |r, h| [r[0].min(h), r[1].max(h)])
    };
    let mut normals = Vec::with_capacity(count);
    for leg in 0..count {
        let after = if leg + 1 < count { leg + 1 } else if closed { 0 } else { break };
        let normal = along[leg].add(along[after]).normalized().ok()?;
        let [ring, far, on] = [level(leg, normal), level(next(after), normal), level(after, normal)];
        if on[1] - on[0] > 1e-10 * extent || !(ring[1] < on[0] - 1e-7 * extent) || !(far[0] > on[1] + 1e-7 * extent) {
            return None;
        }
        normals.push(normal);
    }
    let parted = |a: usize, b: usize, normal: Vec3| {
        let hull = |leg: usize| {
            let (one, two) = (level(leg, normal), level(next(leg), normal));
            [one[0].min(two[0]), one[1].max(two[1])]
        };
        let (a, b) = (hull(a), hull(b));
        a[1] + 1e-7 * extent < b[0] || b[1] + 1e-7 * extent < a[0]
    };
    for a in 0..count {
        for b in a + 2..count {
            if closed && a == 0 && b == count - 1 {
                continue;
            }
            let across = along[a].cross(along[b]).normalized().ok();
            if !normals.iter().chain(&along).copied().chain(across).any(|normal| parted(a, b, normal)) {
                return None;
            }
        }
    }
    Some(true)
}

/// Whether the section is one closed curve, star shaped about `inside`, seen
/// along `normal`.
fn star(section: &[NurbsCurve], inside: Vec3, normal: Vec3, extent: f64) -> Option<bool> {
    let closed = (0..section.len()).all(|k| {
        let (end, start) = (section[k].control_points.last(), section[(k + 1) % section.len()].control_points.first());
        matches!((end.map(|p| p.point()), start.map(|p| p.point())), (Some(Ok(p)), Some(Ok(q))) if p.sub(q).length() <= SEAM * extent)
    });
    if !closed {
        return None;
    }
    let e1 = normal.perpendicular().ok()?;
    let e2 = normal.normalized().ok()?.cross(e1);
    let mut arcs = Vec::new();
    for curve in section {
        let moved = curve
            .control_points
            .iter()
            .map(|point| {
                let place = point.point().ok()?.sub(inside);
                (point.w > 0.0).then(|| Vec4::from_point(Vec3::new(place.dot(e1), place.dot(e2), 0.0), point.w))
            })
            .collect::<Option<Vec<_>>>()?;
        arcs.extend(spans(&curve.knots, &moved, curve.degree)?);
    }
    let total = turn(&arcs)?;
    Some(once_round(total) && arcs.into_iter().all(|arc| turns(vec![arc], total, DEEPEST)))
}

fn turns(arc: Net, sense: f64, depth: usize) -> bool {
    let q = arc[0].len() - 1;
    let part = |pick: fn(Vec4) -> f64| {
        [Poly::new(0, q, |_, j| pick(arc[0][j])), Poly::new(0, q - 1, |_, j| q as f64 * (pick(arc[0][j + 1]) - pick(arc[0][j])))]
    };
    let (x, y) = (part(|c| c.x), part(|c| c.y));
    let [least, most] = x[0].times(&y[1]).plus(&y[0].times(&x[1]), -1.0).range();
    let (near, far) = if sense > 0.0 { (least, most) } else { (-most, -least) };
    near > MARGIN * far.abs() || depth > 0 && halved(&arc).into_iter().all(|half| turns(half, sense, depth - 1))
}

