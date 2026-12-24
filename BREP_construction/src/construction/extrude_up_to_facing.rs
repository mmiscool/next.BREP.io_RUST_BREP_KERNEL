//! Which way a face looks along a direction, shown for the whole face and not read at points of it.
//!
//! On a surface X/w the vector `G = w·Xu×Xv − wv·Xu×X − wu·X×Xv` is `w³·(Su × Sv)`: a polynomial,
//! so on a Bézier cell it lies in the hull of its Bernstein coefficients, and so does its part along
//! a direction. A cell the coefficients leave open is split until it is settled.
use super::{refuse, Standing};
use crate::curve::bezier_decompose_raw;
use crate::topology::FaceRecord;
use crate::{parameter_point_in_face, KernelRefusal, KernelStage, NurbsSurface, OrRefuse, PolygonClass, Vec2, Vec3, Vec4};
use std::collections::VecDeque;

/// Cells read on one face before it is given up.
const CELLS: usize = 60_000;
/// Rounding in the coefficients, as a part of the largest.
const ROUNDING: f64 = 1e-11;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Facing {
    /// The profile's own plane, at the start.
    Start,
    /// The direction runs along the face everywhere.
    Along,
    /// The face looks along the direction, nowhere against it.
    Ahead,
}

/// How `face` of the standing piece looks along the direction. Refuses a face that looks against it
/// anywhere inside its edges by more than the tolerance, and one for which that cannot be settled.
pub(super) fn facing(face: &FaceRecord, standing: &Standing) -> Result<Facing, KernelRefusal> {
    let Standing { start, along, tolerance, .. } = standing;
    let flat = |pole: &Vec4| (Vec3::new(pole.x / pole.w, pole.y / pole.w, pole.z / pole.w).sub(*start).dot(*along)).abs() <= *tolerance;
    if face.surface.control_points.iter().flatten().all(flat) {
        return Ok(Facing::Start);
    }
    let unsettled = || refuse("unsettled", "it cannot be shown that the prism meets an end face from the front all over".into());
    let behind = || refuse("behind", "the prism meets a face of the target from behind: part of the target stands in its way".into());
    // A face without an edge is a whole closed surface: some of it looks back.
    if face.loops.iter().all(|record| record.coedges.is_empty()) {
        return Err(behind());
    }
    let ahead = if face.same_sense { *along } else { along.scale(-1.0) };
    let arcs = trim_arcs(face).ok_or_else(unsettled)?;
    let mut cells: VecDeque<Cell> = cells(&face.surface, (0..arcs.len()).collect()).ok_or_else(unsettled)?.into();
    if cells.iter().all(|cell| cell.read(ahead).along()) {
        return Ok(Facing::Along);
    }
    let mut count = 0;
    while let Some(mut cell) = cells.pop_front() {
        count += 1;
        if count > CELLS {
            return Err(unsettled());
        }
        let reading = cell.read(ahead);
        if reading.settled(*tolerance) {
            continue;
        }
        cell.arcs.retain(|arc| enters(&arcs[*arc], &cell.u, &cell.v, 0));
        let middle = Vec2 { x: 0.5 * (cell.u[0] + cell.u[1]), y: 0.5 * (cell.v[0] + cell.v[1]) };
        let class = parameter_point_in_face(face, middle, 1e-9).or_refuse(KernelStage::Select, "extrudeUpToFace.facing")?;
        if cell.arcs.is_empty() && class == PolygonClass::Outside {
            continue;
        }
        if reading.most < 0.0 && class == PolygonClass::Inside {
            return Err(behind());
        }
        if beyond_the_edges(face, &cell, &reading, &arcs, *tolerance)? {
            continue;
        }
        // With no edge in it only the reading is open, so the cell is split across that alone.
        if cell.arcs.is_empty() {
            cells.extend(cell.halves(reading.turns_most_across_u));
        } else {
            cells.extend(cell.halves(true).into_iter().flat_map(|half| half.halves(false)));
        }
    }
    Ok(Facing::Ahead)
}

/// A Bézier cell of a surface: its poles, u row by u row, its box, and the trim arcs that may enter it.
struct Cell {
    poles: Vec<Vec<Vec4>>,
    u: [f64; 2],
    v: [f64; 2],
    arcs: Vec<usize>,
}

struct Reading {
    /// The bounds of the normal's part ahead, not normalised.
    least: f64,
    most: f64,
    /// Bounds of the normal's own length.
    longest: f64,
    shortest: f64,
    /// Across the cell's poles.
    diameter: f64,
    turns_most_across_u: bool,
    /// The part ahead is `level[0] + level[1]·s + level[2]·t` within `stray`, s and t running 0..1
    /// over the cell.
    level: [f64; 3],
    stray: f64,
}

impl Reading {
    fn along(&self) -> bool {
        self.least.abs().max(self.most.abs()) <= 1e-9 * self.longest
    }

    /// Nowhere against the direction, or folded back by no more than `tolerance`: a surface that
    /// leans back by the sine s over a length d comes back by s·d at most.
    fn settled(&self, tolerance: f64) -> bool {
        self.least >= -ROUNDING * self.longest || self.diameter <= tolerance || (self.shortest > 0.0 && -self.least * self.diameter <= tolerance * self.shortest)
    }
}

fn blend(a: Vec4, b: Vec4, t: f64) -> Vec4 {
    let mix = |a: f64, b: f64| t * a + (1.0 - t) * b;
    Vec4 { x: mix(a.x, b.x), y: mix(a.y, b.y), z: mix(a.z, b.z), w: mix(a.w, b.w) }
}

const ZERO: Vec4 = Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };

fn spans(knots: &[f64]) -> Vec<[f64; 2]> {
    knots.windows(2).filter(|pair| pair[1] > pair[0]).map(|pair| [pair[0], pair[1]]).collect()
}

fn transposed(net: &[Vec<Vec4>]) -> Vec<Vec<Vec4>> {
    (0..net[0].len()).map(|j| net.iter().map(|row| row[j]).collect()).collect()
}

/// The Bézier cells of `surface`; none if its knots are not clamped or a weight is not positive.
fn cells(surface: &NurbsSurface, arcs: Vec<usize>) -> Option<Vec<Cell>> {
    if surface.control_points.iter().flatten().any(|pole| !(pole.w > 0.0)) {
        return None;
    }
    let split = |lines: &[Vec<Vec4>], knots: &[f64], degree: usize| -> Option<Vec<Vec<Vec<Vec4>>>> {
        // by line then span, turned to span then line
        let by_line = lines.iter().map(|line| bezier_decompose_raw(knots, line, degree, ZERO, blend)).collect::<Option<Vec<_>>>()?;
        Some((0..by_line[0].len()).map(|span| by_line.iter().map(|line| line[span].clone()).collect()).collect())
    };
    let mut cells = Vec::new();
    let across_v = split(&surface.control_points, &surface.knots_v, surface.degree_v)?;
    let (spans_u, spans_v) = (spans(&surface.knots_u), spans(&surface.knots_v));
    if across_v.len() != spans_v.len() {
        return None;
    }
    for (strip, v) in across_v.iter().zip(&spans_v) {
        let across_u = split(&transposed(strip), &surface.knots_u, surface.degree_u)?;
        if across_u.len() != spans_u.len() {
            return None;
        }
        cells.extend(across_u.iter().zip(&spans_u).map(|(net, u)| Cell { poles: transposed(net), u: *u, v: *v, arcs: arcs.clone() }));
    }
    Some(cells)
}

fn binomials(n: usize) -> Vec<f64> {
    (0..=n).scan(1.0, |value, k| {
        let here = *value;
        *value = here * (n - k) as f64 / (k + 1) as f64;
        Some(here)
    }).collect()
}

/// A Bézier curve cut in two at its middle.
fn halved(poles: &[Vec4]) -> [Vec<Vec4>; 2] {
    let (mut row, mut left, mut right) = (poles.to_vec(), Vec::new(), Vec::new());
    while let (Some(first), Some(last)) = (row.first(), row.last()) {
        left.push(*first);
        right.push(*last);
        row = row.windows(2).map(|pair| blend(pair[0], pair[1], 0.5)).collect();
    }
    right.reverse();
    [left, right]
}

impl Cell {
    fn halves(&self, across_u: bool) -> [Cell; 2] {
        let lines = if across_u { transposed(&self.poles) } else { self.poles.clone() };
        let cut: Vec<[Vec<Vec4>; 2]> = lines.iter().map(|line| halved(line)).collect();
        [0, 1].map(|side| {
            let net: Vec<Vec<Vec4>> = cut.iter().map(|halves| halves[side].clone()).collect();
            let half = |[a, b]: [f64; 2]| if side == 0 { [a, 0.5 * (a + b)] } else { [0.5 * (a + b), b] };
            let (u, v) = if across_u { (half(self.u), self.v) } else { (self.u, half(self.v)) };
            Cell { poles: if across_u { transposed(&net) } else { net }, u, v, arcs: self.arcs.clone() }
        })
    }

    fn read(&self, ahead: Vec3) -> Reading {
        let (p, q) = (self.poles.len() - 1, self.poles[0].len() - 1);
        let first = self.poles[0][0];
        let origin = Vec3::new(first.x / first.w, first.y / first.w, first.z / first.w);
        // Read from one of the cell's own points, so that its place in space costs no digits.
        let net: Vec<Vec<(Vec3, f64)>> =
            self.poles.iter().map(|row| row.iter().map(|pole| (Vec3::new(pole.x, pole.y, pole.z).sub(origin.scale(pole.w)), pole.w)).collect()).collect();
        let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for (x, w) in net.iter().flatten() {
            for (axis, value) in [x.x / w, x.y / w, x.z / w].into_iter().enumerate() {
                low[axis] = low[axis].min(value);
                high[axis] = high[axis].max(value);
            }
        }
        let diameter = Vec3::new(high[0] - low[0], high[1] - low[1], high[2] - low[2]).length();
        let less = |a: (Vec3, f64), b: (Vec3, f64)| (a.0.sub(b.0), a.1 - b.1);
        let (bp, bq, bp1, bq1) = (binomials(p), binomials(q), binomials(p - 1), binomials(q - 1));
        let (rows, columns) = (3 * p, 3 * q);
        let mut normal = vec![Vec3::default(); rows * columns];
        for i in 0..p {
            for j in 0..=q {
                let (xu, wu) = less(net[i + 1][j], net[i][j]);
                for k in 0..=p {
                    for l in 0..q {
                        let (xv, wv) = less(net[k][l + 1], net[k][l]);
                        let turn = xu.cross(xv);
                        let part = bp1[i] * bq[j] * bp[k] * bq1[l];
                        for m in 0..=p {
                            for n in 0..=q {
                                let (x, w) = net[m][n];
                                let term = turn.scale(w).sub(xu.cross(x).scale(wv)).sub(x.cross(xv).scale(wu));
                                let at = &mut normal[(i + k + m) * columns + j + l + n];
                                *at = at.add(term.scale(part * bp[m] * bq[n]));
                            }
                        }
                    }
                }
            }
        }
        let (whole_u, whole_v) = (binomials(rows - 1), binomials(columns - 1));
        for (index, at) in normal.iter_mut().enumerate() {
            *at = at.scale(1.0 / (whole_u[index / columns] * whole_v[index % columns]));
        }
        let parts: Vec<f64> = normal.iter().map(|at| at.dot(ahead)).collect();
        let mean = normal.iter().fold(Vec3::default(), |sum, at| sum.add(*at)).normalized().unwrap_or_default();
        let step = |by: usize, inside: &dyn Fn(usize) -> bool| (0..parts.len()).filter(|at| inside(*at)).map(|at| (parts[at + by] - parts[at]).abs()).fold(0.0, f64::max);
        let (over_u, over_v) = (step(columns, &|at| at + columns < parts.len()), step(1, &|at| (at + 1) % columns != 0));
        let corner = |i: usize, j: usize| parts[i * (rows - 1) * columns + j * (columns - 1)];
        let over_s = 0.5 * (corner(1, 0) - corner(0, 0) + corner(1, 1) - corner(0, 1));
        let over_t = 0.5 * (corner(0, 1) - corner(0, 0) + corner(1, 1) - corner(1, 0));
        // A level function has its own values at the evenly spaced places as coefficients.
        let place = |at: usize, count: usize| if count > 1 { at as f64 / (count - 1) as f64 } else { 0.5 };
        let rest = parts.iter().enumerate().map(|(at, part)| part - over_s * place(at / columns, rows) - over_t * place(at % columns, columns));
        let (low, high) = rest.fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), value| (low.min(value), high.max(value)));
        Reading {
            level: [0.5 * (low + high), over_s, over_t],
            stray: 0.5 * (high - low),
            least: parts.iter().copied().fold(f64::INFINITY, f64::min),
            most: parts.iter().copied().fold(f64::NEG_INFINITY, f64::max),
            longest: normal.iter().map(|at| at.length()).fold(0.0, f64::max),
            shortest: normal.iter().map(|at| at.dot(mean)).fold(f64::INFINITY, f64::min),
            diameter,
            turns_most_across_u: over_u * rows as f64 >= over_v * columns as f64,
        }
    }
}

/// The face's trims as Bézier arcs in its parameters, and again a period over where one runs past
/// the surface's own span.
fn trim_arcs(face: &FaceRecord) -> Option<Vec<Vec<Vec4>>> {
    let span = |knots: &[f64]| [knots[0], knots[knots.len() - 1]];
    let (u, v) = (span(&face.surface.knots_u), span(&face.surface.knots_v));
    let mut arcs = Vec::new();
    for coedge in face.loops.iter().flat_map(|record| &record.coedges) {
        let curve = &coedge.pcurve;
        if curve.control_points.iter().any(|pole| !(pole.w > 0.0)) {
            return None;
        }
        for arc in bezier_decompose_raw(&curve.knots, &curve.control_points, curve.degree, ZERO, blend)? {
            let ([u0, v0], [u1, v1]) = extent(&arc);
            let shifts = |low: f64, high: f64, [a, b]: [f64; 2]| {
                let past = 1e-9 * (b - a);
                let mut shifts = vec![0.0];
                shifts.extend((low < a - past).then_some(b - a));
                shifts.extend((high > b + past).then_some(a - b));
                shifts
            };
            for du in shifts(u0, u1, u) {
                for dv in shifts(v0, v1, v) {
                    arcs.push(arc.iter().map(|pole| Vec4 { x: pole.x + du * pole.w, y: pole.y + dv * pole.w, ..*pole }).collect());
                }
            }
        }
    }
    Some(arcs)
}

/// Whether all of `cell` that leans back by more than the tolerance lies outside the face's edges.
///
/// It lies where a level function is under a bar: a convex part of the cell. No edge enters that
/// part, so all of it is on the side of the edges that one point of it is on.
fn beyond_the_edges(face: &FaceRecord, cell: &Cell, reading: &Reading, arcs: &[Vec<Vec4>], tolerance: f64) -> Result<bool, KernelRefusal> {
    if !(reading.shortest > 0.0) {
        return Ok(false);
    }
    let [base, over_s, over_t] = reading.level;
    let bar = reading.stray - tolerance * reading.shortest / reading.diameter;
    let (lowest, highest) = (base + over_s.min(0.0) + over_t.min(0.0), base + over_s.max(0.0) + over_t.max(0.0));
    if lowest >= bar {
        return Ok(true);
    }
    let ([u0, u1], [v0, v1]) = (cell.u, cell.v);
    let level = |pole: &Vec4| base + over_s * (pole.x / pole.w - u0) / (u1 - u0) + over_t * (pole.y / pole.w - v0) / (v1 - v0);
    if !cell.arcs.iter().all(|arc| stays_over(&arcs[*arc], &cell.u, &cell.v, &|pole| level(pole) >= bar, 0)) {
        return Ok(false);
    }
    // Half way from the lowest corner to where the way to the highest one leaves that part.
    let way = 0.5 * ((bar - lowest) / (highest - lowest)).min(1.0);
    let along = |over: f64, [a, b]: [f64; 2]| if over > 0.0 { a + way * (b - a) } else { b - way * (b - a) };
    let point = Vec2 { x: along(over_s, cell.u), y: along(over_t, cell.v) };
    Ok(parameter_point_in_face(face, point, 1e-9).or_refuse(KernelStage::Select, "extrudeUpToFace.facing")? == PolygonClass::Outside)
}

/// Whether `arc` is `over` the bar wherever it is in the box, by the hulls of its pieces.
fn stays_over(arc: &[Vec4], u: &[f64; 2], v: &[f64; 2], over: &dyn Fn(&Vec4) -> bool, depth: usize) -> bool {
    arc.iter().all(over) || !enters(arc, u, v, 0) || (depth < 12 && halved(arc).iter().all(|half| stays_over(half, u, v, over, depth + 1)))
}

fn extent(arc: &[Vec4]) -> ([f64; 2], [f64; 2]) {
    arc.iter().fold(([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]), |(low, high), pole| {
        let (x, y) = (pole.x / pole.w, pole.y / pole.w);
        ([low[0].min(x), low[1].min(y)], [high[0].max(x), high[1].max(y)])
    })
}

/// Whether `arc` may enter the box, an arc along the box's side not counted.
fn enters(arc: &[Vec4], u: &[f64; 2], v: &[f64; 2], depth: usize) -> bool {
    let (low, high) = extent(arc);
    let (mut apart, mut small) = (false, true);
    for (axis, [a, b]) in [*u, *v].into_iter().enumerate() {
        let side = 1e-7 * (b - a);
        apart |= high[axis] <= a + side || low[axis] >= b - side;
        small &= high[axis] - low[axis] <= 0.25 * (b - a);
    }
    if apart {
        return false;
    }
    if small || depth == 40 {
        return true;
    }
    halved(arc).iter().any(|half| enters(half, u, v, depth + 1))
}
