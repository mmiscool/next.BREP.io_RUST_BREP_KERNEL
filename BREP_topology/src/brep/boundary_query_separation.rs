//! Whether two solids' boundaries stand apart, proved on their surfaces'
//! control points.
//!
//! Each face is cut into its Bezier patches. Positive weights keep a patch
//! inside the hull of its control points, so a direction along which two
//! hulls stand `d` apart proves the patches do. The pair with the least such
//! bound is split first; a patch wholly outside its face's trim is dropped; and
//! the middle of each patch looked at is read against the other solid, so a
//! crossing is found by a point, never by a bound.
use super::{nearest_boundary_point, refusal, trim_class};
use crate::{BrepSolid, FaceRecord, KernelRefusal, PointClass, PolygonClass, SolidClassifier, Vec3, Vec4};
use std::cmp::Ordering;
use std::collections::BinaryHeap;

/// Pairs looked at before the question is left open.
const PAIRS: usize = 60_000;
/// Middle points read against the other solid; past them only the bounds go on.
const READINGS: usize = 1_500;

/// What the boundaries of two solids were found to do.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Separation {
    /// They stand more than the distance asked apart everywhere.
    Apart,
    /// A point of one lies in, on or within the distance asked of the other.
    Meet,
    /// Neither was shown within the work allowed.
    Open,
}

/// Whether the boundaries of `a` and `b` stand more than `distance` apart,
/// with the least distance read on the way (infinite where none was).
/// `tolerance` (mm) is the trim band.
pub fn solid_separation(a: &BrepSolid, b: &BrepSolid, distance: f64, tolerance: f64) -> Result<(Separation, f64), KernelRefusal> {
    let mut nearest = f64::INFINITY;
    let (Some(mut first), Some(mut second)) = (Side::new(a, b, tolerance)?, Side::new(b, a, tolerance)?) else {
        return Ok((Separation::Open, nearest));
    };
    // The hulls' own rounding: a few operations on coordinates this large.
    let asked = distance + 64.0 * f64::EPSILON * first.reach().max(second.reach());
    let mut open = BinaryHeap::new();
    let whole = second.bounds();
    for i in 0..first.patches.len() {
        if box_gap(first.patches[i].bounds, whole) > asked {
            continue;
        }
        for j in 0..second.patches.len() {
            let gap = hull_gap(&first.patches[i], &second.patches[j], asked);
            if gap <= asked {
                open.push(Pair { gap, size: first.patches[i].size + second.patches[j].size, patches: [i, j] });
            }
        }
        if open.len() > PAIRS {
            return Ok((Separation::Open, nearest));
        }
    }
    let mut readings = 0;
    for _ in 0..PAIRS {
        let Some(Pair { patches: [i, j], .. }) = open.pop() else { return Ok((Separation::Apart, nearest)) };
        if first.outside(i, tolerance)? || second.outside(j, tolerance)? {
            continue;
        }
        for (side, index, other) in [(&mut first, i, b), (&mut second, j, a)] {
            let patch = &mut side.patches[index];
            if readings >= READINGS || std::mem::replace(&mut patch.read, true) {
                continue;
            }
            readings += 1;
            let face = side.faces[patch.face];
            let [u, v] = patch.middle();
            if trim_class(face, [u, v], tolerance)? == PolygonClass::Outside {
                continue;
            }
            let Ok(point) = face.surface.evaluate(u, v) else { continue };
            let class = side.other.classify(point).map_err(|error| refusal("separation_class", error))?;
            // A point on the other's boundary is measured below: the
            // classifier's band may be wider than the distance asked.
            if class.class == PointClass::In {
                return Ok((Separation::Meet, 0.0));
            }
            if let Some(foot) = nearest_boundary_point(other, point, tolerance)? {
                nearest = nearest.min(foot.distance);
                if foot.distance <= distance {
                    return Ok((Separation::Meet, nearest));
                }
            }
        }
        let pairs = if first.patches[i].size >= second.patches[j].size {
            first.split(i).map(|half| [half, j])
        } else {
            second.split(j).map(|half| [i, half])
        };
        for [i, j] in pairs {
            let gap = hull_gap(&first.patches[i], &second.patches[j], asked);
            if gap <= asked {
                open.push(Pair { gap, size: first.patches[i].size + second.patches[j].size, patches: [i, j] });
            }
        }
    }
    Ok((if open.is_empty() { Separation::Apart } else { Separation::Open }, nearest))
}

/// Two patches that may still stand too close, the least `gap` first and the
/// larger pair first where gaps tie: a crossing is met at its widest.
struct Pair {
    gap: f64,
    size: f64,
    patches: [usize; 2],
}

impl Ord for Pair {
    fn cmp(&self, other: &Self) -> Ordering {
        other.gap.total_cmp(&self.gap).then(self.size.total_cmp(&other.size)).then_with(|| other.patches.cmp(&self.patches))
    }
}
impl PartialOrd for Pair {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl PartialEq for Pair {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other) == Ordering::Equal
    }
}
impl Eq for Pair {}

/// One solid's boundary, cut into patches, and the other solid to read
/// points against.
struct Side<'a> {
    faces: Vec<&'a FaceRecord>,
    /// Each face's trim curves as Bezier rows in its parameters; `None` where
    /// they may not bound its trim there.
    rims: Vec<Option<Vec<Vec<Vec4>>>>,
    patches: Vec<Patch>,
    other: SolidClassifier<'a>,
}

/// A Bezier patch over `[u0, u1, v0, v1]` of a face's parameters.
struct Patch {
    face: usize,
    over: [f64; 4],
    /// Homogeneous control points, a row for each place in u.
    controls: Vec<Vec<Vec4>>,
    points: Vec<Vec3>,
    bounds: [Vec3; 2],
    size: f64,
    /// Twice the area of its corners' quadrilateral, along its normal.
    normal: Vec3,
    outside: Option<bool>,
    read: bool,
}

/// `t a + (1 - t) b`.
fn blend(a: Vec4, b: Vec4, t: f64) -> Vec4 {
    let mix = |a: f64, b: f64| t * a + (1.0 - t) * b;
    Vec4 { x: mix(a.x, b.x), y: mix(a.y, b.y), z: mix(a.z, b.z), w: mix(a.w, b.w) }
}

const ZERO: Vec4 = Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };

/// The two halves of a Bezier row, by de Casteljau's construction.
fn halves(row: &[Vec4]) -> [Vec<Vec4>; 2] {
    let (mut work, mut low, mut high) = (row.to_vec(), Vec::with_capacity(row.len()), Vec::with_capacity(row.len()));
    while let (Some(&start), Some(&end)) = (work.first(), work.last()) {
        low.push(start);
        high.push(end);
        work = work.windows(2).map(|pair| blend(pair[0], pair[1], 0.5)).collect();
    }
    high.reverse();
    [low, high]
}

fn transposed(rows: &[Vec<Vec4>]) -> Vec<Vec<Vec4>> {
    (0..rows[0].len()).map(|k| rows.iter().map(|row| row[k]).collect()).collect()
}

/// The distinct knots of a clamped curve's domain, one more than its spans.
fn breaks(knots: &[f64], degree: usize) -> Vec<f64> {
    let mut breaks = knots[degree..knots.len() - degree].to_vec();
    breaks.dedup();
    breaks
}

/// The least distance between two boxes.
fn box_gap(a: [Vec3; 2], b: [Vec3; 2]) -> f64 {
    let apart = |low_a: f64, high_a: f64, low_b: f64, high_b: f64| (low_b - high_a).max(low_a - high_b).max(0.0);
    Vec3::new(apart(a[0].x, a[1].x, b[0].x, b[1].x), apart(a[0].y, a[1].y, b[0].y, b[1].y), apart(a[0].z, a[1].z, b[0].z, b[1].z)).length()
}

/// A distance the hulls of two patches stand apart at least: between their
/// boxes, or, where that is not past `asked`, along the line of their middles
/// or either normal.
fn hull_gap(a: &Patch, b: &Patch, asked: f64) -> f64 {
    let mut gap = box_gap(a.bounds, b.bounds);
    let middle = |bounds: [Vec3; 2]| bounds[0].add(bounds[1]).scale(0.5);
    for direction in [middle(b.bounds).sub(middle(a.bounds)), a.normal, b.normal] {
        if gap > asked {
            break;
        }
        let Ok(n) = direction.normalized() else { continue };
        let reach = |points: &[Vec3]| {
            points.iter().map(|point| point.dot(n)).fold([f64::INFINITY, f64::NEG_INFINITY], |[low, high], x| [low.min(x), high.max(x)])
        };
        let ([low_a, high_a], [low_b, high_b]) = (reach(&a.points), reach(&b.points));
        gap = gap.max(low_b - high_a).max(low_a - high_b);
    }
    gap
}

impl Patch {
    /// `None` where a weight is not positive or a point not finite.
    fn new(face: usize, over: [f64; 4], controls: Vec<Vec<Vec4>>) -> Option<Self> {
        let mut points = Vec::with_capacity(controls.len() * controls[0].len());
        for control in controls.iter().flatten() {
            let point = Vec3::new(control.x / control.w, control.y / control.w, control.z / control.w);
            if !(control.w > 0.0 && control.w.is_finite() && point.length().is_finite()) {
                return None;
            }
            points.push(point);
        }
        let bounds = points.iter().fold([points[0]; 2], |[low, high], p| {
            [Vec3::new(low.x.min(p.x), low.y.min(p.y), low.z.min(p.z)), Vec3::new(high.x.max(p.x), high.y.max(p.y), high.z.max(p.z))]
        });
        let row = controls[0].len();
        let [a, b, c, d] = [points[0], points[row - 1], points[points.len() - row], points[points.len() - 1]];
        let (size, normal) = (bounds[1].sub(bounds[0]).length(), d.sub(a).cross(c.sub(b)));
        Some(Self { face, over, controls, points, bounds, size, normal, outside: None, read: false })
    }

    fn middle(&self) -> [f64; 2] {
        [0.5 * (self.over[0] + self.over[1]), 0.5 * (self.over[2] + self.over[3])]
    }
}

impl<'a> Side<'a> {
    /// `None` where a face's surface gives no hull to bound it by.
    fn new(solid: &'a BrepSolid, other: &'a BrepSolid, tolerance: f64) -> Result<Option<Self>, KernelRefusal> {
        let other = SolidClassifier::new(other, tolerance).map_err(|error| refusal("separation_class", error))?;
        let faces: Vec<&FaceRecord> = solid.shells.iter().flat_map(|shell| &shell.faces).collect();
        let mut patches = Vec::new();
        for (index, face) in faces.iter().enumerate() {
            match cut(index, face) {
                Some(cut) => patches.extend(cut),
                None => return Ok(None),
            }
        }
        let rims = faces.iter().map(|face| rim(face)).collect();
        Ok((!patches.is_empty()).then_some(Self { faces, rims, patches, other }))
    }

    fn bounds(&self) -> [Vec3; 2] {
        self.patches.iter().skip(1).fold(self.patches[0].bounds, |[low, high], patch| {
            let [l, h] = patch.bounds;
            [Vec3::new(low.x.min(l.x), low.y.min(l.y), low.z.min(l.z)), Vec3::new(high.x.max(h.x), high.y.max(h.y), high.z.max(h.z))]
        })
    }

    /// The largest coordinate.
    fn reach(&self) -> f64 {
        self.bounds().iter().map(|p| p.x.abs().max(p.y.abs()).max(p.z.abs())).fold(0.0, f64::max)
    }

    /// Whether the whole patch lies outside its face's trim: the trim's
    /// boundary stays clear of it and its middle is outside.
    fn outside(&mut self, index: usize, tolerance: f64) -> Result<bool, KernelRefusal> {
        let patch = &self.patches[index];
        if let Some(outside) = patch.outside {
            return Ok(outside);
        }
        let clear = self.rims[patch.face].as_ref().is_some_and(|rim| !rim.iter().any(|row| enters(row, patch.over, RIM_HALVINGS)));
        let outside = clear && trim_class(self.faces[patch.face], patch.middle(), tolerance)? == PolygonClass::Outside;
        self.patches[index].outside = Some(outside);
        Ok(outside)
    }

    /// The patch's halves across its longer way.
    fn split(&mut self, index: usize) -> [usize; 2] {
        let patch = &self.patches[index];
        let (rows, across) = (&patch.controls, transposed(&patch.controls));
        let run = |rows: &[Vec<Vec4>]| {
            let length = |row: &Vec<Vec4>| row.windows(2).map(|p| Vec3::new(p[1].x / p[1].w - p[0].x / p[0].w, p[1].y / p[1].w - p[0].y / p[0].w, p[1].z / p[1].w - p[0].z / p[0].w).length()).sum::<f64>();
            rows.iter().map(length).fold(0.0, f64::max)
        };
        let (face, [u0, u1, v0, v1], [u, v]) = (patch.face, patch.over, patch.middle());
        let along_u = run(&across) >= run(rows);
        let cut: Vec<[Vec<Vec4>; 2]> = if along_u { &across } else { rows }.iter().map(|row| halves(row)).collect();
        let half = |k: usize| {
            let rows: Vec<Vec<Vec4>> = cut.iter().map(|pair| pair[k].clone()).collect();
            if along_u { transposed(&rows) } else { rows }
        };
        let over = if along_u { [[u0, u, v0, v1], [u, u1, v0, v1]] } else { [[u0, u1, v0, v], [u0, u1, v, v1]] };
        let at = self.patches.len();
        let made = [0, 1].map(|k| Patch::new(face, over[k], half(k)).expect("the halves of a positive patch are positive"));
        self.patches.extend(made);
        [at, at + 1]
    }
}

/// A face's surface as Bezier patches.
fn cut(index: usize, face: &FaceRecord) -> Option<Vec<Patch>> {
    let surface = &face.surface;
    let (us, vs) = (breaks(&surface.knots_u, surface.degree_u), breaks(&surface.knots_v, surface.degree_v));
    let spans = |knots: &[f64], row: &[Vec4], degree: usize| crate::curve::bezier_decompose_raw(knots, row, degree, ZERO, blend);
    // By place in v, then by span in u.
    let columns: Vec<_> = transposed(&surface.control_points).iter().map(|column| spans(&surface.knots_u, column, surface.degree_u)).collect::<Option<_>>()?;
    let mut patches = Vec::new();
    for i in 0..columns[0].len() {
        let strip: Vec<Vec<Vec4>> = columns.iter().map(|column| column[i].clone()).collect();
        let rows: Vec<_> = transposed(&strip).iter().map(|row| spans(&surface.knots_v, row, surface.degree_v)).collect::<Option<_>>()?;
        for j in 0..rows[0].len() {
            let over = [*us.get(i)?, *us.get(i + 1)?, *vs.get(j)?, *vs.get(j + 1)?];
            patches.push(Patch::new(index, over, rows.iter().map(|row| row[j].clone()).collect())?);
        }
        if rows[0].len() + 1 != vs.len() {
            return None;
        }
    }
    (columns[0].len() + 1 == us.len()).then_some(patches)
}

/// Halvings of a trim curve that decide whether it enters a patch.
const RIM_HALVINGS: usize = 12;

/// Whether a trim curve may enter `over`: its hull does, and so does that of a
/// half of it, until the hull is small beside `over`.
fn enters(row: &[Vec4], over: [f64; 4], halvings: usize) -> bool {
    let mut held = [f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY];
    for control in row {
        let (u, v) = (control.x / control.w, control.y / control.w);
        held = [held[0].min(u), held[1].max(u), held[2].min(v), held[3].max(v)];
    }
    let [du, dv] = [over[1] - over[0], over[3] - over[2]];
    let (eu, ev) = (1e-9 * du, 1e-9 * dv);
    if held[0] > over[1] + eu || held[1] < over[0] - eu || held[2] > over[3] + ev || held[3] < over[2] - ev {
        return false;
    }
    let small = held[1] - held[0] <= 0.125 * du && held[3] - held[2] <= 0.125 * dv;
    halvings == 0 || small || halves(row).iter().any(|half| enters(half, over, halvings - 1))
}

/// A face's trim curves as Bezier rows. `None` where one leaves the surface's
/// own parameters, as a trim written a period over does, or has no hull.
fn rim(face: &FaceRecord) -> Option<Vec<Vec<Vec4>>> {
    let ([u0, u1], [v0, v1]) = (face.surface.domain_u().ok()?, face.surface.domain_v().ok()?);
    let (eu, ev) = (1e-9 * (u1 - u0), 1e-9 * (v1 - v0));
    let mut rows = Vec::new();
    for coedge in face.loops.iter().flat_map(|lp| &lp.coedges) {
        let curve = &coedge.pcurve;
        rows.extend(crate::curve::bezier_decompose_raw(&curve.knots, &curve.control_points, curve.degree, ZERO, blend)?);
    }
    let held = |control: &Vec4| {
        let (u, v) = (control.x / control.w, control.y / control.w);
        control.w > 0.0 && u >= u0 - eu && u <= u1 + eu && v >= v0 - ev && v <= v1 + ev
    };
    rows.iter().flatten().all(held).then_some(rows)
}
