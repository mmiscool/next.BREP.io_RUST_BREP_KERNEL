//! Tensor-grid display lane for a single iso-parametric NURBS rectangle.
//!
//! Knot-span second partials choose the grid spacing; midpoint/centroid chord
//! and normal-turn checks certify the emitted triangles. The grid ends INSIDE
//! the trim. Four monotone strips join it to the original shared edge samples,
//! consuming each boundary segment exactly once without inserting stations.
//! No station seeding, ear clipping or Lawson flips are needed. Failure of any
//! shape, sample or tolerance check declines atomically to the existing path.
//!
//! The grid is sized to nine tenths of the chord from sampled curvature; a
//! candidate that still misses an interior check grows by the measured
//! overshoot, not by a whole bisection, so a diagonal 0.15 % over the bar
//! costs a tenth more lines rather than four times the triangles.
pub use super::*;
use crate::env_read::Mode;
use brep_geometry::{PartialConeTorus, PartialConeTorusKind};
use rustc_hash::FxHashSet;
use std::cell::Cell;

const RECTANGLE_DEFAULT: bool = true;
const MAX_LINES: usize = 512;
const MAX_VERTICES: usize = 100_000;
/// The grid is sized to this fraction of the chord: the curvature estimate is
/// read at nine samples per span pair, and a curvature between the samples
/// must still leave the candidate inside the bar. A convex rim fillet sized
/// at the bar itself missed by 0.15 % on one diagonal.
const SAG_SIZING_FRACTION: f64 = 0.9;
/// A failed interior check lengthens the grid by the measured overshoot
/// (sag scales as the inverse square of the count), at least by this factor
/// so every pass makes progress, at most by two (the old bisection).
const MIN_REFINE_FACTOR: f64 = 1.1;

pub(super) fn sparse_rectangle_mode() -> Mode {
    crate::mode_switch!("BREP_TESS_SPARSE_RECTANGLE", false)
}

pub(super) fn sparse_rectangle_eligible(face: &FaceRecord) -> bool {
    !super::scan_mesh::active()
        && angular_tol() >= 20.0_f64.to_radians()
        && face.loops.len() == 1
        && face.loops[0].coedges.len() == 4
        && face.surface.analytic().is_none()
        && face.surface.control_points.iter().flatten().all(|point| point.w == 1.0)
}
thread_local! {
    static RECTANGLE_OVERRIDE: Cell<Option<bool>> = const { Cell::new(None) };
}
fn enabled() -> bool {
    RECTANGLE_OVERRIDE.with(|s| s.get()).unwrap_or_else(|| {
        #[cfg(not(target_arch = "wasm32"))]
        {
            brep_geometry::env_read::var("BREP_TESS_NURBS_RECTANGLE")
                .map_or(RECTANGLE_DEFAULT, |v| v == "1" || v == "on")
        }
        #[cfg(target_arch = "wasm32")]
        {
            RECTANGLE_DEFAULT
        }
    })
}

/// The fewest grid cells a knot span gets in each direction before its curvature asks for more. One: the
/// curvature is read at nine samples in every span pair (so a single-span inflection is seen) and every
/// emitted triangle is checked against the chord and normal-turn bars below, so a floor adds triangles
/// without making the mesh any more certain. Three (the old floor) gave a densely knotted fitted face 18
/// triangles a span whatever its chord. `BREP_TESS_SPAN_FLOOR=<n>` sets it (3 restores the old grids).
const SPAN_FLOOR_DEFAULT: usize = 1;
fn span_floor() -> usize {
    #[cfg(not(target_arch = "wasm32"))]
    {
        brep_geometry::env_read::var("BREP_TESS_SPAN_FLOOR")
            .ok()
            .and_then(|v| v.parse::<usize>().ok())
            .filter(|&n| n >= 1)
            .unwrap_or(SPAN_FLOOR_DEFAULT)
    }
    #[cfg(target_arch = "wasm32")]
    {
        SPAN_FLOOR_DEFAULT
    }
}

fn supported_carrier(face: &FaceRecord) -> bool {
    match face.surface.analytic() {
        None => true,
        Some(crate::AnalyticSurface::Revolution { generatrix, .. }) => generatrix.degree > 1,
        _ => false,
    }
}

/// Shared sampling must see single-span inflections before either seam mate
/// consumes the chain. Only candidate NURBS rectangles request this guard;
/// the established road and primitive fixtures retain their samples.
pub(super) fn rectangle_edge_guard(face: &FaceRecord) -> bool {
    if !enabled()
        || !supported_carrier(face)
        || face.loops.len() != 1
        || face.loops[0].coedges.len() != 4
    {
        return false;
    }
    face.loops[0].coedges.iter().all(|c| {
        let Ok([t0, t1]) = c.pcurve.domain() else {
            return false;
        };
        let (Ok(a), Ok(b)) = (c.pcurve.evaluate(t0), c.pcurve.evaluate(t1)) else {
            return false;
        };
        let eps = 1e-12 * (a.x - b.x).abs().max((a.y - b.y).abs());
        let fixed = if (a.x - b.x).abs() <= eps {
            0
        } else if (a.y - b.y).abs() <= eps {
            1
        } else {
            return false;
        };
        c.pcurve.control_points.iter().all(|p| {
            p.w.is_finite()
                && p.w > 0.
                && if fixed == 0 {
                    (p.x / p.w - a.x).abs() <= eps
                } else {
                    (p.y / p.w - a.y).abs() <= eps
                }
        })
    })
}

fn decline(face_id: u32, reason: &str) -> Result<bool, String> {
    if brep_geometry::env_read::var("BREP_DEBUG_TESS_DISPATCH").is_ok() {
        eprintln!("[nurbs-rectangle] face {face_id}: declined: {reason}");
    }
    tess_profile(|p| p.rectangle_declines += 1);
    Ok(false)
}

/// Ordered boundary sides, CCW in the rectangle's UV domain. Positive rational
/// pcurve controls must all lie on their iso line; checking just the endpoints
/// would admit a bowed trim and fill material outside it.
fn rectangle_sides(
    face: &FaceRecord,
    samples: &HashMap<u64, EdgeSamples>,
    chord: f64,
    sector: Option<&SectorRectangle>,
) -> Result<Option<([f64; 4], [Vec<FaceVertex>; 4])>, String> {
    let mut sides: [Vec<FaceVertex>; 4] = std::array::from_fn(|_| Vec::new());
    let mut ends = Vec::new();
    for c in &face.loops[0].coedges {
        let [t0, t1] = c.pcurve.domain()?;
        let a = c.pcurve.evaluate(t0)?;
        let b = c.pcurve.evaluate(t1)?;
        ends.extend([[a.x, a.y], [b.x, b.y]]);
    }
    let bounds = ends.iter().fold(
        [
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ],
        |mut b, p| {
            b[0] = b[0].min(p[0]);
            b[1] = b[1].max(p[0]);
            b[2] = b[2].min(p[1]);
            b[3] = b[3].max(p[1]);
            b
        },
    );
    let [u0, u1, v0, v1] = bounds;
    if !(u1 > u0 && v1 > v0) {
        return Ok(None);
    }
    let domain_u = KnotVector::new(face.surface.knots_u.clone(), face.surface.degree_u)?.domain();
    let domain_v = KnotVector::new(face.surface.knots_v.clone(), face.surface.degree_v)?.domain();
    if u0 < domain_u[0] || u1 > domain_u[1] || v0 < domain_v[0] || v1 > domain_v[1] {
        return Ok(None);
    }
    let corners = [[u0, v0], [u1, v0], [u1, v1], [u0, v1]];
    let eps = [1e-12 * (u1 - u0), 1e-12 * (v1 - v0)];
    let near =
        |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).abs() <= eps[0] && (a[1] - b[1]).abs() <= eps[1];
    for c in &face.loops[0].coedges {
        let [t0, t1] = c.pcurve.domain()?;
        let a = c.pcurve.evaluate(t0)?;
        let b = c.pcurve.evaluate(t1)?;
        let Some(side) = (0..4).find(|&i| {
            (near([a.x, a.y], corners[i]) && near([b.x, b.y], corners[(i + 1) % 4]))
                || (near([b.x, b.y], corners[i]) && near([a.x, a.y], corners[(i + 1) % 4]))
        }) else {
            return Ok(None);
        };
        if !sides[side].is_empty() {
            return Ok(None);
        }
        let varying = if side % 2 == 0 { 0 } else { 1 };
        let fixed = 1 - varying;
        for cp in &c.pcurve.control_points {
            if !cp.w.is_finite() || cp.w <= 0. {
                return Ok(None);
            }
            let q = [cp.x / cp.w, cp.y / cp.w];
            if (q[fixed] - corners[side][fixed]).abs() > eps[fixed]
                || q[varying]
                    < corners[side][varying].min(corners[(side + 1) % 4][varying]) - eps[varying]
                || q[varying]
                    > corners[side][varying].max(corners[(side + 1) % 4][varying]) + eps[varying]
            {
                return Ok(None);
            }
        }
        let Some(edge) = samples.get(&c.edge_id) else {
            return Ok(None);
        };
        if edge.fractions.len() < 2
            || edge.positions.len() != edge.fractions.len()
            || edge.worst_sag > chord
        {
            return Ok(None);
        }
        for (&f, &position) in edge.fractions.iter().zip(&edge.positions) {
            let f = if c.forward { f } else { 1. - f };
            let uv = c.pcurve.evaluate(t0 + f * (t1 - t0))?;
            let mut uv = [uv.x, uv.y];
            if let Some(sector) = sector.filter(|_| f > 0.0 && f < 1.0) {
                let lo = corners[side][varying].min(corners[(side + 1) % 4][varying]);
                let hi = corners[side][varying].max(corners[(side + 1) % 4][varying]);
                uv[varying] = sector.station_from_point(
                    varying, uv[varying], position, [domain_u, domain_v][varying],
                ).clamp(lo, hi);
                uv[fixed] = corners[side][fixed];
            }
            if ![position.x, position.y, position.z]
                .iter()
                .all(|x| x.is_finite())
                || !f.is_finite()
                || !uv.iter().all(|x| x.is_finite())
                || face.surface.evaluate(uv[0], uv[1])?.sub(position).length() > chord * 1e-5
            {
                return Ok(None);
            }
            sides[side].push(FaceVertex { uv, position });
        }
        let sign = if side < 2 { 1. } else { -1. };
        // Reverse the supplied chain as a whole when needed. Sorting it would
        // silently change the shared segments of a backtracking iso trim.
        if near(sides[side][0].uv, corners[(side + 1) % 4]) {
            sides[side].reverse();
        }
        if !near(sides[side][0].uv, corners[side])
            || !near(sides[side].last().unwrap().uv, corners[(side + 1) % 4])
            || sides[side].windows(2).any(|p| {
                sign * (p[1].uv[varying] - p[0].uv[varying]) <= 0.
                    || p[1].position.sub(p[0].position).length() == 0.
            })
        {
            return Ok(None);
        }
    }
    // The endpoints are the shared topological vertices, not independently
    // evaluated surface corners. Require exact agreement around the loop.
    for i in 0..4 {
        let a = sides[i].last().unwrap().position;
        let b = sides[(i + 1) % 4][0].position;
        if [a.x.to_bits(), a.y.to_bits(), a.z.to_bits()]
            != [b.x.to_bits(), b.y.to_bits(), b.z.to_bits()]
        {
            return Ok(None);
        }
    }
    Ok(Some((bounds, sides)))
}

fn knot_lines(knots: &[f64], lo: f64, hi: f64) -> Vec<f64> {
    let mut lines = vec![lo];
    lines.extend(knots.iter().copied().filter(|&x| x > lo && x < hi));
    lines.push(hi);
    lines.dedup_by(|a, b| *a == *b);
    lines
}

/// Sample each knot span separately so an inflected multi-span carrier cannot
/// disappear at the whole-domain midpoint. Each direction is sized at the
/// whole chord from the component of its second partial square to its own
/// tangent: the deflection an edge midpoint shows from its chord, which a
/// rational parametrization's tangential acceleration never adds to. The
/// cell diagonal the grid triangulates is then read with its mixed term and
/// its normal turn, and a cell that would exceed either bar lengthens both
/// its counts by the factor that brings it to the bar. The promoted lane
/// allocated a quarter chord to each pure partial and half to the mixed one
/// from the full second-derivative lengths, which gridded a concave fillet
/// band 489 x 70 (66 806 triangles, mean sag chord/11) where the generic
/// road emits 21 314 at the bar; this estimate reads 262 x 51 (26 054).
/// The bounds are estimates, not interval proofs; emitted triangles are
/// checked independently below, and a failed check refines or declines.
struct CurvatureGrid {
    us: Vec<f64>,
    vs: Vec<f64>,
    concentrated: bool,
}

fn curvature_grid(
    face: &FaceRecord,
    bounds: [f64; 4],
    chord: f64,
    inspect_density: bool,
) -> Result<Option<CurvatureGrid>, String> {
    let [u0, u1, v0, v1] = bounds;
    let us = knot_lines(&face.surface.knots_u, u0, u1);
    let vs = knot_lines(&face.surface.knots_v, v0, v1);
    let floor = span_floor();
    let mut nu = vec![floor; us.len() - 1];
    let mut nv = vec![floor; vs.len() - 1];
    let perp = |x: Vec3, t: Vec3| -> Vec3 {
        let tt = t.length_squared();
        if tt > 0. {
            x.sub(t.scale(x.dot(t) / tt))
        } else {
            x
        }
    };
    for (i, u) in us.windows(2).enumerate() {
        for (j, v) in vs.windows(2).enumerate() {
            let du = u[1] - u[0];
            let dv = v[1] - v[0];
            for a in [0.0, 0.5, 1.0] {
                for b in [0.0, 0.5, 1.0] {
                    // Evaluate endpoints just inside this span (one-sided at knots).
                    let a: f64 = a;
                    let b: f64 = b;
                    let d = face.surface.derivatives_small(
                        u[0] + a.clamp(1e-8, 1. - 1e-8) * du,
                        v[0] + b.clamp(1e-8, 1. - 1e-8) * dv,
                        2,
                    )?;
                    let cross = d[1][0].cross(d[0][1]);
                    let length = cross.length();
                    if !length.is_finite() || length <= 1e-14 {
                        return Ok(None);
                    }
                    let normal = cross.scale(1. / length);
                    let normal_rate =
                        |x: Vec3| x.sub(normal.scale(x.dot(normal))).length() / length;
                    let turn_u = normal_rate(d[2][0].cross(d[0][1]).add(d[1][0].cross(d[1][1])));
                    let turn_v = normal_rate(d[1][1].cross(d[0][1]).add(d[1][0].cross(d[0][2])));
                    let su = perp(d[2][0], d[1][0]).length();
                    let sv = perp(d[0][2], d[0][1]).length();
                    let count = |width: f64, second: f64, turn: f64| {
                        (width * (second / (8. * chord * SAG_SIZING_FRACTION)).sqrt())
                            .max(width * turn / (angular_tol() * SAG_SIZING_FRACTION))
                            .ceil() as usize
                    };
                    nu[i] = nu[i].max(count(du, su, turn_u));
                    nv[j] = nv[j].max(count(dv, sv, turn_v));
                }
            }
        }
    }
    {
        // The cell diagonal the grid triangulates runs from (u, v) to
        // (u + du, v + dv): its midpoint deflection is the second derivative
        // along it, square to its tangent, over eight; its normal turn is the
        // rate along it. Lengthen both counts of a cell that exceeds either
        // bar by the factor that brings it to the bar (sag scales as the
        // inverse square of the count, the turn as the inverse); repeat
        // until every sampled cell holds, since a count serves every cell of
        // its span.
        for _ in 0..6 {
            let mut grew = false;
            for (i, u) in us.windows(2).enumerate() {
                for (j, v) in vs.windows(2).enumerate() {
                    let cu = (u[1] - u[0]) / nu[i] as f64;
                    let cv = (v[1] - v[0]) / nv[j] as f64;
                    let mut worst = 1.0_f64;
                    for a in [0.0, 0.5, 1.0] {
                        for b in [0.0, 0.5, 1.0] {
                            let a: f64 = a;
                            let b: f64 = b;
                            let d = face.surface.derivatives_small(
                                u[0] + a.clamp(1e-8, 1. - 1e-8) * (u[1] - u[0]),
                                v[0] + b.clamp(1e-8, 1. - 1e-8) * (v[1] - v[0]),
                                2,
                            )?;
                            let tangent = d[1][0].scale(cu).add(d[0][1].scale(cv));
                            let second = d[2][0]
                                .scale(cu * cu)
                                .add(d[1][1].scale(2. * cu * cv))
                                .add(d[0][2].scale(cv * cv));
                            let sag = perp(second, tangent).length() / 8.;
                            let cross = d[1][0].cross(d[0][1]);
                            let length = cross.length();
                            let normal = cross.scale(1. / length);
                            let rate = |x: Vec3| x.sub(normal.scale(x.dot(normal))).length() / length;
                            let turn = rate(
                                d[2][0].cross(d[0][1]).add(d[1][0].cross(d[1][1])).scale(cu).add(
                                    d[1][1].cross(d[0][1]).add(d[1][0].cross(d[0][2])).scale(cv),
                                ),
                            );
                            worst = worst
                                .max((sag / (chord * SAG_SIZING_FRACTION)).sqrt())
                                .max(turn / (angular_tol() * SAG_SIZING_FRACTION));
                        }
                    }
                    if worst > 1.0 {
                        nu[i] = (nu[i] as f64 * worst).ceil() as usize;
                        nv[j] = (nv[j] as f64 * worst).ceil() as usize;
                        grew = true;
                    }
                }
            }
            if !grew {
                break;
            }
        }
    }
    // The grid ends inside the trim, so each direction needs one interior line at least: a direction
    // that is a single span of one cell has none, and takes two cells.
    for counts in [&mut nu, &mut nv] {
        if counts.iter().sum::<usize>() < 2 {
            counts[0] = 2;
        }
    }
    let expand = |spans: &[f64], counts: &[usize]| -> Option<Vec<f64>> {
        if counts.iter().any(|&n| n >= MAX_LINES) || counts.iter().sum::<usize>() >= MAX_LINES {
            return None;
        }
        let mut lines = Vec::new();
        for (p, &n) in spans.windows(2).zip(counts) {
            for k in 0..n {
                lines.push(p[0] + (p[1] - p[0]) * k as f64 / n as f64);
            }
        }
        lines.push(*spans.last().unwrap());
        Some(lines)
    };
    Ok(expand(&us, &nu).zip(expand(&vs, &nv)).map(|(us, vs)| {
        let concentrated = |counts: &[usize], lines: usize| {
            counts.iter().any(|&n| n >= 32 && 4 * n >= 3 * (lines - 1))
        };
        let concentrated = inspect_density
            && (concentrated(&nu, us.len()) || concentrated(&nv, vs.len()));
        CurvatureGrid { us, vs, concentrated }
    }))
}

/// A monotone triangulation of the strip between two station chains. Each
/// chain is in the same direction; `outer` walks CCW around the rectangle.
/// Prefer the shorter next 3D diagonal so a coarse boundary interval fans to
/// nearby interior stations, rather than keeping its corner until the next
/// boundary parameter and making an unnecessarily long curved diagonal.
fn strip(
    outer: &[usize],
    inner: &[usize],
    vertices: &[FaceVertex],
    triangles: &mut Vec<[usize; 3]>,
    varying: Option<usize>,
) {
    let distance = |a: usize, b: usize| {
        if let Some(axis) = varying {
            (vertices[a].uv[axis] - vertices[b].uv[axis]).abs()
        } else {
            vertices[a].position.sub(vertices[b].position).length_squared()
        }
    };
    let (mut i, mut j) = (0, 0);
    while i + 1 < outer.len() || j + 1 < inner.len() {
        if j + 1 == inner.len()
            || (i + 1 < outer.len()
                && distance(outer[i + 1], inner[j]) <= distance(outer[i], inner[j + 1]))
        {
            triangles.push([outer[i], outer[i + 1], inner[j]]);
            i += 1;
        } else {
            triangles.push([outer[i], inner[j + 1], inner[j]]);
            j += 1;
        }
    }
}

fn rectangle_boundary(sides: &[Vec<FaceVertex>; 4]) -> (Vec<FaceVertex>, [Vec<usize>; 4]) {
    let mut vertices = Vec::new();
    let mut boundary: [Vec<usize>; 4] = std::array::from_fn(|_| Vec::new());
    // Share each corner between its two strips; retain every original segment.
    let starts: [usize; 4] = std::array::from_fn(|i| sides[..i].iter().map(|s| s.len() - 1).sum());
    for i in 0..4 {
        for p in &sides[i][..sides[i].len() - 1] {
            boundary[i].push(vertices.len());
            vertices.push(*p);
        }
        boundary[i].push(starts[(i + 1) % 4]);
    }
    (vertices, boundary)
}

fn build_grid(
    face: &FaceRecord,
    sides: &[Vec<FaceVertex>; 4],
    us: &[f64],
    vs: &[f64],
    directional_strips: bool,
) -> Result<(Vec<FaceVertex>, Vec<[usize; 3]>, usize), String> {
    let (mut vertices, boundary) = rectangle_boundary(sides);
    let boundary_count = vertices.len();
    let nu = us.len() - 2;
    let nv = vs.len() - 2;
    for &v in &vs[1..vs.len() - 1] {
        for &u in &us[1..us.len() - 1] {
            vertices.push(FaceVertex {
                uv: [u, v],
                position: face.surface.evaluate(u, v)?,
            });
        }
    }
    let at = |i: usize, j: usize| boundary_count + j * nu + i;
    let mut triangles = Vec::new();
    for j in 0..nv - 1 {
        for i in 0..nu - 1 {
            triangles.push([at(i, j), at(i + 1, j), at(i + 1, j + 1)]);
            triangles.push([at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    let inner = [
        (0..nu).map(|i| at(i, 0)).collect::<Vec<_>>(),
        (0..nv).map(|j| at(nu - 1, j)).collect(),
        (0..nu).rev().map(|i| at(i, nv - 1)).collect(),
        (0..nv).rev().map(|j| at(0, j)).collect(),
    ];
    for i in 0..4 {
        strip(&boundary[i], &inner[i], &vertices, &mut triangles, directional_strips.then_some(i % 2));
    }
    Ok((vertices, triangles, boundary_count))
}

fn triangle_distance(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> f64 {
    p.sub(crate::closest_point_on_triangle(p, a, b, c)).length()
}

#[derive(Clone, Copy)]
pub enum GridCheck {
    Passed,
    /// An interior triangle failed; carries the factor by which the line
    /// counts must grow for the failing reading to meet its bar (two when
    /// the reading has no such scale, as a normal disagreement).
    RefineGrid(f64),
    RefineRim,
}

pub fn within_tolerance(
    face: &FaceRecord,
    vertices: &[FaceVertex],
    triangles: &[[usize; 3]],
    boundary_count: usize,
    bounds: [f64; 4],
    chord: f64,
) -> Result<GridCheck, String> {
    check_tolerance(face, vertices, triangles, boundary_count, bounds, chord, None)
}

fn check_tolerance(
    face: &FaceRecord,
    vertices: &[FaceVertex],
    triangles: &[[usize; 3]],
    boundary_count: usize,
    bounds: [f64; 4],
    chord: f64,
    boundary_pairs: Option<&FxHashSet<(usize, usize)>>,
) -> Result<GridCheck, String> {
    let normals: Vec<Vec3> = vertices
        .iter()
        .map(|p| face_normal_at(face, p.uv, bounds))
        .collect::<Result<_, _>>()?;
    for &[a, b, c] in triangles {
        let rim = [a, b, c].iter().any(|&i| i < boundary_count);
        let failure = |factor: f64| {
            if rim {
                GridCheck::RefineRim
            } else {
                GridCheck::RefineGrid(factor)
            }
        };
        let points = [vertices[a], vertices[b], vertices[c]];
        let geometric = points[1]
            .position
            .sub(points[0].position)
            .cross(points[2].position.sub(points[0].position));
        let sense = if face.same_sense { 1. } else { -1. };
        if [a, b, c]
            .iter()
            .any(|&i| geometric.dot(normals[i]) * sense <= 0.)
        {
            if brep_geometry::env_read::var("BREP_DEBUG_TESS_DISPATCH").is_ok() {
                eprintln!(
                    "[nurbs-rectangle] normal failure: {:?}",
                    points.map(|p| p.uv)
                );
            }
            return Ok(failure(2.0));
        }
        for (i, j) in [(a, b), (b, c), (c, a)] {
            // The shared sampler owns angular decisions on boundary edges.
            // A sparse triangulation can connect two rim stations across the
            // interior, so its constraints distinguish those diagonals.
            let uv = [
                (vertices[i].uv[0] + vertices[j].uv[0]) * 0.5,
                (vertices[i].uv[1] + vertices[j].uv[1]) * 0.5,
            ];
            let p = face.surface.evaluate(uv[0], uv[1])?;
            let sag = deflection_to_chord(p, vertices[i].position, vertices[j].position);
            let cos = normals[i].dot(normals[j]);
            let interior = i >= boundary_count || j >= boundary_count
                || boundary_pairs.is_some_and(|pairs| !pairs.contains(&(i.min(j), i.max(j))));
            let angular = interior
                && sag >= angular_sag_floor() * chord
                && cos < angular_tol().cos();
            if sag > chord || angular {
                if brep_geometry::env_read::var("BREP_DEBUG_TESS_DISPATCH").is_ok() {
                    eprintln!("[nurbs-rectangle] edge failure: {:?} -> {:?}, sag={sag}, chord={chord}, cos={cos}", vertices[i].uv, vertices[j].uv);
                }
                let turn = if angular { cos.clamp(-1., 1.).acos() / angular_tol() } else { 1. };
                return Ok(failure((sag / chord).sqrt().max(turn)));
            }
        }
        // Interior probes in addition to edge midpoints catch a mixed-partial
        // saddle whose perimeter happens to be straight.
        for weights in [
            [1. / 3.; 3],
            [0.5, 0.25, 0.25],
            [0.25, 0.5, 0.25],
            [0.25, 0.25, 0.5],
        ] {
            let uv: [f64; 2] =
                std::array::from_fn(|k| points.iter().zip(weights).map(|(p, w)| p.uv[k] * w).sum());
            let p = face.surface.evaluate(uv[0], uv[1])?;
            let distance = triangle_distance(
                p,
                points[0].position,
                points[1].position,
                points[2].position,
            );
            if distance > chord {
                if brep_geometry::env_read::var("BREP_DEBUG_TESS_DISPATCH").is_ok() {
                    eprintln!(
                        "[nurbs-rectangle] interior failure: {:?}, probe={uv:?}",
                        points.map(|p| p.uv)
                    );
                }
                return Ok(failure((distance / chord).sqrt()));
            }
        }
    }
    Ok(GridCheck::Passed)
}

fn sparse_rectangle(
    face: &FaceRecord,
    sides: &[Vec<FaceVertex>; 4],
    samples: &HashMap<u64, EdgeSamples>,
    bounds: [f64; 4],
    chord: f64,
    triangle_limit: usize,
) -> Result<Option<(Vec<FaceVertex>, Vec<[usize; 3]>)>, String> {
    let [u0, u1] = face.surface.domain_u()?;
    let [v0, v1] = face.surface.domain_v()?;
    if bounds != [u0, u1, v0, v1] || face.surface.closed_directions()? != (false, false) {
        return Ok(None);
    }
    // Use the general route's authored ring order, ear clip and seed. When
    // the legacy rectangle would decline, that order also keeps its ordinary
    // fallback layout. The rectangle route has already checked the stations.
    let mut outer = loop_chain(&face.loops[0].coedges, samples)?;
    if signed_area(&outer) < 0.0 {
        outer.reverse();
    }
    let (rectangle, _) = rectangle_boundary(sides);
    if outer.len() != rectangle.len() || outer.len() < 4 {
        return Ok(None);
    }
    let position_bits = |vertex: &FaceVertex| {
        [vertex.position.x, vertex.position.y, vertex.position.z].map(f64::to_bits)
    };
    let start = rectangle
        .iter()
        .position(|vertex| position_bits(vertex) == position_bits(&outer[0]));
    if !start.is_some_and(|start| {
        outer
            .iter()
            .zip(rectangle.iter().cycle().skip(start))
            .all(|(a, b)| position_bits(a) == position_bits(b))
    }) || !polygon_is_simple(&outer)
    {
        return Ok(None);
    }
    let scale = face_metric_scale(face, bounds)?;
    let ring: Vec<_> = (0..outer.len()).collect();
    let guard = RegionGuard {
        vertices: &outer,
        ring: &ring,
        max_split_span: None,
    };
    let mut indices = ring.clone();
    let mut triangles = ear_clip(&outer, &mut indices, &guard);
    if !certified_planar_trim(&outer, &triangles, &outer, &[]) {
        return Ok(None);
    }
    let boundary_pairs = (0..outer.len())
        .map(|i| {
            let next = (i + 1) % outer.len();
            (i.min(next), i.max(next))
        })
        .collect();
    let mut vertices = outer.clone();
    let seeded = seed_interior_grid(
        face,
        &mut vertices,
        &mut triangles,
        &boundary_pairs,
        chord,
        bounds,
        scale,
        false,
        BoundaryForm::SingleRing,
        triangle_limit,
    )?;
    refine_interior(
        face,
        &mut vertices,
        &mut triangles,
        &boundary_pairs,
        chord,
        scale,
        false,
        seeded,
        None,
        triangle_limit,
    )?;
    if !certified_planar_trim(&vertices, &triangles, &outer, &[])
        || !matches!(
            check_tolerance(
                face, &vertices, &triangles, outer.len(), bounds, chord, Some(&boundary_pairs),
            )?,
            GridCheck::Passed
        )
    {
        return Ok(None);
    }
    Ok(Some((vertices, triangles)))
}

pub fn tessellate_rectangle_watertight(
    face: &FaceRecord,
    samples: &HashMap<u64, EdgeSamples>,
    chord: f64,
    face_id: u32,
    mesh: &mut Mesh,
) -> Result<bool, String> {
    tessellate_rectangle_with_uv(face, samples, chord, face_id, mesh, None)
}

pub(super) fn tessellate_rectangle_with_uv(
    face: &FaceRecord,
    samples: &HashMap<u64, EdgeSamples>,
    chord: f64,
    face_id: u32,
    mesh: &mut Mesh,
    uv_capture: Option<&mut Vec<[f64; 2]>>,
) -> Result<bool, String> {
    if !enabled() {
        return Ok(false);
    }
    // Revolution recognizes a general spline carrier, evaluated by its NURBS
    // net. Primitive planes/cylinders/cones/spheres/tori keep their own lanes.
    if !supported_carrier(face) {
        return Ok(false);
    }
    // The soundness scan with `BREP_SCAN_MESH_SPLINE`: a polynomial spline
    // face takes the interior triangulation with the sound spline bound
    // (`scan_mesh::SplineBound`). The grid's long strips along a crest made
    // the crossing sweep's candidate pairs explode.
    if matches!(super::scan_mesh::face_bound(face), Some(super::scan_mesh::FaceBound::Spline(_))) {
        return Ok(false);
    }
    if face.loops.len() != 1
        || face.loops[0].coedges.len() != 4
        || face
            .surface
            .control_points
            .iter()
            .flatten()
            .any(|p| !p.w.is_finite() || p.w <= 0.)
    {
        return Ok(false);
    }
    let _timer = stage_timer(Stage::Rectangle);
    let Some((bounds, sides)) = rectangle_sides(face, samples, chord, None)? else {
        return decline(
            face_id,
            "not a nondegenerate iso rectangle with shared samples",
        );
    };
    let mode = sparse_rectangle_mode();
    let try_sparse = mode != Mode::Off && sparse_rectangle_eligible(face);
    let Some(CurvatureGrid { us, vs, concentrated }) =
        curvature_grid(face, bounds, chord, try_sparse)?
    else {
        return decline(face_id, "singular or over-budget curvature grid");
    };
    if concentrated {
        let boundary_count = sides.iter().map(|side| side.len() - 1).sum::<usize>();
        // A rectangle with I interior and B boundary stations has 2I+B-2
        // facets. Try an alternative only against a dense estimate, and cap
        // the work at half that estimate and at 512 facets.
        let estimate = 2 * (us.len() - 2) * (vs.len() - 2) + boundary_count - 2;
        if boundary_count <= 128 && estimate >= (8 * boundary_count).max(128) {
            let candidate =
                sparse_rectangle(face, &sides, samples, bounds, chord, (estimate / 2).min(512));
            if mode == Mode::Check {
                let before = mesh.face_ids.len();
                let legacy = mesh_rectangle_grid(
                    face, &sides, bounds, chord, face_id, mesh, us, vs, false, uv_capture,
                );
                let candidate_count = candidate.as_ref().ok().and_then(|value| value.as_ref())
                    .map(|(_, triangles)| triangles.len());
                eprintln!(
                    "TESS_SPARSE_RECTANGLE face={face_id} id={} estimate={estimate} legacy_grid={} candidate={candidate_count:?}",
                    face.id, mesh.face_ids.len() - before,
                );
                return legacy;
            }
            if let Ok(Some((vertices, triangles))) = candidate {
                if emit_rectangle(face, &vertices, triangles, bounds, face_id, mesh).is_ok() {
                    if let Some(uv) = uv_capture {
                        uv.extend(vertices.iter().map(|vertex| vertex.uv));
                    }
                    tess_profile(|p| {
                        p.rectangle_faces += 1;
                        p.rectangle_vertices += vertices.len() as u64;
                    });
                    return Ok(true);
                }
            }
        }
    }
    mesh_rectangle_grid(face, &sides, bounds, chord, face_id, mesh, us, vs, false, uv_capture)
}

#[derive(Clone, Copy)]
pub(super) struct CircularDirection {
    pub sweep: f64,
    pub spans: usize,
    pub radius: f64,
}

impl CircularDirection {
    fn angle(self, t: f64) -> f64 {
        let scaled = t.clamp(0.0, 1.0) * self.spans as f64;
        let index = (scaled as usize).min(self.spans - 1);
        let t = scaled - index as f64;
        let segment = self.sweep / self.spans as f64;
        let (sin, cos) = (segment * 0.5).sin_cos();
        index as f64 * segment + 2.0 * (t * sin).atan2(1.0 - t + t * cos)
    }

    fn stations(self, trim: [f64; 2], domain: [f64; 2], chord: f64) -> Option<Vec<f64>> {
        let extent = domain[1] - domain[0];
        let angle = |parameter: f64| self.angle((parameter - domain[0]) / extent);
        let start = angle(trim[0]);
        let end = angle(trim[1]);
        let step_at_chord = 4.0 * (chord / (2.0 * self.radius)).sqrt().min(1.0).asin();
        let step = angular_cap_radians().min(step_at_chord);
        let count = ((end - start) / step).ceil().max(2.0) as usize;
        if count >= MAX_LINES {
            return None;
        }
        let mut lines = Vec::with_capacity(count + 1);
        lines.push(trim[0]);
        for index in 1..count {
            let angle = start + (end - start) * index as f64 / count as f64;
            lines.push(domain[0] + extent * brep_geometry::circle_angle_to_parameter(self.spans, self.sweep, angle));
        }
        lines.push(trim[1]);
        Some(lines)
    }
}

/// A proved chart and its independently sized circular directions.
pub(super) struct SectorRectangle {
    pub carrier: PartialConeTorus,
    pub directions: [Option<CircularDirection>; 2],
}

impl SectorRectangle {
    fn station_from_point(&self, direction: usize, guess: f64, point: Vec3, domain: [f64; 2]) -> f64 {
        let carrier = &self.carrier;
        let frame = &carrier.frame;
        let angular = usize::from(!carrier.angular_is_u);
        let offset = point.sub(frame.origin);
        let height = offset.dot(frame.axis);
        let extent = domain[1] - domain[0];
        let x = offset.dot(frame.x_axis);
        let y = offset.dot(frame.y_axis);
        if direction == 1 - angular {
            if let PartialConeTorusKind::Cone { height: rise, .. } = carrier.kind {
                return domain[0] + extent * (height / rise);
            }
        }
        let Some(circle) = self.directions[direction] else { return guess };
        let angle = if direction == angular {
            y.atan2(x)
        } else {
            let PartialConeTorusKind::Torus { major, meridian_start, meridian_sweep, .. } = carrier.kind else {
                return guess;
            };
            (height.atan2(x.hypot(y) - major) - meridian_start) * meridian_sweep.signum()
        };
        // Fitted isoparametric pcurves can follow the same circular image at a
        // different speed from the edge. Use their parameter only to choose
        // a period; read the actual station off the proved chart.
        let aim = circle.angle((guess - domain[0]) / extent);
        let turn = std::f64::consts::TAU;
        let angle = angle + turn * ((aim - angle) / turn).round();
        domain[0] + extent * brep_geometry::circle_angle_to_parameter(circle.spans, circle.sweep, angle)
    }
}

/// If both pairs of opposite chains agree in their own varying parameter,
/// join their matching stations by a tensor grid. A rounded outer corner can
/// be too thin for a strip whose stations drift along the sweeps: the chord
/// of the large-radius rim then falls past the first inner line and inverts
/// a strip triangle. Matched columns preserve the shared stations exactly.
fn matched_sector_grid(
    face: &FaceRecord,
    sides: &[Vec<FaceVertex>; 4],
    bounds: [f64; 4],
    chord: f64,
    face_id: u32,
    mesh: &mut Mesh,
) -> Result<bool, String> {
    let matches = |axis: usize| {
        let first = &sides[axis];
        let opposite = &sides[axis + 2];
        let band = 1e-12 * (bounds[2 * axis + 1] - bounds[2 * axis]);
        first.len() == opposite.len() && first.iter().zip(opposite.iter().rev())
            .all(|(a, b)| (a.uv[axis] - b.uv[axis]).abs() <= band)
    };
    if !matches(0) || !matches(1) {
        return Ok(false);
    }
    let (nu, nv) = (sides[0].len(), sides[1].len());
    if nu * nv > MAX_VERTICES {
        return Ok(false);
    }
    let (mut vertices, boundary) = rectangle_boundary(sides);
    let boundary_count = vertices.len();
    for vertical in &sides[1][1..nv - 1] {
        for horizontal in &sides[0][1..nu - 1] {
            let uv = [horizontal.uv[0], vertical.uv[1]];
            vertices.push(FaceVertex { uv, position: face.surface.evaluate(uv[0], uv[1])? });
        }
    }
    let at = |i: usize, j: usize| {
        if j == 0 { boundary[0][i] }
        else if i == nu - 1 { boundary[1][j] }
        else if j == nv - 1 { boundary[2][nu - 1 - i] }
        else if i == 0 { boundary[3][nv - 1 - j] }
        else { boundary_count + (j - 1) * (nu - 2) + (i - 1) }
    };
    let mut triangles = Vec::with_capacity(2 * (nu - 1) * (nv - 1));
    for j in 0..nv - 1 {
        for i in 0..nu - 1 {
            triangles.push([at(i, j), at(i + 1, j), at(i + 1, j + 1)]);
            triangles.push([at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    if !matches!(within_tolerance(face, &vertices, &triangles, boundary_count, bounds, chord)?, GridCheck::Passed) {
        return Ok(false);
    }
    emit_rectangle(face, &vertices, triangles, bounds, face_id, mesh)?;
    Ok(true)
}

/// The two independently sized directions of a proved revolution. A straight
/// ruling needs only the one interior station the shared strips join to.
pub(super) fn tessellate_sector_rectangle(
    face: &FaceRecord,
    samples: &HashMap<u64, EdgeSamples>,
    chord: f64,
    face_id: u32,
    mesh: &mut Mesh,
    sector: &SectorRectangle,
) -> Result<bool, String> {
    if face.loops.len() != 1 || face.loops[0].coedges.len() != 4 {
        return Ok(false);
    }
    let _timer = stage_timer(Stage::Rectangle);
    let Some((bounds, sides)) = rectangle_sides(face, samples, chord, Some(sector))? else {
        return Ok(false);
    };
    if matches!(sector.carrier.kind, PartialConeTorusKind::Torus { .. })
        && matched_sector_grid(face, &sides, bounds, chord, face_id, mesh)?
    {
        return Ok(true);
    }
    let [u0, u1, v0, v1] = bounds;
    let axes = [[u0, u1], [v0, v1]];
    let domains = [face.surface.domain_u()?, face.surface.domain_v()?];
    let lines = |index: usize| match sector.directions[index] {
        Some(direction) => direction.stations(axes[index], domains[index], chord),
        None => {
            let [lo, hi] = axes[index];
            Some(vec![lo, lo + (hi - lo) * 0.5, hi])
        }
    };
    let Some((us, vs)) = lines(0).zip(lines(1)) else {
        return Ok(false);
    };
    mesh_rectangle_grid(face, &sides, bounds, chord, face_id, mesh, us, vs, true, None)
}

#[allow(clippy::too_many_arguments)]
fn mesh_rectangle_grid(
    face: &FaceRecord,
    sides: &[Vec<FaceVertex>; 4],
    bounds: [f64; 4],
    chord: f64,
    face_id: u32,
    mesh: &mut Mesh,
    mut us: Vec<f64>,
    mut vs: Vec<f64>,
    directional_strips: bool,
    uv_capture: Option<&mut Vec<[f64; 2]>>,
) -> Result<bool, String> {
    for pass in 0..4 {
        // `build_grid` needs an interior line in each direction (its counts are lines less two).
        if us.len() < 3
            || vs.len() < 3
            || us.len() > MAX_LINES
            || vs.len() > MAX_LINES
            || (us.len() - 2) * (vs.len() - 2) > MAX_VERTICES
        {
            return decline(face_id, "grid budget exhausted");
        }
        let (vertices, triangles, boundary_count) = build_grid(face, sides, &us, &vs, directional_strips)?;
        let check = within_tolerance(face, &vertices, &triangles, boundary_count, bounds, chord)?;
        if matches!(check, GridCheck::Passed) {
            // Commit only a completely checked grid. A failed candidate has
            // never written into the caller's mesh, including its normals.
            emit_rectangle(face, &vertices, triangles, bounds, face_id, mesh)?;
            if let Some(uv) = uv_capture {
                uv.extend(vertices.iter().map(|vertex| vertex.uv));
            }
            tess_profile(|p| {
                p.rectangle_faces += 1;
                p.rectangle_vertices += vertices.len() as u64;
            });
            if brep_geometry::env_read::var("BREP_DEBUG_TESS_DISPATCH").is_ok() {
                eprintln!(
                    "[nurbs-rectangle] face {face_id}: {}x{} lines, pass={pass}",
                    us.len(),
                    vs.len()
                );
            }
            return Ok(true);
        }
        // Lengthen the line count by `factor`: the extra lines halve
        // intervals spread evenly along the direction; a factor of two
        // halves every interval (the former bisection).
        let densify = |lines: &[f64], factor: f64| {
            let n = lines.len() - 1;
            let extra = ((n as f64 * factor).ceil() as usize).saturating_sub(n).min(n);
            let mut out = Vec::with_capacity(lines.len() + extra);
            for (k, pair) in lines.windows(2).enumerate() {
                out.push(pair[0]);
                if (k + 1) * extra / n > k * extra / n {
                    out.push(0.5 * (pair[0] + pair[1]));
                }
            }
            out.push(*lines.last().unwrap());
            out
        };
        // A strip attached to a coarse straight rim may need to sit very close
        // to that rim. Preserve the already-checked interior spacing and add
        // only the two narrower boundary bands, rather than multiplying every
        // interior cell by four for a failure confined to the strips.
        let inset = |lines: &[f64]| {
            let mut out = Vec::with_capacity(lines.len() + 2);
            out.extend([lines[0], 0.5 * (lines[0] + lines[1])]);
            out.extend_from_slice(&lines[1..lines.len() - 1]);
            out.extend([
                0.5 * (lines[lines.len() - 2] + lines[lines.len() - 1]),
                *lines.last().unwrap(),
            ]);
            out
        };
        match check {
            GridCheck::RefineRim => {
                us = inset(&us);
                vs = inset(&vs);
            }
            GridCheck::RefineGrid(overshoot) => {
                let factor = (overshoot / SAG_SIZING_FRACTION.sqrt()).clamp(MIN_REFINE_FACTOR, 2.0);
                us = densify(&us, factor);
                vs = densify(&vs, factor);
            }
            GridCheck::Passed => unreachable!(),
        }
    }
    decline(face_id, "triangle chord/normal check did not converge")
}

fn emit_rectangle(
    face: &FaceRecord,
    vertices: &[FaceVertex],
    triangles: Vec<[usize; 3]>,
    bounds: [f64; 4],
    face_id: u32,
    mesh: &mut Mesh,
) -> Result<(), String> {
    let normals: Vec<_> = vertices
        .iter()
        .map(|p| face_normal_at(face, p.uv, bounds))
        .collect::<Result<_, _>>()?;
    let base = (mesh.positions.len() / 3) as u32;
    for (p, n) in vertices.iter().zip(normals) {
        mesh.positions
            .extend([p.position.x, p.position.y, p.position.z]);
        mesh.normals.extend([n.x, n.y, n.z]);
    }
    for [a, mut b, mut c] in triangles {
        if !face.same_sense {
            std::mem::swap(&mut b, &mut c);
        }
        mesh.indices
            .extend([base + a as u32, base + b as u32, base + c as u32]);
        mesh.face_ids.push(face_id);
    }
    Ok(())
}

