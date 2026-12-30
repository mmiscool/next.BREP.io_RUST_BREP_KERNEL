//! The outlines an OpenSCAD `projection()` takes: the features of its
//! children built in a scene of their own (apart from the document's history
//! and its cache), then either the solid's section by z = 0 (`cut = true`) or
//! its shadow on that plane, read as drawing outlines exactly: a line stays a
//! line, and a span of a rational quadratic is the circle or ellipse arc it
//! is. A curve of any other kind (a hyperbola from a cone cut along its axis,
//! a torus's section, a spline) is refused by name, never fitted.

use std::collections::HashMap;

use serde_json::Value;

use super::openscad_history::{cubic_at, split_cubic, ImportWatch, OpenScadImportStep};
use super::{execute_feature, kept_piece_producers, Env, FeatureDescriptor, SceneMap};
use crate::openscad::{DrawingLoop, DrawingSegment};
use crate::{AnalyticSurface, BrepSolid, NurbsCurve, Vec3, Vec4};

/// An edge of an outline: the edge's curve trimmed to `t0 ..= t1`, run
/// backward when not `forward`.
type Edge = (NurbsCurve, f64, f64, bool);

/// `read` of the solid `solid` that `features` build, in a scene of their
/// own; `None` when the solid was emptied (a Boolean that left nothing).
/// Every solid the features made is let go before this returns. `watch` is
/// asked before each feature and may stop it there.
fn with_built<T>(features: &[Value], solid: &str, watch: &dyn ImportWatch, read: impl FnOnce(&BrepSolid) -> Result<T, String>) -> Result<Option<T>, String> {
    let descriptors: Vec<FeatureDescriptor> = features
        .iter()
        .map(|f| serde_json::from_value(f.clone()).map_err(|e| format!("the solid is not a history: {e}")))
        .collect::<Result<_, _>>()?;
    let _kept = crate::face_merge::KeptProducersScope::enter(kept_piece_producers(&descriptors));
    let env = Env::build("", &serde_json::json!({})).map_err(|e| format!("the solid has no environment: {e}"))?;
    let mut scene = SceneMap::default();
    let mut made = Vec::new();
    let built = (|| {
        for descriptor in &descriptors {
            if !watch.go(OpenScadImportStep::Joining) {
                return Err("the import was stopped".to_string());
            }
            let result = execute_feature(descriptor, &env, &scene);
            made.extend(result.added.iter().map(|added| added.handle));
            if let Some(error) = &result.error {
                return Err(format!("the solid did not build: {error}"));
            }
            scene.apply(&result);
        }
        let Some(handle) = scene.resolve_solid(solid) else {
            return if scene.emptied.contains_key(solid) { Ok(None) } else { Err("the solid was not made".to_string()) };
        };
        crate::with_registered_solid_str(handle, read).map(Some)
    })();
    for handle in made {
        crate::free_solid(handle);
    }
    built
}

/// The regions of the section by z = 0 of the solid `solid` that `features`
/// build (each region its outline first, then its holes), in the plane's
/// x and y; none when the solid was emptied. `cubics` are the Béziers the
/// solid was extruded from square to the plane: an edge of the cut that runs
/// along one of them is that Bézier's span.
pub(super) fn section_regions(features: &[Value], solid: &str, cubics: &[[[f64; 2]; 4]], watch: &dyn ImportWatch) -> Result<Vec<Vec<DrawingLoop>>, String> {
    let faces = with_built(features, solid, watch, |s| {
        crate::solid_section_loops(s, Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, -1.0)).map_err(|refusal| refusal.to_string())
    })?
    .unwrap_or_default();
    faces.iter().map(|loops| loops.iter().map(|edges| drawing_loop(edges, cubics)).collect()).collect()
}

/// The shadow on z = 0 of the solid `solid` that `features` build, as one
/// region for each sheet of its faces that look up (each sheet's outline
/// first, then its holes): every vertical line through the solid leaves it
/// through a face that looks up, so the sheets' shadows unite to the
/// solid's, and a sheet's shadow is bounded by its outline, flattened. The
/// sheets' regions may overlap; uniting them is the caller's. None when the
/// solid was emptied.
pub(super) fn shadow_sheets(features: &[Value], solid: &str, watch: &dyn ImportWatch) -> Result<Vec<(Vec<DrawingLoop>, bool)>, String> {
    let sheets = with_built(features, solid, watch, |s| shadow_of(s, &[]))?.unwrap_or_default();
    sheets.iter().map(|sheet| Ok((sheet.outline.iter().map(|edges| drawing_loop(&flattened(edges), &[])).collect::<Result<_, String>>()?, sheet.plane))).collect()
}

/// Faces that look up, joined through the edges they share.
struct Sheet {
    /// Its outline as loops, each loop the edges in order.
    outline: Vec<Vec<Edge>>,
    /// One plane face, which covers nothing twice.
    plane: bool,
}

/// The most planes a solid is split by, one for each kind of turning face.
const MOST_SPLITS: usize = 8;

/// The sheets looking up of `solid`, a piece cut on the sides `split` of
/// planes. A face that turns over seen from above (a sphere, a lying
/// cylinder) turns along a curve in one plane: the piece is split there and
/// each side's sheets taken, where that face looks one way.
fn shadow_of(solid: &BrepSolid, split: &[Side]) -> Result<Vec<Sheet>, String> {
    for face in solid.shells.iter().flat_map(|shell| &shell.faces) {
        let Facing::Turns(turn) = facing(face, split)? else { continue };
        if split.len() >= MOST_SPLITS {
            return Err(format!("projection() of a solid with more than {MOST_SPLITS} kinds of face that turn over seen from above is not built yet"));
        }
        let mut sheets = Vec::new();
        for above in [true, false] {
            let piece = crate::solid_piece_by_plane(solid, turn.point, turn.normal, above, 3.0)
                .map_err(|why| format!("projection(): the split along where a face turns over failed: {why}"))?;
            if let Some(piece) = piece {
                let mut sides = split.to_vec();
                sides.push(Side { point: turn.point, normal: turn.normal, above });
                sheets.extend(shadow_of(&piece, &sides)?);
            }
        }
        return Ok(sheets);
    }
    up_sheets(solid, split)
}

/// A plane a piece was cut on, and the side of it the piece lies on.
#[derive(Clone, Copy)]
struct Side {
    point: Vec3,
    normal: Vec3,
    above: bool,
}

/// Where a curved face turns over seen from above: the plane holding that
/// curve, and a point of the surface on each side of it (above first).
#[derive(Clone, Copy)]
struct Turn {
    point: Vec3,
    normal: Vec3,
    probes: [Vec3; 2],
}

/// How a face looks seen from above.
#[derive(Clone, Copy)]
enum Facing {
    Up,
    Down,
    /// Square to the plane: it casts no area.
    Side,
    /// Up on one side of a plane, down on the other.
    Turns(Turn),
}

/// `normal` turned to point up (or, lying flat, toward +y, then +x), so one
/// plane has one normal.
fn canonical(normal: Vec3) -> Vec3 {
    let flip = if normal.z.abs() > 1e-12 { normal.z < 0.0 } else if normal.y.abs() > 1e-12 { normal.y < 0.0 } else { normal.x < 0.0 };
    if flip { normal.scale(-1.0) } else { normal }
}

/// Where a curved surface turns over seen from above, when it does: a
/// sphere along its equator, a torus standing upright along its two
/// equators (one plane), a cylinder not upright along two lines in the plane
/// of its axis, a cone not upright along two lines through its apex (when
/// the view is not steeper than its sides). `Ok(None)`: it looks one way
/// all over. Any other curved surface is refused.
fn turning(surface: &AnalyticSurface) -> Result<Option<Turn>, String> {
    let up = Vec3::new(0.0, 0.0, 1.0);
    let upright = |axis: Vec3| axis.cross(up).length() <= 1e-12;
    Ok(match surface {
        AnalyticSurface::Plane { .. } => None,
        AnalyticSurface::RuledRevolution { frame, rho0, rho1, height } => ruled_turn(frame.axis, frame.origin, *rho0, *rho1, *height)?,
        // A part revolution of a straight line: a piece of a cylinder or cone.
        AnalyticSurface::Revolution { frame, generatrix, .. } if straight_meridian(frame, generatrix).is_some() => {
            let (origin, rho0, rho1, height) = straight_meridian(frame, generatrix).expect("checked");
            ruled_turn(frame.axis, origin, rho0, rho1, height)?
        }
        AnalyticSurface::Sphere { frame, radius } => {
            // Probes halfway up and down, clear of the poles, where a
            // sphere's parameterization has no normal.
            let c = frame.origin;
            let level = {
                let across = Vec3::new(1.0, 0.0, 0.0).scale(radius * std::f64::consts::FRAC_1_SQRT_2);
                c.add(across)
            };
            let rise = up.scale(radius * std::f64::consts::FRAC_1_SQRT_2);
            Some(Turn { point: c, normal: up, probes: [level.add(rise), level.sub(rise)] })
        }
        AnalyticSurface::Torus { frame, major_radius, minor_radius } if upright(frame.axis) => {
            let ring = frame.origin.add(frame.x_axis.scale(*major_radius));
            Some(Turn { point: frame.origin, normal: up, probes: [ring.add(up.scale(*minor_radius)), ring.sub(up.scale(*minor_radius))] })
        }
        _ => {
            return Err("projection() of a curved face other than a plane, sphere, cylinder, cone or upright torus (a spline face, a torus \
                        lying down) is not built yet"
                .into())
        }
    })
}

/// Where a cylinder or cone about `axis` turns over seen from above: its
/// radius `rho0` at `origin`, `rho1` at `height` along the axis.
fn ruled_turn(a: Vec3, origin: Vec3, rho0: f64, rho1: f64, height: f64) -> Result<Option<Turn>, String> {
    let up = Vec3::new(0.0, 0.0, 1.0);
    if a.cross(up).length() <= 1e-12 {
        return Ok(None);
    }
    let middle = origin.add(a.scale(0.5 * height));
    let rho = 0.5 * (rho0 + rho1);
    Ok(if (rho0 - rho1).abs() <= 1e-12 * rho0.abs().max(rho1.abs()).max(1.0) {
        let normal = canonical(a.cross(a.cross(up)).normalized()?);
        Some(Turn { point: origin, normal, probes: [middle.add(normal.scale(rho)), middle.sub(normal.scale(rho))] })
    } else {
        // The cone from its apex, b the way it widens, alpha its half angle.
        let apex = origin.add(a.scale(rho0 * height / (rho0 - rho1)));
        let b = if (rho1 - rho0) * height > 0.0 { a } else { a.scale(-1.0) };
        let (sin, cos) = {
            let (across, along) = ((rho1 - rho0).abs(), height.abs());
            let l = across.hypot(along);
            (across / l, along / l)
        };
        let e1 = up.sub(b.scale(b.dot(up))).normalized()?;
        let e2 = b.cross(e1);
        // The sides look sideways where cos(phi) = tan(alpha) (b.z) / (e1.z).
        let cos_phi = sin / cos * b.dot(up) / e1.dot(up);
        if cos_phi.abs() >= 1.0 - 1e-12 {
            None
        } else {
            let normal = canonical(e2.cross(b.scale(cos).add(e1.scale(sin * cos_phi))).normalized()?);
            let (p, q) = (middle.add(e1.scale(rho)), middle.sub(e1.scale(rho)));
            let probes = if p.sub(apex).dot(normal) > 0.0 { [p, q] } else { [q, p] };
            Some(Turn { point: apex, normal, probes })
        }
    })
}

/// A revolution's generatrix when it is a straight line off the axis: the
/// point on the axis level with its start, its radii at its ends, and its
/// length along the axis.
fn straight_meridian(frame: &crate::RevolutionFrame, generatrix: &NurbsCurve) -> Option<(Vec3, f64, f64, f64)> {
    let points: Vec<Vec3> = generatrix.control_points.iter().map(|c| c.point()).collect::<Result<_, _>>().ok()?;
    let (first, last) = (*points.first()?, *points.last()?);
    let along = last.sub(first);
    let length = along.length();
    if length <= 0.0 || points.iter().any(|p| p.sub(first).cross(along).length() > 1e-9 * length * length.max(1.0)) {
        return None;
    }
    let level = |p: Vec3| p.sub(frame.origin).dot(frame.axis);
    let radius = |p: Vec3| {
        let d = p.sub(frame.origin);
        d.sub(frame.axis.scale(d.dot(frame.axis))).length()
    };
    let (z0, z1) = (level(first), level(last));
    Some((frame.origin.add(frame.axis.scale(z0)), radius(first), radius(last), z1 - z0))
}

/// How `face` looks seen from above, by its outward normal, in a piece cut
/// on the sides `split`: a face that turns over looks one way on each side
/// of the plane it turns in.
fn facing(face: &crate::FaceRecord, split: &[Side]) -> Result<Facing, String> {
    let surface = &face.surface;
    let Some(analytic) = surface.analytic() else {
        return Err("projection() of a spline face is not built yet".into());
    };
    let normal_at = |u: f64, v: f64| -> Result<f64, String> {
        let normal = surface.normal(u, v)?;
        Ok(if face.same_sense { normal.z } else { -normal.z })
    };
    let z = match turning(analytic)? {
        None => {
            let ([u0, u1], [v0, v1]) = (surface.domain_u()?, surface.domain_v()?);
            normal_at(0.5 * (u0 + u1), 0.5 * (v0 + v1))?
        }
        Some(turn) => {
            let size = turn.probes[0].sub(turn.probes[1]).length().max(1.0);
            let cut = split.iter().find(|side| {
                side.normal.dot(turn.normal) >= 1.0 - 1e-12 && turn.point.sub(side.point).dot(side.normal).abs() <= 1e-9 * size
            });
            let Some(side) = cut else { return Ok(Facing::Turns(turn)) };
            let probe = turn.probes[if side.above { 0 } else { 1 }];
            let foot = analytic.project(surface, probe).ok_or("projection(): a turning face has no point to look at")?;
            normal_at(foot.u, foot.v)?
        }
    };
    Ok(if z.abs() <= 1e-12 {
        Facing::Side
    } else if z > 0.0 {
        Facing::Up
    } else {
        Facing::Down
    })
}

/// The sheets of `solid`'s faces that look up.
fn up_sheets(solid: &BrepSolid, split: &[Side]) -> Result<Vec<Sheet>, String> {
    let mut up = Vec::new();
    for face in solid.shells.iter().flat_map(|shell| &shell.faces) {
        if matches!(facing(face, split)?, Facing::Up) {
            up.push(face);
        }
    }
    let edges: HashMap<u64, &crate::topology::EdgeRecord> = solid.edges.iter().map(|e| (e.id, e)).collect();
    // Every run of an up face along an edge: its face, its loop and its place there.
    type Run = (usize, usize, usize);
    let runs: Vec<Run> =
        up.iter().enumerate().flat_map(|(k, face)| face.loops.iter().enumerate().flat_map(move |(l, ring)| (0..ring.coedges.len()).map(move |i| (k, l, i)))).collect();
    let coedge = |(k, l, i): Run| &up[k].loops[l].coedges[i];
    let mut along: HashMap<u64, Vec<Run>> = HashMap::new();
    for &run in &runs {
        along.entry(coedge(run).edge_id).or_default().push(run);
    }
    let mut sheet: Vec<usize> = (0..up.len()).collect();
    fn root(sheet: &mut [usize], mut k: usize) -> usize {
        while sheet[k] != k {
            sheet[k] = sheet[sheet[k]];
            k = sheet[k];
        }
        k
    }
    for runs in along.values() {
        for pair in runs.windows(2) {
            let (a, b) = (root(&mut sheet, pair[0].0), root(&mut sheet, pair[1].0));
            sheet[a] = b;
        }
    }
    let edge_of = |run: Run| edges.get(&coedge(run).edge_id).copied().ok_or_else(|| format!("projection(): edge {} is missing", coedge(run).edge_id));
    // The outline runs along the edges one up face alone holds. After one of
    // them comes the next such run round the corner the sheet fills there,
    // across the faces that meet in it: so outlines that touch at a vertex
    // each go on along their own sheet.
    let mut sheets: Vec<(usize, Sheet)> = Vec::new();
    let mut used: std::collections::HashSet<Run> = Default::default();
    for &first in &runs {
        if used.contains(&first) || along[&coedge(first).edge_id].len() != 1 || edge_of(first)?.degenerate {
            continue;
        }
        let mut outline = Vec::new();
        let mut run = first;
        while used.insert(run) {
            let edge = edge_of(run)?;
            outline.push((edge.curve.clone(), edge.t0, edge.t1, coedge(run).forward));
            for step in 0.. {
                if step > runs.len() {
                    return Err("projection(): a sheet's outline does not close".into());
                }
                let (k, l, i) = run;
                run = (k, l, (i + 1) % up[k].loops[l].coedges.len());
                if edge_of(run)?.degenerate {
                    continue;
                }
                match along[&coedge(run).edge_id][..] {
                    [_] => break,
                    [a, b] => run = if a == run { b } else { a },
                    _ => return Err("projection(): more than two faces meet along an edge".into()),
                }
            }
        }
        if run != first {
            return Err("projection(): a sheet's outline does not close".into());
        }
        let of = root(&mut sheet, first.0);
        match sheets.iter_mut().find(|(s, _)| *s == of) {
            Some((_, sheet)) => sheet.outline.push(outline),
            None => {
                let faces = (0..up.len()).filter(|&k| root(&mut sheet, k) == of).count();
                let plane = faces == 1 && matches!(up[first.0].surface.analytic(), Some(AnalyticSurface::Plane { .. }));
                sheets.push((of, Sheet { outline: vec![outline], plane }));
            }
        }
    }
    Ok(sheets.into_iter().map(|(_, sheet)| sheet).collect())
}

/// The edges dropped straight down onto z = 0: an affine map, so each
/// curve's weights stay as they are and a circle falls as an exact ellipse.
fn flattened(edges: &[Edge]) -> Vec<Edge> {
    edges
        .iter()
        .map(|(curve, t0, t1, forward)| {
            let mut curve = curve.clone();
            for point in &mut curve.control_points {
                *point = Vec4 { z: 0.0, ..*point };
            }
            (curve, *t0, *t1, *forward)
        })
        .collect()
}

/// The plane's points are this close to it, relative to the section's size.
const ON_PLANE: f64 = 1e-9;

/// One loop of the cut as a drawing outline: its edges end to end, each
/// joint one point, a loop of one whole circle or ellipse that curve.
fn drawing_loop(edges: &[(NurbsCurve, f64, f64, bool)], cubics: &[[[f64; 2]; 4]]) -> Result<DrawingLoop, String> {
    let mut segments: Vec<DrawingSegment> = Vec::new();
    for (curve, t0, t1, forward) in edges {
        let mut pieces = edge_segments(curve, *t0, *t1, cubics)?;
        if !forward {
            pieces.reverse();
        }
        segments.extend(pieces);
    }
    // One edge closing on itself: the whole curve.
    let closes = |a: [f64; 2], b: [f64; 2], r: f64| (a[0] - b[0]).hypot(a[1] - b[1]) <= 1e-9 * r.max(1.0);
    match segments[..] {
        [DrawingSegment::EllipseArc { center, u, v, a, b }] if closes(a, b, u[0].hypot(u[1])) => return Ok(whole(center, u, v)),
        [DrawingSegment::Arc { center, radius, a, b }] if closes(a, b, radius) => return Ok(DrawingLoop::Circle { center, radius }),
        _ => {}
    }
    // The walk: each segment from the end the last one left at, the
    // joints made one point, the last ending where the first began.
    let n = segments.len();
    if n < 2 {
        return Err("a loop of the cut has fewer than two edges".into());
    }
    let near = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]);
    let size = segments.iter().flat_map(|g| [g.start(), g.end()]).fold(0.0f64, |m, p| m.max(p[0].abs()).max(p[1].abs())).max(1.0);
    let joined = 1e-7 * size;
    let first = &segments[0];
    let next = &segments[1];
    let shares = |p: [f64; 2]| near(p, next.start()) <= joined || near(p, next.end()) <= joined;
    let begin = if shares(first.end()) { first.start() } else { first.end() };
    let mut here = begin;
    let mut out = Vec::with_capacity(n);
    for (k, g) in segments.iter().enumerate() {
        let forward = near(g.start(), here) <= near(g.end(), here);
        let (from, to) = if forward { (g.start(), g.end()) } else { (g.end(), g.start()) };
        if near(from, here) > joined {
            return Err(format!("the cut's edges do not meet at ({}, {})", here[0], here[1]));
        }
        let to = if k + 1 == n { begin } else { to };
        out.push(if forward { g.with_ends(here, to) } else { g.with_ends(to, here) });
        here = to;
    }
    Ok(DrawingLoop::Path(out))
}

/// A whole ellipse of conjugate semi-axes `u`, `v`: a circle when they are
/// equal and square.
fn whole(center: [f64; 2], u: [f64; 2], v: [f64; 2]) -> DrawingLoop {
    let size = center[0].abs().max(center[1].abs()) + u[0].hypot(u[1]) + v[0].hypot(v[1]);
    match circular(u, v, size) {
        Some(radius) => DrawingLoop::Circle { center, radius },
        None => DrawingLoop::Ellipse { center, u, v },
    }
}

/// The radius, when conjugate semi-axes `u`, `v` are a circle's: when the
/// ellipse strays from the circle of their mean radius by no more than the
/// kernel's tolerance, 1e-7 of `size`. A circle cut out of a solid carries
/// the cut's round-off.
fn circular(u: [f64; 2], v: [f64; 2], size: f64) -> Option<f64> {
    let (uu, vv, uv) = (u[0] * u[0] + u[1] * u[1], v[0] * v[0] + v[1] * v[1], u[0] * v[0] + u[1] * v[1]);
    let radius = (0.5 * (uu + vv)).sqrt();
    // |u cos t + v sin t|^2 - radius^2 swings by this either way.
    let swing = (0.5 * (uu - vv)).hypot(uv);
    (radius > 0.0 && swing / (2.0 * radius) <= 1e-7 * size.max(1.0)).then_some(radius)
}

/// A point of the cut, in the plane: refused when it lies off it.
fn planar(p: Vec3, size: f64) -> Result<[f64; 2], String> {
    if p.z.abs() > ON_PLANE * size.max(1.0) {
        return Err(format!("a point of the cut lies off the plane, at z = {}", p.z));
    }
    Ok([p.x, p.y])
}

/// The edge `curve` from `t0` to `t1` as drawing segments in that order: a
/// line, one arc for each run of spans on one circle or ellipse, or the span
/// of the one of `cubics` it runs along.
fn edge_segments(curve: &NurbsCurve, t0: f64, t1: f64, cubics: &[[[f64; 2]; 4]]) -> Result<Vec<DrawingSegment>, String> {
    let points: Vec<Vec3> = curve.control_points.iter().map(|c| c.point()).collect::<Result<_, _>>()?;
    let size = points.iter().fold(0.0f64, |m, p| m.max(p.x.abs()).max(p.y.abs()).max(p.z.abs()));
    let at = |t: f64| -> Result<[f64; 2], String> { planar(curve.evaluate(t)?, size) };
    let (a, b) = (at(t0)?, at(t1)?);
    let weights: Vec<f64> = curve.control_points.iter().map(|c| c.w).collect();
    let rational = weights.iter().any(|w| (w - weights[0]).abs() > 1e-12 * weights[0].abs());
    // A curve whose control points all lie on the line through its ends, in
    // order along it, runs straight from one end to the other and never back
    // (its weights are positive, so it varies no more than its points): a
    // polyline a Boolean split, a conic's straight run where a plane holds a
    // cone's or cylinder's line. A bend is refused, never read as its chord.
    if straight(&trimmed_points(curve, t0, t1)?, a, b, size) {
        return Ok(vec![DrawingSegment::Line { a, b }]);
    }
    match curve.degree {
        1 => Err("the cut's edge is a polyline with a bend, which is not read here".into()),
        2 if rational => conic_segments(curve, &points, &weights, t0, t1, a, b, size),
        degree => source_span(curve, t0, t1, size, cubics)?.map(|p| vec![DrawingSegment::Cubic { p }]).ok_or_else(|| format!("the cut meets a surface in a curve (of degree {degree}) that is not a line, circle or ellipse, which has no exact outline here")),
    }
}

/// The span of one of `cubics` that `curve` from `t0` to `t1` runs along: its
/// ends and points between them lie on that Bézier, in order along it. The
/// span is cut out of the Bézier itself, so it is as exact as that one.
fn source_span(curve: &NurbsCurve, t0: f64, t1: f64, size: f64, cubics: &[[[f64; 2]; 4]]) -> Result<Option<[[f64; 2]; 4]>, String> {
    const SAMPLES: usize = 9;
    let tol = ON_PLANE * size.max(1.0);
    let run = (0..SAMPLES)
        .map(|k| planar(curve.evaluate(t0 + (t1 - t0) * k as f64 / (SAMPLES - 1) as f64)?, size))
        .collect::<Result<Vec<_>, String>>()?;
    let near = |p: &[[f64; 2]; 4]| {
        (0..2).all(|k| {
            let (lo, hi) = p.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), q| (lo.min(q[k]), hi.max(q[k])));
            run.iter().all(|q| q[k] >= lo - tol && q[k] <= hi + tol)
        })
    };
    for p in cubics.iter().filter(|p| near(p)) {
        let on: Vec<Vec<f64>> = run.iter().map(|q| cubic_parameters(p, *q, tol)).collect();
        for &from in &on[0] {
            for &to in &on[SAMPLES - 1] {
                // Each point between them further along than the last.
                let ahead = |s: f64, last: f64| if from < to { s > last && s < to } else { s < last && s > to };
                let mut last = from;
                let ordered = from != to
                    && on[1..SAMPLES - 1].iter().all(|at| match at.iter().copied().find(|&s| ahead(s, last)) {
                        Some(s) => {
                            last = s;
                            true
                        }
                        None => false,
                    });
                if ordered {
                    let (lo, hi) = (from.min(to), from.max(to));
                    let past = if lo > 0.0 { split_cubic(*p, lo).1 } else { *p };
                    let mut span = if hi < 1.0 { split_cubic(past, (hi - lo) / (1.0 - lo)).0 } else { past };
                    if from > to {
                        span.reverse();
                    }
                    return Ok(Some(span));
                }
            }
        }
    }
    Ok(None)
}

/// The parameters at which the Bézier `p` passes within `tol` of `q`: each
/// place the distance is least, a start or end within `tol` counting as 0 or 1.
fn cubic_parameters(p: &[[f64; 2]; 4], q: [f64; 2], tol: f64) -> Vec<f64> {
    const STEPS: usize = 64;
    let gap = |t: f64| {
        let c = cubic_at(p, t);
        (c[0] - q[0]).hypot(c[1] - q[1])
    };
    let mut found: Vec<f64> = [0.0, 1.0].into_iter().filter(|&t| gap(t) <= tol).collect();
    let at = |k: usize| k as f64 / STEPS as f64;
    let gaps: Vec<f64> = (0..=STEPS).map(|k| gap(at(k))).collect();
    for k in 0..=STEPS {
        if (k > 0 && gaps[k - 1] < gaps[k]) || (k < STEPS && gaps[k + 1] < gaps[k]) {
            continue;
        }
        // Golden section between the neighbours, then Newton steps on the
        // distance's slope for the last digits.
        let (mut lo, mut hi) = (at(k.saturating_sub(1)), at((k + 1).min(STEPS)));
        for _ in 0..40 {
            let (a, b) = (lo + 0.382 * (hi - lo), lo + 0.618 * (hi - lo));
            if gap(a) < gap(b) { hi = b } else { lo = a }
        }
        let mut t = 0.5 * (lo + hi);
        for _ in 0..4 {
            let c = cubic_at(p, t);
            let d = |k: usize| {
                let s = 1.0 - t;
                3.0 * (s * s * (p[1][k] - p[0][k]) + 2.0 * s * t * (p[2][k] - p[1][k]) + t * t * (p[3][k] - p[2][k]))
            };
            let (dx, dy) = (d(0), d(1));
            let speed = dx * dx + dy * dy;
            if speed == 0.0 {
                break;
            }
            let next = (t - ((c[0] - q[0]) * dx + (c[1] - q[1]) * dy) / speed).clamp(0.0, 1.0);
            if gap(next) >= gap(t) {
                break;
            }
            t = next;
        }
        let end = |e: f64| found.contains(&e) && { let (c, d) = (cubic_at(p, t), cubic_at(p, e)); (c[0] - d[0]).hypot(c[1] - d[1]) <= tol && (t - e).abs() < 0.5 };
        if gap(t) <= tol && !end(0.0) && !end(1.0) && !found.contains(&t) {
            found.push(t);
        }
    }
    found
}

/// The control points of `curve` trimmed to its part between `t0` and `t1`.
fn trimmed_points(curve: &NurbsCurve, t0: f64, t1: f64) -> Result<Vec<Vec3>, String> {
    let ([d0, d1], lo, hi) = (curve.domain()?, t0.min(t1), t0.max(t1));
    let mut part = curve.clone();
    if lo > d0 {
        part = part.split(lo)?.1;
    }
    if hi < d1 {
        part = part.split(hi)?.0;
    }
    part.control_points.iter().map(|c| c.point()).collect()
}

/// Whether every point lies on the line through `a` and `b`, the points in
/// order along it (one way or the other).
fn straight(points: &[Vec3], a: [f64; 2], b: [f64; 2], size: f64) -> bool {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let length = dx.hypot(dy);
    let tol = ON_PLANE * size.max(1.0);
    if length <= tol || points.iter().any(|p| ((p.x - a[0]) * dy - (p.y - a[1]) * dx).abs() > tol * length) {
        return false;
    }
    let along: Vec<f64> = points.iter().map(|p| ((p.x - a[0]) * dx + (p.y - a[1]) * dy) / length).collect();
    along.windows(2).all(|w| w[1] >= w[0] - tol) || along.windows(2).all(|w| w[1] <= w[0] + tol)
}

/// One span's conic, from its Bézier control points and weights: the
/// centre and conjugate semi-axes of its ellipse, `P0` at parameter `-h`
/// and `P2` at `+h` (so the parameter grows along the span).
fn span_ellipse(p: [[f64; 2]; 3], w: [f64; 3]) -> Result<([f64; 2], [f64; 2], [f64; 2]), String> {
    // The middle weight with the ends' brought to one.
    let k = w[1] / (w[0] * w[2]).sqrt();
    if k >= 1.0 - 1e-12 {
        return Err(if k > 1.0 + 1e-12 {
            "the cut meets a cone in a hyperbola, which has no exact outline here".into()
        } else {
            "the cut meets a cone in a parabola, which has no exact outline here".into()
        });
    }
    let m = [0.5 * (p[0][0] + p[2][0]), 0.5 * (p[0][1] + p[2][1])];
    let c = [(m[0] - k * k * p[1][0]) / (1.0 - k * k), (m[1] - k * k * p[1][1]) / (1.0 - k * k)];
    let s = [(m[0] + k * p[1][0]) / (1.0 + k), (m[1] + k * p[1][1]) / (1.0 + k)];
    let sine = (1.0 - k * k).sqrt();
    let u = [s[0] - c[0], s[1] - c[1]];
    let v = [(p[2][0] - p[0][0]) / (2.0 * sine), (p[2][1] - p[0][1]) / (2.0 * sine)];
    Ok((c, u, v))
}

/// A degree-2 rational edge from `t0` to `t1` (ends `a`, `b`): its spans in
/// Bézier form (each inner knot doubled), those it covers read as conics,
/// consecutive ones on one ellipse made one arc (a Boolean may have joined
/// edges on two ellipses into one).
#[allow(clippy::too_many_arguments)]
fn conic_segments(curve: &NurbsCurve, points: &[Vec3], weights: &[f64], t0: f64, t1: f64, a: [f64; 2], b: [f64; 2], size: f64) -> Result<Vec<DrawingSegment>, String> {
    let knots = &curve.knots;
    // Bézier form: knots [k0 k0 k0, k1 k1, ..., kn kn kn], span i on points 2i..2i+2.
    let spans = (points.len() - 1) / 2;
    let bezier = points.len() % 2 == 1 && knots.len() == points.len() + 3 && (0..spans.saturating_sub(1)).all(|i| knots[3 + 2 * i] == knots[4 + 2 * i]);
    if !bezier {
        return Err("the cut's conic edge is not in span-by-span form, which is not read here".into());
    }
    let (lo, hi) = (t0.min(t1), t0.max(t1));
    // Each ellipse, and where the curve comes onto it.
    let mut runs: Vec<(([f64; 2], [f64; 2], [f64; 2]), [f64; 2])> = Vec::new();
    for i in 0..spans {
        let (k0, k1) = (knots[2 + 2 * i], knots[3 + 2 * i]);
        if k1 <= lo || k0 >= hi {
            continue;
        }
        let p = [0, 1, 2].map(|j| planar(points[2 * i + j], size)).into_iter().collect::<Result<Vec<_>, _>>()?;
        let ellipse = span_ellipse([p[0], p[1], p[2]], [weights[2 * i], weights[2 * i + 1], weights[2 * i + 2]])?;
        if !runs.last().is_some_and(|&(last, _)| same_ellipse(last, ellipse, size)) {
            runs.push((ellipse, p[0]));
        }
    }
    if runs.is_empty() {
        return Err("the cut's conic edge covers no span".into());
    }
    // The arcs run as the curve's parameter grows; from t1 back when t1 < t0.
    let (from, to) = if t0 <= t1 { (a, b) } else { (b, a) };
    let mut arcs: Vec<DrawingSegment> = (0..runs.len())
        .map(|k| {
            let ((center, u, v), start) = runs[k];
            let from = if k == 0 { from } else { start };
            let to = runs.get(k + 1).map_or(to, |next| next.1);
            match circular(u, v, size) {
                Some(radius) => {
                    // A sketch arc runs counter-clockwise.
                    let ccw = u[0] * v[1] - u[1] * v[0] > 0.0;
                    let (a, b) = if ccw { (from, to) } else { (to, from) };
                    DrawingSegment::Arc { center, radius, a, b }
                }
                None => DrawingSegment::EllipseArc { center, u, v, a: from, b: to },
            }
        })
        .collect();
    if t0 > t1 {
        arcs.reverse();
    }
    Ok(arcs)
}

/// Whether two spans' conics are one ellipse turning one way: the same
/// centre, the second's points on the first, the same handedness.
fn same_ellipse(e: ([f64; 2], [f64; 2], [f64; 2]), f: ([f64; 2], [f64; 2], [f64; 2]), size: f64) -> bool {
    let (c, u, v) = e;
    let det = u[0] * v[1] - u[1] * v[0];
    let on = |p: [f64; 2]| {
        let (dx, dy) = (p[0] - c[0], p[1] - c[1]);
        let (x, y) = ((dx * v[1] - dy * v[0]) / det, (u[0] * dy - u[1] * dx) / det);
        (x * x + y * y - 1.0).abs() <= 1e-9
    };
    let tol = 1e-9 * size.max(1.0);
    let (d, w, x) = f;
    (c[0] - d[0]).abs() <= tol
        && (c[1] - d[1]).abs() <= tol
        && on([d[0] + w[0], d[1] + w[1]])
        && on([d[0] + x[0], d[1] + x[1]])
        && det.signum() == (w[0] * x[1] - w[1] * x[0]).signum()
}

