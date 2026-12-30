//! `BREP_SWEEP_RIGID_TWIST_EXACT` (default on): a section kept where it is drawn and twisted along
//! a straight path is carried by the screw itself.
//!
//! The station loft joins the turned sections by cubics. An arc about the axis then leaves its
//! cylinder between the stations, a point 5 mm out by some 1e-5 mm at sixteen stations a quarter
//! turn: more than the resolution, so a neighbour's true wall crosses it many times over where the
//! two should be one. [`sweep_straight_twist`] bounds how far it stands from the true motion.
//!
//! One row of walls, a wall for each curve of the section, as the loft has them. The body is taken
//! only where it is shown to be that motion. The section lies in one plane and does not meet itself
//! there, all its points rise together, and at every height they are turned by one linear map nearer
//! to a rotation than any two of them could notice: so no wall meets another. That the stored walls,
//! their edges and trims and the caps are this construction is read off their control points
//! ([`misfit`]); whatever errors can add up are added. The volume is a check of the whole and proves
//! nothing of the parts. On any doubt, and for any body the loft would have written otherwise, the loft
//! is built as before.
use super::*;
use crate::NurbsSurface;

/// How far a wall may stand from the true motion, as a share of the section's reach, and the volume
/// from the section's, as a share of it.
const WALL: f64 = 4e-9;
const VOLUME: f64 = 1e-9;

/// The way of a sweep: its start, its direction and its length.
struct Way {
    start: Vec3,
    up: Vec3,
    length: f64,
}

impl Way {
    /// Of a path that is one straight line from end to end at one pace, and nothing else: whatever is
    /// refused of other paths is refused by the lane that reads them.
    fn of(path: &NurbsCurve) -> Option<Self> {
        let [from, to] = path.control_points.as_slice() else { return None };
        if path.degree != 1 || path.knots != [0.0, 0.0, 1.0, 1.0] || from.w != 1.0 || to.w != 1.0 {
            return None;
        }
        let (start, along) = (from.point().ok()?, to.point().ok()?.sub(from.point().ok()?));
        Some(Self { start, up: along.normalized().ok()?, length: along.length() })
    }

    fn level(&self, point: Vec3) -> f64 {
        point.sub(self.start).dot(self.up)
    }

    /// `point` seen from the axis, square to it.
    fn out(&self, point: Vec3) -> Vec3 {
        point.sub(self.start).sub(self.up.scale(self.level(point)))
    }
}

fn mapped(curve: &NurbsCurve, to: impl Fn(Vec3) -> Vec3) -> Option<NurbsCurve> {
    let poles = curve.control_points.iter().map(|pole| Some(Vec4::from_point(to(pole.point().ok()?), pole.w))).collect::<Option<Vec<_>>>()?;
    NurbsCurve::new(curve.degree, curve.knots.clone(), poles).ok()
}

/// The section moved into the plane square to the way at its start, its reach from the axis, and how
/// far it was moved. `None` unless its curves join end to end and it is shown not to
/// meet itself in that plane: read in the plane's own two coordinates, for two curves that cross there
/// can miss each other by a hair of height.
fn flat(profile: &[NurbsCurve], way: &Way) -> Option<(Vec<NurbsCurve>, f64, f64)> {
    let mut reach = 0.0f64;
    let mut off = 0.0f64;
    for pole in profile.iter().flat_map(|curve| &curve.control_points) {
        // The reach is read off the control hull, which holds the curve while the weights are positive.
        if !(pole.w > 0.0) {
            return None;
        }
        let point = pole.point().ok()?;
        reach = reach.max(way.out(point).length());
        off = off.max(way.level(point).abs());
    }
    let band = 128.0 * f64::EPSILON * way.length.max(way.start.length()).max(reach);
    if !(reach > 0.0 && off <= band) {
        return None;
    }
    let section = profile.iter().map(|curve| mapped(curve, |point| way.start.add(way.out(point)))).collect::<Option<Vec<_>>>()?;
    for (at, curve) in section.iter().enumerate() {
        let next = &section[(at + 1) % section.len()];
        let [end, start] = [curve.control_points.last()?, next.control_points.first()?].map(|pole| pole.point().ok());
        if end?.sub(start?).length() > band {
            return None;
        }
    }
    let x = way.up.perpendicular().ok()?;
    let y = way.up.cross(x);
    let plan = section.iter().map(|curve| mapped(curve, |point| Vec3::new(way.out(point).dot(x), way.out(point).dot(y), 0.0))).collect::<Option<Vec<_>>>()?;
    crate::solid_sweep::section_is_simple(&plan, Vec3::Z, reach).then_some((section, reach, off))
}

/// The farthest a pole of `is` stands from where it is meant to be. `None` where the two do not have
/// one basis: the same degree, knots and weights to the last bit, without which poles that agree do not
/// say that the curves do. While the weights are positive no point of the one is farther from its like.
fn apart(is: &NurbsCurve, meant: &NurbsCurve) -> Option<f64> {
    let one_basis = is.degree == meant.degree && is.knots == meant.knots && is.control_points.len() == meant.control_points.len();
    one_basis.then(|| most(is.control_points.iter().zip(&meant.control_points).map(|(is, meant)| off(is, meant)))).flatten()
}

fn off(is: &Vec4, meant: &Vec4) -> Option<f64> {
    (is.w == meant.w).then_some(is.point().ok()?.sub(meant.point().ok()?).length())
}

fn most(mut of: impl Iterator<Item = Option<f64>>) -> Option<f64> {
    of.try_fold(0.0f64, |most, one| one.filter(|one| one.is_finite()).map(|one| most.max(one)))
}

/// The motion as the walls have it: at each column of their poles the height, and the linear map that
/// turns the section there, by its two entries.
struct Motion {
    columns: Vec<[f64; 3]>,
    /// The most it leaves the true motion by, for a point no farther out than the one it was read from.
    off: f64,
}

impl Motion {
    /// Read off `path`, the way of the pole that starts `out` from the axis. A spline of degree 2m + 1
    /// whose spans join to order m is told, span by span, by the point and m derivatives at its joints.
    /// They are compared with the true motion's: a j-th derivative that is off by e at an end moves the
    /// span by e hʲ / j! at most. To that the remainder is added by which the interpolant of the true
    /// ones leaves the motion, (turn / 2)^(2m + 2) / (2m + 2)! of the distance from the axis.
    fn of(path: &NurbsCurve, out: Vec3, way: &Way, angle: f64) -> Option<Self> {
        let order = (path.degree.checked_sub(1)?) / 2;
        let mut joints = path.knots.clone();
        joints.dedup();
        let [first, inner @ .., last] = joints.as_slice() else { return None };
        let times = |knot: &f64, times: usize| std::iter::repeat_n(*knot, times);
        let shape = times(first, 2 * order + 2).chain(inner.iter().flat_map(|knot| times(knot, order + 1))).chain(times(last, 2 * order + 2));
        if path.degree != 2 * order + 1 || !shape.eq(path.knots.iter().copied()) || path.control_points.iter().any(|pole| pole.w != path.control_points[0].w) {
            return None;
        }
        let (turn, pace) = (angle / (last - first), way.length / (last - first));
        let longest = joints.windows(2).map(|ends| ends[1] - ends[0]).fold(0.0, f64::max);
        let mut joint_off = 0.0f64;
        for &at in &joints {
            let is = path.derivatives(at, order).ok()?;
            let (mut off, mut share) = (0.0, 1.0);
            for (j, is) in is.iter().enumerate() {
                // Each derivative of the turning is a quarter turn on.
                let mut meant = out.rotate_about(way.up, turn * (at - first) + j as f64 * std::f64::consts::FRAC_PI_2).scale(turn.powi(j as i32));
                match j {
                    0 => meant = way.start.add(meant).add(way.up.scale(pace * (at - first))),
                    1 => meant = meant.add(way.up.scale(pace)),
                    _ => {}
                }
                off += is.sub(meant).length() * share;
                share *= longest / (j + 1) as f64;
            }
            joint_off = joint_off.max(off);
        }
        let remainder = (1..=2 * order + 2).fold(out.length(), |rest, k| rest * 0.5 * turn.abs() * longest / k as f64);

        let square = out.dot(out);
        let mut columns: Vec<[f64; 3]> = Vec::with_capacity(path.control_points.len());
        for pole in &path.control_points {
            let point = pole.point().ok()?;
            let there = way.out(point);
            columns.push([way.level(point), there.dot(out) / square, there.dot(way.up.cross(out)) / square]);
        }
        // Each height is passed once.
        let rises = columns.windows(2).all(|two| two[1][0] > two[0][0]);
        // Both ends of a span count.
        rises.then_some(Self { columns, off: 2.0 * joint_off + remainder })
    }

    /// The poles of the way of `point`.
    fn way_of(&self, point: Vec3, way: &Way) -> Vec<Vec3> {
        let out = way.out(point);
        let across = way.up.cross(out);
        self.columns.iter().map(|[level, along, over]| way.start.add(way.up.scale(*level)).add(out.scale(*along)).add(across.scale(*over))).collect()
    }
}

/// The four sides of a wall as the loft runs round it, each a straight line in the wall's parameters
/// from corner to corner, and whether its edge is run forward.
fn sides([u0, u1]: [f64; 2], [v0, v1]: [f64; 2]) -> [([[f64; 2]; 2], bool); 4] {
    [([[u0, v0], [u1, v0]], true), ([[u1, v0], [u1, v1]], true), ([[u1, v1], [u0, v1]], false), ([[u0, v1], [u0, v0]], false)]
}

fn is_line(trim: &NurbsCurve, ends: [[f64; 2]; 2]) -> bool {
    let poles = trim.control_points.iter().map(|pole| [pole.x, pole.y, pole.z, pole.w]);
    trim.degree == 1 && trim.knots[0] == trim.knots[1] && trim.knots[2] == trim.knots[3] && poles.eq(ends.map(|[u, v]| [u, v, 0.0, 1.0]))
}

/// The curve in space that `trim` is on the plane `surface`, and what a plane that is not quite one may
/// add to that.
fn lifted(trim: &NurbsCurve, surface: &NurbsSurface) -> Option<(NurbsCurve, f64)> {
    let [low, high] = surface.control_points.as_slice() else { return None };
    let ([a, b], [c, d]) = (low.as_slice(), high.as_slice()) else { return None };
    if surface.degree_u != 1 || surface.degree_v != 1 || [a, b, c, d].iter().any(|pole| pole.w != 1.0) {
        return None;
    }
    let ([u0, u1], [v0, v1]) = (surface.domain_u().ok()?, surface.domain_v().ok()?);
    let corner = a.point().ok()?;
    let (along, over) = (c.point().ok()?.sub(corner), b.point().ok()?.sub(corner));
    let bent = d.point().ok()?.sub(corner).sub(along).sub(over).length();
    let share = |at: Vec3| [(at.x - u0) / (u1 - u0), (at.y - v0) / (v1 - v0)];
    let far = trim.control_points.iter().filter_map(|pole| pole.point().ok()).flat_map(share).fold(1.0f64, |far, share| far.max(share.abs()));
    let space = mapped(trim, |at| { let [u, v] = share(at); corner.add(along.scale(u)).add(over.scale(v)) })?;
    Some((space, bent * far * far))
}

/// By how much `solid` misses `section` carried up the way while it turns by `angle`: every pole of its
/// walls, of the edges and of the caps' trims is compared with the place the motion gives for the
/// section's own pole, so that no part is judged by another. It is read as the loft writes it, wall by
/// wall and side by side; `None` for whatever is written otherwise.
fn misfit(solid: &BrepSolid, section: &[NurbsCurve], way: &Way, angle: f64) -> Option<f64> {
    // The loft runs a section that goes round the other way backward, its walls still in the order given.
    let backward = section.iter().map(|curve| curve.reversed().ok()).collect::<Option<Vec<_>>>()?;
    let read = [misfit_as_run(solid, section, false, way, angle), misfit_as_run(solid, &backward, true, way, angle)];
    read.into_iter().flatten().min_by(f64::total_cmp)
}

fn misfit_as_run(solid: &BrepSolid, feet: &[NurbsCurve], backward: bool, way: &Way, angle: f64) -> Option<f64> {
    let [shell] = solid.shells.as_slice() else { return None };
    let (walls, caps) = shell.faces.split_at_checked(feet.len())?;
    let [low, high] = caps else { return None };
    if !walls.iter().all(|wall| wall.same_sense) || low.same_sense || !high.same_sense {
        return None;
    }

    // The motion is read off the way of the pole farthest out.
    let mut far: Option<(Vec3, &NurbsSurface, usize)> = None;
    for (wall, foot) in walls.iter().zip(feet) {
        for (at, pole) in foot.control_points.iter().enumerate() {
            let out = way.out(pole.point().ok()?);
            if far.is_none_or(|(far, ..)| out.length() > far.length()) {
                far = Some((out, &wall.surface, at));
            }
        }
    }
    let (out, surface, at) = far?;
    let path = NurbsCurve::new(surface.degree_v, surface.knots_v.clone(), surface.control_points.get(at)?.clone()).ok()?;
    let motion = Motion::of(&path, out, way, angle)?;

    let edges: rustc_hash::FxHashMap<u64, &crate::topology::EdgeRecord> = solid.edges.iter().map(|edge| (edge.id, edge)).collect();
    let corners: rustc_hash::FxHashMap<u64, Vec3> = solid.vertices.iter().map(|vertex| (vertex.id, vertex.point)).collect();
    // An edge's own curve, used from end to end, and its two corners.
    let edge = |coedge: &crate::CoedgeRecord, forward: bool, meant: &NurbsCurve| {
        let edge = *edges.get(&coedge.edge_id)?;
        if coedge.forward != forward || edge.degenerate || edge.curve.domain().ok()? != [edge.t0, edge.t1] {
            return None;
        }
        let ends = [(edge.start_vertex_id, meant.control_points.first()?), (edge.end_vertex_id, meant.control_points.last()?)];
        let ends = ends.into_iter().map(|(corner, pole)| Some(corners.get(&corner)?.sub(pole.point().ok()?).length()));
        most(ends.chain([apart(&edge.curve, meant)]))
    };
    let raised = |foot: &NurbsCurve| mapped(foot, |point| way.start.add(way.up.scale(way.length)).add(way.out(point).rotate_about(way.up, angle)));
    let heads = feet.iter().map(raised).collect::<Option<Vec<_>>>()?;

    let mut parts: Vec<Option<f64>> = Vec::new();
    for ((wall, foot), head) in walls.iter().zip(feet).zip(&heads) {
        let surface = &wall.surface;
        let one_basis = surface.degree_u == foot.degree && surface.knots_u == foot.knots && surface.control_points.len() == foot.control_points.len();
        if !one_basis || surface.degree_v != path.degree || surface.knots_v != path.knots {
            return None;
        }
        for (row, pole) in surface.control_points.iter().zip(&foot.control_points) {
            let meant = motion.way_of(pole.point().ok()?, way);
            parts.push(most(row.iter().zip(meant).map(|(is, meant)| off(is, &Vec4::from_point(meant, pole.w)))));
        }
        let upright = |pole: &Vec4| {
            let poles = motion.way_of(pole.point().ok()?, way).into_iter().map(|at| Vec4::from_point(at, 1.0)).collect();
            NurbsCurve::new(path.degree, path.knots.clone(), poles).ok()
        };
        let borders = [foot, &upright(foot.control_points.last()?)?, head, &upright(foot.control_points.first()?)?];
        let [ring] = wall.loops.as_slice() else { return None };
        if ring.coedges.len() != borders.len() {
            return None;
        }
        let sides = sides(surface.domain_u().ok()?, surface.domain_v().ok()?);
        for ((coedge, (ends, forward)), border) in ring.coedges.iter().zip(sides).zip(borders) {
            parts.push(is_line(&coedge.pcurve, ends).then(|| edge(coedge, forward, border)).flatten());
        }
    }

    // A cap's trims are its rim seen in its plane, the low one's run backward.
    for (cap, rims, forward) in [(low, feet, false), (high, heads.as_slice(), true)] {
        let [ring] = cap.loops.as_slice() else { return None };
        if ring.coedges.len() != rims.len() {
            return None;
        }
        for (at, coedge) in ring.coedges.iter().enumerate() {
            let rim = &rims[if forward == backward { rims.len() - 1 - at } else { at }];
            let run = if forward { rim.clone() } else { rim.reversed().ok()? };
            let (trim, bent) = lifted(&coedge.pcurve, &cap.surface)?;
            parts.push(apart(&trim, &run).map(|trim| trim + bent));
            parts.push(edge(coedge, forward, rim));
        }
    }
    Some(motion.off + most(parts.into_iter())?)
}

pub(super) fn sweep(profile: &[NurbsCurve], path: &NurbsCurve, angle: f64, tolerance: f64) -> Option<SweptChain> {
    if !crate::switch!("BREP_SWEEP_RIGID_TWIST_EXACT", true) {
        return None;
    }
    let swept = carried(profile, path, angle, tolerance);
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("sweep: rigid twist {}", if swept.is_some() { "carried by the screw" } else { "left to the station loft" });
    }
    swept
}

fn carried(profile: &[NurbsCurve], path: &NurbsCurve, angle: f64, tolerance: f64) -> Option<SweptChain> {
    let way = Way::of(path)?;
    let (section, reach, moved) = flat(profile, &way)?;
    let tolerance = tolerance.min(WALL * reach);
    let mut swept = sweep_straight_twist(&section, path, angle, tolerance, true)?;
    let misfit = misfit(&swept.solid, &section, &way, angle)?;
    let report = swept.report.as_mut()?;
    report.wall_deviation = moved + misfit;
    (report.wall_deviation <= tolerance && report.volume_residual <= VOLUME * report.ideal_volume && swept.solid.validate().is_empty()).then_some(swept)
}

