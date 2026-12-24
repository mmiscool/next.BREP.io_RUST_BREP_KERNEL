//! The tooth space a thread cuts across a gear's face, read exactly on cylinders about the
//! gear's axis rather than traced.
//!
//! A gear point at radius `r` and height `z` stands, over the motion, on one circle of the world:
//! the gear's turn keeps both. At the azimuth φ of that circle the point's place on the tool (its
//! axial coordinate s, distance ρ from the tool's axis and angle ψ about it) is fixed, and the
//! thread's phase there fixes the time, so the gear angles one turn of the thread cuts from φ are
//! an interval `g(φ) ± w(φ)`, where ρ is within the tip. The space at (r, z) is the union of these
//! over the azimuths the tip reaches: from the least `g − w` to the greatest `g + w`. Where that
//! extreme lies inside the azimuths the wall there is the envelope of a flank; where it lies at an
//! end of them, the trace of the thread's corner. The lowest height the tip reaches is the
//! space's floor, level on each cylinder, and the walls run into it smoothly in √(z − floor).
//!
//! One turn's space runs on above the face, whatever its neighbours do, so slices read alike at
//! every radius: teeth that come to a point below the face are left to the cut of the
//! neighbouring space.

use super::{gear_frame, RingBlank, ThreadTool, AIR_STEP};
use crate::{TwoTurns, Vec3};
use std::f64::consts::{PI, TAU};

/// Points of a wall, read as one cubic or shared between the corner's trace and the flank's
/// envelope (neither fewer than `LEAST`), and of the floor.
const WALL: usize = 56;
const LEAST: usize = 14;
const FLOOR: usize = 12;
/// How far up, as multiples of the wall's run in √height to the air over the face, a join of the
/// corner's trace and the flank's envelope that leaves some slices is followed.
const RAISED: [f64; 5] = [1.1, 1.2, 1.3, 1.4, 1.5];
/// How far past the middle of a tooth its cell divider stands, as a share of the pitch.
const PAST_MIDDLE: f64 = 0.02;

/// A tooth space and what the cell about it needs.
pub(super) struct FaceSpace {
    pub solid: crate::BrepSolid,
    /// At each radius asked for, the angle of the cell divider after the space.
    pub dividers: Vec<f64>,
    /// Whether the next space crosses this one below the blank's face, so the cell must be cut
    /// by it too.
    pub pointed: bool,
}

/// The two walls: the one at the least angle and the one at the greatest.
#[derive(Clone, Copy, PartialEq)]
enum Side {
    Low,
    High,
}

struct Reader<'a> {
    tool: &'a ThreadTool,
    /// The gear's frame.
    o: Vec3,
    d: Vec3,
    e1: Vec3,
    e2: Vec3,
    across: Vec3,
    /// Gear angle per radian of the tool's turn, and per unit along the thread's axis.
    turn: f64,
    along: f64,
}

/// What a point of the world reads on the tool, with each reading's rate in azimuth.
struct Reading {
    s: f64,
    rho: f64,
    /// The tip's slack (positive within) and its rate.
    tip: (f64, f64),
    /// The middle of the cut's interval and its rate.
    middle: (f64, f64),
    /// Its half-width and its rate.
    half: (f64, f64),
}

impl Reader<'_> {
    /// `near`: the angle about the tool the reading's is taken nearest to.
    fn read(&self, r: f64, z: f64, azimuth: f64, near: f64) -> Reading {
        let radial = self.e1.scale(azimuth.cos()).add(self.e2.scale(azimuth.sin()));
        let rate = self.d.cross(radial).scale(r);
        let q = self.o.add(radial.scale(r)).add(self.d.scale(z)).sub(self.tool.axis_point);
        let axis = self.tool.axis_direction;
        let (s, ds) = (q.dot(axis), rate.dot(axis));
        let (u, v) = (q.dot(self.tool.reference), q.dot(self.across));
        let (du, dv) = (rate.dot(self.tool.reference), rate.dot(self.across));
        let rho = u.hypot(v);
        let drho = (u * du + v * dv) / rho;
        let angle = v.atan2(u);
        let angle = angle + TAU * ((near - angle) / TAU).round();
        let dangle = (u * dv - v * du) / (rho * rho);
        let outward = (rho - self.tool.pitch_radius - self.tool.taper * s, drho - self.tool.taper * ds);
        Reading {
            s,
            rho,
            tip: (self.tool.tip - outward.0, -outward.1),
            middle: (azimuth + self.turn * angle - self.along * s, 1.0 + self.turn * dangle - self.along * ds),
            half: (self.along.abs() * (self.tool.half_width - self.tool.flank_tan * outward.0), -self.along.abs() * self.tool.flank_tan * outward.1),
        }
    }
}

/// Where `f` changes sign between `a`, where it holds, and `b`, where it does not.
fn bisect(f: impl Fn(f64) -> bool, a: f64, b: f64) -> f64 {
    let (mut a, mut b) = (a, b);
    for _ in 0..64 {
        let m = 0.5 * (a + b);
        if m == a || m == b {
            break;
        }
        if f(m) {
            a = m;
        } else {
            b = m;
        }
    }
    0.5 * (a + b)
}

/// The space on the cylinder of radius `r`.
struct Slice<'a> {
    reader: &'a Reader<'a>,
    r: f64,
    /// The floor's height, and the azimuth and angle about the tool where the tip reaches it.
    floor: f64,
    foot: f64,
    near: f64,
    /// The turns from the foot, before it and after, just past the tip's reach at the top.
    reach: (f64, f64),
    /// √(top − floor).
    height: f64,
}

impl<'a> Slice<'a> {
    fn new(reader: &'a Reader<'a>, r: f64, face: f64, top: f64) -> Result<Self, String> {
        // The azimuths at which the thread's tip holds the face, between the tool's ends: one run.
        const N: usize = 1440;
        let azimuth = |k: usize| TAU * k as f64 / N as f64;
        let slack: Vec<f64> = (0..N)
            .map(|k| {
                let at = reader.read(r, face, azimuth(k), 0.0);
                if at.s >= reader.tool.start && at.s <= reader.tool.end { at.tip.0 } else { f64::NEG_INFINITY }
            })
            .collect();
        let starts = (0..N).filter(|&k| slack[k] > 0.0 && slack[(k + N - 1) % N] <= 0.0).count();
        if starts != 1 {
            return Err(format!("the thread crosses the face {starts} times at r = {r}"));
        }
        let best = (0..N).max_by(|&a, &b| slack[a].total_cmp(&slack[b])).unwrap_or(0);
        let step = TAU / N as f64;
        let near = {
            let radial = reader.e1.scale(azimuth(best).cos()).add(reader.e2.scale(azimuth(best).sin()));
            let q = reader.o.add(radial.scale(r)).add(reader.d.scale(face)).sub(reader.tool.axis_point);
            q.dot(reader.across).atan2(q.dot(reader.tool.reference))
        };
        // The deepest azimuth at a height: the tip's slack is greatest there.
        let deepest = |z: f64, about: f64| -> Result<f64, String> {
            let rate = |a: f64| reader.read(r, z, a, near).tip.1;
            let mut span = 2.0 * step;
            while !(rate(about - span) > 0.0 && rate(about + span) < 0.0) {
                span *= 1.5;
                if span > 0.5 {
                    return Err(format!("the tip's lowest reach at r = {r} is not found"));
                }
            }
            Ok(bisect(|a| rate(a) > 0.0, about - span, about + span))
        };
        let (mut low, mut high, mut foot) = (face, face, deepest(face, azimuth(best))?);
        let depth = reader.tool.tip + reader.tool.root;
        while reader.read(r, low, foot, near).tip.0 > 0.0 {
            high = low;
            low -= 0.25 * depth;
            foot = deepest(low, foot)?;
            if face - low > 4.0 * depth {
                return Err(format!("the thread has no floor at r = {r}"));
            }
        }
        for _ in 0..64 {
            let m = 0.5 * (low + high);
            if m == low || m == high {
                break;
            }
            foot = deepest(m, foot)?;
            if reader.read(r, m, foot, near).tip.0 > 0.0 { high = m } else { low = m }
        }
        let floor = 0.5 * (low + high);
        if !(top - floor > 1e-3 * depth) {
            return Err(format!("the thread does not reach below the face at r = {r}"));
        }
        let slice = Slice { reader, r, floor, foot, near, reach: (0.0, 0.0), height: (top - floor).sqrt() };
        // Out past the ends of the tip's reach at the top, which holds those lower down.
        // (Walked, not leapt: the cylinder may meet the tool again a little farther round.)
        let reach = |sign: f64| {
            (1..N / 4)
                .map(|k| sign * step * k as f64)
                .find(|&a| reader.read(r, top, foot + a, near).tip.0 <= 0.0)
                .ok_or_else(|| format!("the thread runs along the cylinder of radius {r}"))
        };
        let slice = Slice { reach: (reach(-1.0)?, reach(1.0)?), ..slice };
        // All of what is read is the thread itself: between its ends, and outside its root where
        // the blank is.
        for z in [face, top] {
            let (a, b) = slice.ends((z - floor).sqrt());
            for k in 0..=16 {
                let at = reader.read(r, z, a + (b - a) * k as f64 / 16.0, near);
                let over = at.rho - reader.tool.pitch_radius - reader.tool.taper * at.s;
                if !(at.s > reader.tool.start && at.s < reader.tool.end) || (z == face && over < -reader.tool.root) || at.half.0 <= 0.0 {
                    return Err(format!("the cut at r = {r} meets more of the thread than its flanks and tip"));
                }
            }
        }
        Ok(slice)
    }

    /// The azimuths the tip reaches at height `floor + q²`.
    fn ends(&self, q: f64) -> (f64, f64) {
        if q == 0.0 {
            return (self.foot, self.foot);
        }
        let holds = |a: f64| self.reader.read(self.r, self.floor + q * q, a, self.near).tip.0 > 0.0;
        (bisect(holds, self.foot, self.foot + self.reach.0), bisect(holds, self.foot, self.foot + self.reach.1))
    }

    /// The wall's angle at height `floor + q²`, and whether the thread's corner makes it.
    fn wall(&self, side: Side, q: f64) -> (f64, bool) {
        let sign = if side == Side::High { 1.0 } else { -1.0 };
        let (a, b) = self.ends(q);
        // Outward: the wall's reach at an azimuth, and its rate.
        let out = |f: f64| {
            let at = self.reader.read(self.r, self.floor + q * q, f, self.near);
            (sign * at.middle.0 + at.half.0, sign * at.middle.1 + at.half.1)
        };
        if a == b {
            return (sign * out(a).0, true);
        }
        const N: usize = 12;
        let at = |k: usize| a + (b - a) * k as f64 / N as f64;
        let reads: Vec<(f64, f64)> = (0..=N).map(|k| out(at(k))).collect();
        let mut best = if reads[0].0 > reads[N].0 { (reads[0].0, true) } else { (reads[N].0, true) };
        for k in 0..N {
            if reads[k].1 > 0.0 && reads[k + 1].1 < 0.0 {
                let top = out(bisect(|f| out(f).1 > 0.0, at(k), at(k + 1))).0;
                if top > best.0 {
                    best = (top, false);
                }
            }
        }
        (sign * best.0, best.1)
    }

    /// Where, in q, a wall passes from the corner's trace to the flank's envelope, below the top.
    fn join(&self, side: Side) -> Option<f64> {
        const N: usize = 32;
        let at = |k: usize| self.height * k as f64 / N as f64;
        let k = (1..=N).find(|&k| !self.wall(side, at(k)).1)?;
        ((k + 1)..=N).all(|j| !self.wall(side, at(j)).1).then(|| bisect(|q| self.wall(side, q).1, at(k - 1), at(k)))
    }

    fn point(&self, angle: f64, z: f64) -> Vec3 {
        let e = self.reader;
        e.o.add(e.e1.scale(self.r * angle.cos())).add(e.e2.scale(self.r * angle.sin())).add(e.d.scale(z))
    }

    /// A wall's points from the floor up; where `join` is given, the corner's trace below it, of
    /// as many points as it says, and the flank's envelope above read apart.
    fn wall_points(&self, side: Side, join: Option<(f64, usize)>) -> Vec<Vec<Vec3>> {
        let run = |from: f64, to: f64, n: usize| -> Vec<Vec3> {
            (0..=n)
                .map(|k| {
                    let q = from + (to - from) * k as f64 / n as f64;
                    self.point(self.wall(side, q).0, self.floor + q * q)
                })
                .collect()
        };
        match join {
            Some((q, n)) => vec![run(0.0, q, n), run(q, self.height, WALL - n)],
            None => vec![run(0.0, self.height, WALL)],
        }
    }

    /// The middle of the tooth after the space: of its top on the face, or its crest where the
    /// next space crosses this one below it (then `true`).
    fn tooth_middle(&self, face: f64, pitch: f64) -> Result<(f64, bool), String> {
        let gap = |q: f64| self.wall(Side::Low, q).0 + pitch - self.wall(Side::High, q).0;
        let q = (face - self.floor).sqrt();
        if gap(q) > 0.0 {
            return Ok((self.wall(Side::High, q).0 + 0.5 * gap(q), false));
        }
        if !(gap(0.0) > 0.0) {
            return Err(format!("the spaces run into each other at their floors at r = {}", self.r));
        }
        Ok((self.wall(Side::High, bisect(|q| gap(q) > 0.0, 0.0, q)).0, true))
    }
}

/// A cubic through points evenly spaced in its parameter, so slices' curves share their knots.
fn cubic(points: &[Vec3]) -> Result<crate::NurbsCurve, String> {
    let parameters: Vec<f64> = (0..points.len()).map(|i| i as f64 / (points.len() - 1) as f64).collect();
    crate::interpolate_curve(points, 3, &parameters)
}

/// The space one turn of `tool` cuts across the face of `blank`, read on cylinders at `radii`
/// (the first inside the ring and the last outside it, each put on a plane for the loft's caps).
/// `Err` where the tool and motion are not a thread turning in mesh with `teeth` teeth over the
/// whole gear, or its cut is not one crossing of the face by its flanks and tip alone.
pub(super) fn face_space(tool: &ThreadTool, motion: &TwoTurns, blank: &RingBlank, teeth: usize, radii: &[f64]) -> Result<FaceSpace, String> {
    tool.check()?;
    let unit = |v: Vec3| v.normalized();
    let (axis, turned) = (unit(tool.axis_direction)?, unit(motion.axes[0].1)?);
    let off = motion.axes[0].0.sub(tool.axis_point);
    let size = tool.reach();
    if axis.sub(turned).length() > 1e-12 || off.sub(axis.scale(off.dot(axis))).length() > 1e-12 * size {
        return Err("the tool does not turn about its own axis".into());
    }
    let turn = motion.rates[1] / motion.rates[0];
    let pitch = TAU / teeth as f64;
    if !((turn.abs() - pitch / TAU).abs() < 1e-12 && (motion.to - motion.from) * motion.rates[1].abs() >= TAU * (1.0 - 1e-12)) {
        return Err("the turns do not mesh over the whole gear".into());
    }
    let (o, d, e1, e2) = gear_frame(motion);
    let reader = Reader { tool, o, d, e1, e2, across: tool.axis_direction.cross(tool.reference), turn, along: turn * TAU / tool.lead };
    let air = AIR_STEP * (tool.tip + tool.root);
    if radii.len() < 4 {
        return Err("a space needs four slices or more".into());
    }
    // The two ends, clear of the ring, only close the loft: each is its neighbour's slice put on
    // a plane (the thread may not cross their own cylinders, or cross them otherwise).
    let last = radii.len() - 1;
    let read = |k: usize| radii[k.clamp(1, last - 1)];
    let sliced = |raised: f64| -> Result<Vec<Slice>, String> {
        (0..=last)
            .map(read)
            .map(|r| {
                let slice = Slice::new(&reader, r, blank.face_at(r), blank.face_at(r) + air)?;
                if raised == 1.0 { Ok(slice) } else { Slice::new(&reader, r, blank.face_at(r), slice.floor + (raised * slice.height).powi(2)) }
            })
            .collect()
    };
    // Where a wall passes from the corner's trace to a flank's envelope its curvature jumps, so the
    // two are faces of their own where every slice has both. A join some slices have within the
    // air over the face and others do not is sought on all of them, higher up; a wall whose join
    // is not found so is one face.
    let joins = |slices: &[Slice], side: Side| -> Vec<Option<f64>> { slices.iter().map(|s| s.join(side)).collect() };
    // (One at the very top would leave a flank with no height there.)
    let partial = |slices: &[Slice], joins: &[Option<f64>]| {
        joins.iter().any(Option::is_some) && joins.iter().zip(slices).any(|(j, s)| j.is_none_or(|q| q > 0.98 * s.height))
    };
    let mut slices = sliced(1.0)?;
    let (mut low, mut high) = (joins(&slices, Side::Low), joins(&slices, Side::High));
    if partial(&slices, &low) || partial(&slices, &high) {
        for raised in RAISED {
            let Ok(next) = sliced(raised) else { break };
            let (a, b) = (joins(&next, Side::Low), joins(&next, Side::High));
            if !(partial(&next, &a) || partial(&next, &b)) {
                (slices, low, high) = (next, a, b);
                break;
            }
        }
    }
    if crate::debug_flag!("BREP_DEBUG_THREAD_SMOOTH") {
        for (name, joins) in [("low", &low), ("high", &high)] {
            let shares: Vec<String> = joins.iter().zip(&slices).map(|(j, s)| j.map_or("none".into(), |q| format!("{:.3}", q / s.height))).collect();
            eprintln!("threadSweep: the {name} wall's joins stand at {}", shares.join(" "));
        }
    }
    // The joins, with the points of the corner's trace below them.
    let shared = |joins: Vec<Option<f64>>| -> Option<(Vec<f64>, usize)> {
        if partial(&slices, &joins) {
            return None;
        }
        let joins = joins.into_iter().collect::<Option<Vec<f64>>>()?;
        let share = joins.iter().zip(&slices).map(|(q, s)| q / s.height).sum::<f64>() / joins.len() as f64;
        Some((joins, ((WALL as f64 * share).round() as usize).clamp(LEAST, WALL - LEAST)))
    };
    let (low, high) = (shared(low), shared(high));
    let mut sections: Vec<Vec<Vec<Vec3>>> = Vec::with_capacity(slices.len());
    let (mut dividers, mut pointed) = (Vec::with_capacity(slices.len()), false);
    let mut before: Option<f64> = None;
    for (k, slice) in slices.iter().enumerate() {
        let (left, right) = (slice.wall(Side::Low, 0.0).0, slice.wall(Side::High, 0.0).0);
        if before.is_some_and(|b| (b - left).abs() > 0.5 * pitch) || !(right > left) {
            return Err(format!("the space turns too far between slices at r = {}", slice.r));
        }
        before = Some(left);
        let mut pieces: Vec<Vec<Vec3>> = slice.wall_points(Side::Low, low.as_ref().map(|(j, n)| (j[k], *n)));
        pieces.reverse();
        pieces.iter_mut().for_each(|p| p.reverse());
        pieces.push((0..=FLOOR).map(|i| slice.point(left + (right - left) * i as f64 / FLOOR as f64, slice.floor)).collect());
        pieces.extend(slice.wall_points(Side::High, high.as_ref().map(|(j, n)| (j[k], *n))));
        sections.push(pieces);
        let (middle, crest) = slice.tooth_middle(blank.face_at(slice.r), pitch)?;
        dividers.push(middle + PAST_MIDDLE * pitch);
        pointed |= crest;
    }
    // The ends on planes square to the radius through their middle, clear of the ring.
    for (k, outer) in [(0, false), (last, true)] {
        let count = sections[k].iter().map(Vec::len).sum::<usize>();
        let sum = sections[k].iter().flatten().fold(Vec3::new(0.0, 0.0, 0.0), |a, q| a.add(*q));
        let flat = |q: Vec3| {
            let rel = q.sub(o);
            rel.sub(d.scale(rel.dot(d)))
        };
        let normal = unit(flat(sum.scale(1.0 / count as f64)))?;
        let widest = sections[k].iter().flatten().map(|&q| flat(q).dot(normal) / flat(q).length()).fold(1.0, f64::min);
        let distance = if outer { radii[k] } else { radii[k].min(blank.inner * widest * (1.0 - 1e-9)) };
        if !(widest > (0.25 * PI).cos()) || (outer && distance <= blank.outer) {
            return Err("an end slice cannot be laid on a plane clear of the ring".into());
        }
        for q in sections[k].iter_mut().flatten() {
            let along = flat(*q);
            *q = q.add(along.scale(distance / along.dot(normal) - 1.0));
        }
    }
    let profiles: Vec<Vec<crate::NurbsCurve>> = sections
        .iter()
        .map(|pieces| {
            let mut curves: Vec<crate::NurbsCurve> = pieces.iter().map(|p| cubic(p)).collect::<Result<_, _>>()?;
            let (from, to) = (pieces[pieces.len() - 1][pieces[pieces.len() - 1].len() - 1], pieces[0][0]);
            curves.push(crate::make_line(from, to)?);
            Ok(curves)
        })
        .collect::<Result<_, String>>()?;
    let solid = crate::loft_topology::loft_profile_brep_broken(&profiles, &[1, profiles.len() - 2]).map_err(|e| e.to_string())?;
    Ok(FaceSpace { solid, dividers, pointed })
}

