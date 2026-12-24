//! Turned bodies: a solid whose every face is a full turn about one axis,
//! read as the flat profile that is turned.
//!
//! The profile lies in the half plane `(r, z)`: `r` the distance from the
//! axis, `z` the height along it. A flat face square to the axis is a level
//! line, a cylinder or cone side a straight one, a ball's face an arc centred
//! on the axis. Each piece is walked with the material on its left, and
//! carries the face it came from with the seam and rims the builder reuses.
//!
//! Every edge has its vertex in the half plane of `Frame::zero`, so the rims
//! of two bodies read in one frame start at one point. Anything else is
//! declined; a whole ball, which any axis through its centre turns, is built
//! again on the frame's axis instead ([`on_frame`]).
use super::through_hole::unit_domain;
use super::{ball_cut, Decline};
use crate::topology::{BrepSolid, EdgeRecord, FaceRecord};
use crate::{AnalyticSurface, NurbsSurface, Vec3};
use std::borrow::Cow;

/// The axis two bodies are read about, with the direction their seams face.
#[derive(Clone, Copy)]
pub(super) struct Frame {
    pub(super) origin: Vec3,
    pub(super) axis: Vec3,
    pub(super) zero: Vec3,
    /// Two points closer than this are one point.
    pub(super) exact: f64,
}

/// A point of the half plane.
#[derive(Clone, Copy, Debug)]
pub(super) struct Rz {
    pub(super) r: f64,
    pub(super) z: f64,
}

impl Rz {
    pub(super) fn distance(self, other: Rz) -> f64 {
        (self.r - other.r).hypot(self.z - other.z)
    }
}

impl Frame {
    /// `point` in the half plane, and how far it is out of it.
    fn read(&self, point: Vec3) -> (Rz, f64) {
        let offset = point.sub(self.origin);
        let z = offset.dot(self.axis);
        let radial = offset.sub(self.axis.scale(z));
        let r = radial.dot(self.zero);
        (Rz { r, z }, radial.sub(self.zero.scale(r)).length())
    }

    /// Where any `point` comes to turned into the half plane.
    pub(super) fn turned(&self, point: Vec3) -> Rz {
        let offset = point.sub(self.origin);
        let z = offset.dot(self.axis);
        Rz { r: offset.sub(self.axis.scale(z)).length(), z }
    }

    /// `point` in the half plane, where it lies in it.
    pub(super) fn half_plane(&self, point: Vec3) -> Option<Rz> {
        let (at, off) = self.read(point);
        (off <= self.exact && at.r >= -self.exact).then_some(Rz { r: at.r.max(0.0), z: at.z })
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) enum Shape {
    Line,
    /// Centred on the axis at height `centre`.
    Arc { centre: f64, radius: f64 },
}

/// One end of a segment. An end on the axis has no rim.
#[derive(Clone, Copy)]
pub(super) struct End<'a> {
    pub(super) at: Rz,
    pub(super) point: Vec3,
    pub(super) rim: Option<&'a EdgeRecord>,
}

/// What a side face needs beside its profile.
#[derive(Clone, Copy)]
pub(super) struct Band<'a> {
    pub(super) seam: &'a EdgeRecord,
    /// The surface's `v` and the seam's parameter at the segment's two ends.
    pub(super) v: [f64; 2],
    pub(super) t: [f64; 2],
}

#[derive(Clone, Copy)]
pub(super) enum Carrier<'a> {
    /// A flat face; whether its outward normal runs along the axis.
    Cap { up: bool },
    Side(Band<'a>),
}

#[derive(Clone, Copy)]
pub(super) struct Segment<'a> {
    pub(super) face: &'a FaceRecord,
    pub(super) ends: [End<'a>; 2],
    pub(super) shape: Shape,
    pub(super) carrier: Carrier<'a>,
}

fn angle(at: Rz, centre: f64) -> f64 {
    (at.z - centre).atan2(at.r)
}

impl Segment<'_> {
    /// The point a share `s` of the way along.
    pub(super) fn at(&self, s: f64) -> Rz {
        let [a, b] = [self.ends[0].at, self.ends[1].at];
        if s == 0.0 {
            return a;
        }
        if s == 1.0 {
            return b;
        }
        match self.shape {
            Shape::Line => Rz { r: a.r + (b.r - a.r) * s, z: a.z + (b.z - a.z) * s },
            Shape::Arc { centre, radius } => {
                let (from, to) = (angle(a, centre), angle(b, centre));
                let here = from + (to - from) * s;
                Rz { r: radius * here.cos(), z: centre + radius * here.sin() }
            }
        }
    }

    pub(super) fn length(&self) -> f64 {
        let [a, b] = [self.ends[0].at, self.ends[1].at];
        match self.shape {
            Shape::Line => a.distance(b),
            Shape::Arc { centre, radius } => radius * (angle(b, centre) - angle(a, centre)).abs(),
        }
    }

    /// The share along of the segment's nearest point to `point`, and how far
    /// away it is.
    pub(super) fn nearest(&self, point: Rz) -> (f64, f64) {
        let [a, b] = [self.ends[0].at, self.ends[1].at];
        let s = match self.shape {
            Shape::Line => {
                let (dr, dz) = (b.r - a.r, b.z - a.z);
                ((point.r - a.r) * dr + (point.z - a.z) * dz) / (dr * dr + dz * dz)
            }
            Shape::Arc { centre, .. } => {
                let (from, to) = (angle(a, centre), angle(b, centre));
                (angle(point, centre) - from) / (to - from)
            }
        }
        .clamp(0.0, 1.0);
        (s, self.at(s).distance(point))
    }

    /// The outward direction at a share `s`: the right of the walk.
    pub(super) fn outward(&self, s: f64) -> Rz {
        let [a, b] = [self.ends[0].at, self.ends[1].at];
        match self.shape {
            Shape::Line => {
                let length = a.distance(b);
                Rz { r: (b.z - a.z) / length, z: -(b.r - a.r) / length }
            }
            Shape::Arc { centre, radius } => {
                let here = self.at(s);
                let sign = if angle(b, centre) > angle(a, centre) { 1.0 } else { -1.0 };
                Rz { r: sign * here.r / radius, z: sign * (here.z - centre) / radius }
            }
        }
    }
}

/// Whether `point`, clear of the profile, is inside it: how often the level
/// line outward from it crosses.
pub(super) fn inside(profile: &[Segment], point: Rz) -> bool {
    profile
        .iter()
        .filter(|segment| {
            let [a, b] = [segment.ends[0].at, segment.ends[1].at];
            if (a.z <= point.z) == (b.z <= point.z) {
                return false;
            }
            let r = match segment.shape {
                Shape::Line => a.r + (b.r - a.r) * (point.z - a.z) / (b.z - a.z),
                Shape::Arc { centre, radius } => (radius * radius - (point.z - centre).powi(2)).max(0.0).sqrt(),
            };
            r > point.r
        })
        .count()
        % 2
        == 1
}

const NOT: Decline = "a body is not turned about the common axis";

/// The frame of `solids`: the axis and seam direction of the first side face
/// that is not a ball's, or the line two whole balls' centres are on.
pub(super) fn common_frame(solids: [&BrepSolid; 2]) -> Result<Frame, Decline> {
    let mut size = 0.0_f64;
    let mut reach = 0.0_f64;
    for solid in solids {
        let mut bounds = crate::Aabb::empty();
        for face in solid.shells.iter().flat_map(|shell| &shell.faces) {
            bounds.include(crate::Aabb::from_surface_controls(&face.surface).map_err(|_| NOT)?);
        }
        size = size.max(bounds.diagonal());
        reach = reach.max(bounds.minimum.length()).max(bounds.maximum.length());
    }
    let exact = (1e-10 * size).max(64.0 * f64::EPSILON * reach);
    for face in solids.iter().flat_map(|solid| &solid.shells).flat_map(|shell| &shell.faces) {
        if let Some(AnalyticSurface::RuledRevolution { frame, .. }) = face.surface.analytic() {
            return Ok(Frame { origin: frame.origin, axis: frame.axis, zero: frame.x_axis, exact });
        }
    }
    let (first, second) = (ball_cut::recognise(solids[0])?, ball_cut::recognise(solids[1])?);
    let line = second.centre.sub(first.centre);
    if line.length() <= exact {
        return Err("the balls share one centre");
    }
    let axis = line.normalized().map_err(|_| NOT)?;
    // Taken off the line unsigned, as the ball alignment takes it.
    let lead = [axis.x, axis.y, axis.z].into_iter().find(|part| part.abs() > 1e-12).unwrap_or(1.0);
    let zero = axis.scale(lead.signum()).perpendicular().map_err(|_| NOT)?;
    Ok(Frame { origin: first.centre, axis, zero, exact })
}

/// `solid`, or where it is a whole ball whose poles or seam are off the
/// frame, the same ball built on it with its names kept.
pub(super) fn on_frame<'a>(solid: &'a BrepSolid, frame: &Frame) -> Result<Cow<'a, BrepSolid>, Decline> {
    let Ok(ball) = ball_cut::recognise(solid) else { return Ok(Cow::Borrowed(solid)) };
    let offset = ball.centre.sub(frame.origin);
    if offset.sub(frame.axis.scale(offset.dot(frame.axis))).length() > frame.exact {
        return Err("a ball's centre is off the axis");
    }
    let equator = ball.face.surface.evaluate(0.0, 0.5).map_err(|_| NOT)?;
    let on_axis = ball.axis.cross(frame.axis).length() * ball.radius <= frame.exact;
    if on_axis && frame.half_plane(equator).is_some() {
        return Ok(Cow::Borrowed(solid));
    }
    let mut turned = crate::make_sphere_brep_framed(ball.centre, ball.radius, frame.axis, Some(frame.zero)).map_err(|_| NOT)?;
    turned.id = solid.id;
    turned.shells[0].id = solid.shells[0].id;
    turned.shells[0].faces[0].id = ball.face.id;
    turned.shells[0].faces[0].name = ball.face.name.clone();
    if let Some(seam) = turned.edges.iter_mut().find(|edge| !edge.degenerate) {
        seam.name = ball.seam.name.clone();
    }
    Ok(Cow::Owned(turned))
}

/// The profile of `solid`, a turned body in one shell, one segment a face.
pub(super) fn profile<'a>(solid: &'a BrepSolid, frame: &Frame) -> Result<Vec<Segment<'a>>, Decline> {
    let [shell] = solid.shells.as_slice() else { return Err("a body has more than one shell") };
    let edge = |id: u64| solid.edges.iter().find(|edge| edge.id == id).ok_or(NOT);
    let end = |rim: &'a EdgeRecord| -> Result<End<'a>, Decline> {
        let point = solid.vertices.iter().find(|vertex| vertex.id == rim.start_vertex_id).ok_or(NOT)?.point;
        let at = frame.half_plane(point).ok_or(NOT)?;
        if rim.degenerate {
            return if at.r <= frame.exact { Ok(End { at: Rz { r: 0.0, z: at.z }, point, rim: None }) } else { Err(NOT) };
        }
        if rim.start_vertex_id != rim.end_vertex_id || rim.t0 != 0.0 || rim.t1 != 1.0 || at.r <= frame.exact {
            return Err(NOT);
        }
        // A full circle about the axis from the seam's half plane.
        for step in 0..8 {
            let point = rim.curve.evaluate(step as f64 / 8.0).map_err(|_| NOT)?;
            if frame.turned(point).distance(at) > frame.exact {
                return Err(NOT);
            }
        }
        Ok(End { at, point, rim: Some(rim) })
    };
    shell
        .faces
        .iter()
        .map(|face| match face.surface.analytic() {
            Some(AnalyticSurface::Plane { origin, u_dir, v_dir, .. }) => {
                let normal = u_dir.cross(*v_dir).normalized().map_err(|_| NOT)?;
                if normal.cross(frame.axis).length() > 1e-12 {
                    return Err(NOT);
                }
                let z = origin.sub(frame.origin).dot(frame.axis);
                let up = (normal.dot(frame.axis) > 0.0) == face.same_sense;
                let mut rims = face
                    .loops
                    .iter()
                    .map(|ring| match ring.coedges.as_slice() {
                        [coedge] => end(edge(coedge.edge_id)?),
                        _ => Err(NOT),
                    })
                    .collect::<Result<Vec<_>, _>>()?;
                if rims.iter().any(|rim| rim.rim.is_none() || (rim.at.z - z).abs() > frame.exact) {
                    return Err(NOT);
                }
                rims.sort_by(|a, b| a.at.r.total_cmp(&b.at.r));
                let (inner, outer) = match rims[..] {
                    [outer] => {
                        let at = Rz { r: 0.0, z: outer.at.z };
                        (End { at, point: frame.origin.add(frame.axis.scale(at.z)), rim: None }, outer)
                    }
                    [inner, outer] => (inner, outer),
                    _ => return Err(NOT),
                };
                let ends = if up { [outer, inner] } else { [inner, outer] };
                Ok(Segment { face, ends, shape: Shape::Line, carrier: Carrier::Cap { up } })
            }
            Some(AnalyticSurface::RuledRevolution { .. }) => side(face, Shape::Line, frame, &edge, &end),
            Some(AnalyticSurface::Sphere { frame: ball, radius }) => {
                let offset = ball.origin.sub(frame.origin);
                let centre = offset.dot(frame.axis);
                if offset.sub(frame.axis.scale(centre)).length() > frame.exact {
                    return Err(NOT);
                }
                side(face, Shape::Arc { centre, radius: *radius }, frame, &edge, &end)
            }
            _ => Err(NOT),
        })
        .collect()
}

/// A side face: one loop of two rims (or a pole for either) and its seam
/// there and back.
fn side<'a>(
    face: &'a FaceRecord,
    shape: Shape,
    frame: &Frame,
    edge: &dyn Fn(u64) -> Result<&'a EdgeRecord, Decline>,
    end: &dyn Fn(&'a EdgeRecord) -> Result<End<'a>, Decline>,
) -> Result<Segment<'a>, Decline> {
    let surface: &NurbsSurface = &face.surface;
    if !unit_domain(&surface.knots_u, surface.degree_u) || !unit_domain(&surface.knots_v, surface.degree_v) {
        return Err(NOT);
    }
    let [ring] = face.loops.as_slice() else { return Err(NOT) };
    if ring.coedges.len() != 4 {
        return Err(NOT);
    }
    let twice = |id: u64| ring.coedges.iter().filter(|coedge| coedge.edge_id == id).count() == 2;
    let up = ring.coedges.iter().find(|coedge| twice(coedge.edge_id) && coedge.forward).ok_or(NOT)?;
    let seam = edge(up.edge_id)?;
    // The seam's own parameter against the surface's `v`: straight.
    if seam.degenerate || up.pcurve.degree != 1 || up.pcurve.control_points.len() != 2 {
        return Err(NOT);
    }
    let t = [seam.t0, seam.t1];
    let v_at = |t: f64| up.pcurve.evaluate(t).map(|at| at.y).map_err(|_| NOT);
    let v = [v_at(t[0])?, v_at(t[1])?];
    let mut ends = Vec::with_capacity(2);
    for (v, t) in v.into_iter().zip(t) {
        let at = surface.evaluate(0.0, v).map_err(|_| NOT)?;
        if seam.curve.evaluate(t).map_err(|_| NOT)?.sub(at).length() > frame.exact {
            return Err(NOT);
        }
        let rim = ring
            .coedges
            .iter()
            .filter(|coedge| !twice(coedge.edge_id))
            .map(|coedge| end(edge(coedge.edge_id)?))
            .collect::<Result<Vec<_>, _>>()?
            .into_iter()
            .find(|rim| rim.point.sub(at).length() <= frame.exact)
            .ok_or(NOT)?;
        ends.push(rim);
    }
    // The face's whole width, not only its seam, turns about the axis.
    let middle = 0.5 * (v[0] + v[1]);
    let at = |u: f64, v: f64| surface.evaluate(u, v).map_err(|_| NOT);
    let from = frame.half_plane(at(0.0, middle)?).ok_or(NOT)?;
    for step in 1..8 {
        if frame.turned(at(step as f64 / 8.0, middle)?).distance(from) > frame.exact {
            return Err(NOT);
        }
    }
    let mut segment = Segment {
        face,
        ends: [ends[0], ends[1]],
        shape,
        carrier: Carrier::Side(Band { seam, v, t }),
    };
    if segment.nearest(from).1 > frame.exact {
        return Err(NOT);
    }
    // Walked with the material on the left.
    let step = 1e-3;
    let around = at(step, middle)?.sub(at(0.0, middle)?);
    let along = at(0.0, middle + 0.25 * (v[1] - v[0]).abs())?.sub(at(0.0, middle)?);
    let natural = around.cross(along);
    let outward = if face.same_sense { natural } else { natural.scale(-1.0) };
    let right = segment.outward(0.5);
    if outward.dot(frame.zero) * right.r + outward.dot(frame.axis) * right.z < 0.0 {
        segment.ends.reverse();
        segment.carrier = Carrier::Side(Band { seam, v: [v[1], v[0]], t: [t[1], t[0]] });
    }
    Ok(segment)
}
