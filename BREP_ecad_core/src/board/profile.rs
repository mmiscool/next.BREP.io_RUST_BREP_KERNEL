//! Native outlines and milled cutouts. Geometry is compiled from the authored
//! segments; only drawing consumers sample curves into vertices.

mod geometry;
pub(super) mod refill;

use super::{MAX_CUTOUT_CORNERS, Shape, rectangle, ring_edges};
use crate::Point;
use geometry::{Curve, Vec2};
use serde::{Deserialize, Deserializer, Serialize, Serializer};

/// A point on a manufactured profile, in integer nanometres with Y down.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ProfilePoint {
    pub x: i64,
    pub y: i64,
}

impl From<Point> for ProfilePoint {
    fn from(p: Point) -> Self {
        Self {
            x: i64::from(p.x) * 1000,
            y: i64::from(p.y) * 1000,
        }
    }
}

impl From<Point> for Vec2 {
    fn from(p: Point) -> Self {
        ProfilePoint::from(p).into()
    }
}

/// A directed edge. The through-point fixes both the circle and which of its
/// two arcs between the endpoints the edge follows.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum ProfileEdge {
    Line {
        start: ProfilePoint,
        end: ProfilePoint,
    },
    Arc {
        start: ProfilePoint,
        through: ProfilePoint,
        end: ProfilePoint,
    },
}

impl ProfileEdge {
    pub fn endpoints(self) -> [ProfilePoint; 2] {
        match self {
            Self::Line { start, end } | Self::Arc { start, end, .. } => [start, end],
        }
    }

    pub(crate) fn segment(self) -> Result<ProfileSegment, &'static str> {
        Curve::try_from(self).map(Curve::segment)
    }

    pub(crate) fn reversed(self) -> Self {
        match self {
            Self::Line { start, end } => Self::Line {
                start: end,
                end: start,
            },
            Self::Arc {
                start,
                through,
                end,
            } => Self::Arc {
                start: end,
                through,
                end: start,
            },
        }
    }
}

/// A checked nanometre ring. Its tag tells an older reader that a legacy
/// micrometre polygon cannot represent the authored edges.
#[derive(Clone, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(try_from = "CurvesOnDisk", into = "CurvesOnDisk")]
pub struct CurvedRing {
    edges: Vec<ProfileEdge>,
}

#[derive(Clone, Deserialize, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
enum CurvesOnDisk {
    LineArcNm { edges: Vec<ProfileEdge> },
}

impl TryFrom<CurvesOnDisk> for CurvedRing {
    type Error = String;

    fn try_from(value: CurvesOnDisk) -> Result<Self, String> {
        let CurvesOnDisk::LineArcNm { edges } = value;
        checked_curves(&edges)?;
        Ok(Self { edges })
    }
}

impl From<CurvedRing> for CurvesOnDisk {
    fn from(value: CurvedRing) -> Self {
        Self::LineArcNm { edges: value.edges }
    }
}

impl CurvedRing {
    pub fn edges(&self) -> &[ProfileEdge] {
        &self.edges
    }
}

/// Straight legacy rings keep their coordinate arrays, in micrometres.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ProfileRing {
    Polygon(Vec<Point>),
    Curved(CurvedRing),
}

/// An analytic segment for fabrication and solid-model consumers. Positions
/// and radii are in nanometres in the board frame, with positive Y down.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ProfileSegment {
    Line {
        start: [f64; 2],
        end: [f64; 2],
    },
    Arc {
        start: [f64; 2],
        end: [f64; 2],
        center: [f64; 2],
        sweep: f64,
    },
}

impl From<Vec<Point>> for ProfileRing {
    fn from(points: Vec<Point>) -> Self {
        Self::Polygon(points)
    }
}

impl ProfileRing {
    pub(crate) fn from_edges(edges: Vec<ProfileEdge>) -> Result<Self, String> {
        let checked = CurvedRing::try_from(CurvesOnDisk::LineArcNm { edges })?;
        if checked.edges.iter().all(|edge| {
            matches!(edge, ProfileEdge::Line { start, .. } if start.x % 1000 == 0 && start.y % 1000 == 0)
        }) {
            return Ok(Self::Polygon(checked.edges.iter().map(|edge| {
                let [start, _] = edge.endpoints();
                Point::new((start.x / 1000) as i32, (start.y / 1000) as i32)
            }).collect()));
        }
        Ok(Self::Curved(checked))
    }

    pub fn polygon(&self) -> Option<&[Point]> {
        match self {
            Self::Polygon(points) => Some(points),
            Self::Curved(_) => None,
        }
    }

    pub fn polygon_mut(&mut self) -> Option<&mut Vec<Point>> {
        match self {
            Self::Polygon(points) => Some(points),
            Self::Curved(_) => None,
        }
    }

    pub fn is_curved(&self) -> bool {
        matches!(self, Self::Curved(_))
    }

    pub fn segments(&self) -> Result<Vec<ProfileSegment>, String> {
        Ok(compile(self)?.into_iter().map(Curve::segment).collect())
    }

    pub fn display_points(&self) -> std::borrow::Cow<'_, [Point]> {
        if let Some(points) = self.polygon() {
            return std::borrow::Cow::Borrowed(points);
        }
        let segments = self
            .segments()
            .expect("a stored curved ring has checked segments");
        std::borrow::Cow::Owned(sample_segments(&segments))
    }

    pub fn contains(&self, point: Point) -> bool {
        if let Some(points) = self.polygon() {
            return super::polygon_contains(points, point);
        }
        compile(self).is_ok_and(|curves| contains(&curves, point.into()))
    }

    pub fn edge_distance(&self, point: Point) -> f64 {
        if let Some(points) = self.polygon() {
            return ring_edges(points)
                .map(|(a, b)| super::point_segment_distance(point, a, b))
                .fold(f64::INFINITY, f64::min);
        }
        compile(self).map_or(f64::INFINITY, |curves| {
            curves
                .iter()
                .map(|edge| edge.distance(point.into()) / 1000.)
                .fold(f64::INFINITY, f64::min)
        })
    }

    pub fn area(&self) -> f64 {
        if let Some(points) = self.polygon() {
            return super::zones::ring_area(points);
        }
        compile(self).map_or(0., |curves| {
            let origin = curves[0].start();
            curves
                .iter()
                .map(|edge| edge.area_twice(origin))
                .sum::<f64>()
                / 2_000_000.
        })
    }

    pub(crate) fn grid_bounds(&self) -> (Point, Point) {
        if let Some(points) = self.polygon() {
            return super::bounds_of(points).unwrap_or_default();
        }
        ProfileBoundary::new(self, &[])
            .map(|profile| profile.grid_bounds())
            .unwrap_or_default()
    }

    pub fn edge_count(&self) -> usize {
        match self {
            Self::Polygon(points) => points.len(),
            Self::Curved(ring) => ring.edges().len(),
        }
    }

    /// Make an edited copy. The caller validates the complete board domain
    /// before storing it, so undo can restore the original ring and its tag.
    pub fn translated(&self, offset: Point) -> Result<Self, String> {
        match self {
            Self::Polygon(points) => {
                let moved = points
                    .iter()
                    .map(|p| {
                        let x =
                            p.x.checked_add(offset.x)
                                .ok_or("profile translation is out of range")?;
                        let y =
                            p.y.checked_add(offset.y)
                                .ok_or("profile translation is out of range")?;
                        Ok(Point::new(x, y))
                    })
                    .collect::<Result<Vec<_>, String>>()?;
                Ok(Self::Polygon(moved))
            }
            Self::Curved(ring) => {
                let offset = ProfilePoint::from(offset);
                Self::transform(ring, |p| ProfilePoint {
                    x: p.x + offset.x,
                    y: p.y + offset.y,
                })
            }
        }
    }

    pub fn turned(&self, about: Point) -> Result<Self, String> {
        match self {
            Self::Polygon(points) => Ok(Self::Polygon(
                points
                    .iter()
                    .map(|p| {
                        Point::new(p.x - about.x, p.y - about.y)
                            .rotate(1)
                            .offset(about)
                    })
                    .collect(),
            )),
            Self::Curved(ring) => {
                let center = ProfilePoint::from(about);
                Self::transform(ring, |p| ProfilePoint {
                    x: center.x + center.y - p.y,
                    y: center.y + p.x - center.x,
                })
            }
        }
    }

    fn transform(
        ring: &CurvedRing,
        point: impl Fn(ProfilePoint) -> ProfilePoint,
    ) -> Result<Self, String> {
        let edges = ring
            .edges
            .iter()
            .map(|edge| match *edge {
                ProfileEdge::Line { start, end } => ProfileEdge::Line {
                    start: point(start),
                    end: point(end),
                },
                ProfileEdge::Arc {
                    start,
                    through,
                    end,
                } => ProfileEdge::Arc {
                    start: point(start),
                    through: point(through),
                    end: point(end),
                },
            })
            .collect();
        CurvedRing::try_from(CurvesOnDisk::LineArcNm { edges }).map(Self::Curved)
    }
}

pub(crate) fn sample_segments(segments: &[ProfileSegment]) -> Vec<Point> {
    let point = |x: f64, y: f64| Point::new((x / 1000.).round() as i32, (y / 1000.).round() as i32);
    let mut points = Vec::new();
    for &segment in segments {
        match segment {
            ProfileSegment::Line { start: [x, y], .. } => points.push(point(x, y)),
            ProfileSegment::Arc {
                start,
                center: [x, y],
                sweep,
                ..
            } => {
                let (dx, dy) = (start[0] - x, start[1] - y);
                let radius = dx.hypot(dy);
                let start = dy.atan2(dx);
                // Sample for two micrometres of sag, with a bounded draw cost.
                let step =
                    (4. * (1_000. / radius).sqrt().min(1.).asin()).min(std::f64::consts::FRAC_PI_4);
                let count = (sweep.abs() / step).ceil().clamp(1., 4096.) as usize;
                points.extend((0..count).map(|i| {
                    let (sin, cos) = (start + sweep * (i as f64 / count as f64)).sin_cos();
                    point(x + radius * cos, y + radius * sin)
                }));
            }
        }
    }
    points.dedup();
    if points.len() > 1 && points.first() == points.last() {
        points.pop();
    }
    points
}

impl Serialize for ProfileRing {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        match self {
            Self::Polygon(points) => points.serialize(serializer),
            Self::Curved(ring) => ring.serialize(serializer),
        }
    }
}

impl<'de> Deserialize<'de> for ProfileRing {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let value = serde_json::Value::deserialize(deserializer)?;
        if value.is_array() {
            Vec::<Point>::deserialize(value).map(Self::Polygon)
        } else {
            CurvedRing::deserialize(value).map(Self::Curved)
        }
        .map_err(serde::de::Error::custom)
    }
}

/// A validated outline domain for analytic queries. Keep one per board operation
/// so repeated clearance and inside/outside checks reuse the compiled circles.
pub struct ProfileBoundary {
    outline: Vec<Curve>,
    cutouts: Vec<Vec<Curve>>,
}

impl ProfileBoundary {
    pub fn new(outline: &ProfileRing, cutouts: &[ProfileRing]) -> Result<Self, String> {
        Self::from_rings(outline, cutouts.iter())
    }

    pub(crate) fn from_rings<'a>(
        outline: &ProfileRing,
        cutouts: impl ExactSizeIterator<Item = &'a ProfileRing>,
    ) -> Result<Self, String> {
        if cutouts.len() > super::MAX_CUTOUTS {
            return Err(format!(
                "a board holds at most {} cutouts",
                super::MAX_CUTOUTS
            ));
        }
        let outline = compile(outline).map_err(|err| format!("board outline {err}"))?;
        let mut checked: Vec<Vec<Curve>> = Vec::with_capacity(cutouts.len());
        for (index, cutout) in cutouts.enumerate() {
            let cutout = compile(cutout).map_err(|err| format!("cutout {} {err}", index + 1))?;
            if touches(&outline, &cutout) || !contains(&outline, cutout[0].start()) {
                return Err(format!(
                    "cutout {} is not wholly inside the board outline",
                    index + 1
                ));
            }
            for (i, other) in checked.iter().enumerate() {
                if touches(&cutout, other)
                    || contains(other, cutout[0].start())
                    || contains(&cutout, other[0].start())
                {
                    return Err(format!("cutout {} overlaps cutout {}", index + 1, i + 1));
                }
            }
            checked.push(cutout);
        }
        Ok(Self {
            outline,
            cutouts: checked,
        })
    }

    /// Positive on the substrate, negative outside and inside cutouts, and
    /// zero on the boundary. Input and result use micrometres.
    pub fn signed_distance(&self, x: f64, y: f64) -> f64 {
        let p = Vec2::new(x * 1000., y * 1000.);
        let gap = self
            .outline
            .iter()
            .chain(self.cutouts.iter().flatten())
            .map(|edge| edge.distance(p))
            .fold(f64::INFINITY, f64::min)
            / 1000.;
        if contains(&self.outline, p) && self.cutouts.iter().all(|ring| !contains(ring, p)) {
            gap
        } else {
            -gap
        }
    }

    /// Bounds of the substrate in micrometres, including arc extrema.
    pub fn bounds(&self) -> ([f64; 2], [f64; 2]) {
        let [mut lo, mut hi] = self.outline[0].bounds();
        for edge in &self.outline[1..] {
            let [a, b] = edge.bounds();
            lo = Vec2::new(lo.x.min(a.x), lo.y.min(a.y));
            hi = Vec2::new(hi.x.max(b.x), hi.y.max(b.y));
        }
        ([lo.x / 1000., lo.y / 1000.], [hi.x / 1000., hi.y / 1000.])
    }

    pub(crate) fn grid_bounds(&self) -> (Point, Point) {
        let (lo, hi) = self.bounds();
        (
            Point::new(lo[0].floor() as i32, lo[1].floor() as i32),
            Point::new(hi[0].ceil() as i32, hi[1].ceil() as i32),
        )
    }

    pub(crate) fn shape_gap(&self, shape: &Shape) -> f64 {
        self.outline
            .iter()
            .chain(self.cutouts.iter().flatten())
            .map(|&edge| edge_gap(edge, shape))
            .fold(f64::INFINITY, f64::min)
    }

    pub(crate) fn covers_cutout(&self, fill: &super::FillPiece) -> bool {
        self.cutouts
            .iter()
            .any(|ring| fill_contains(fill, ring[0].start()))
    }

    pub(super) fn fill_edge_gap(&self, fill: &super::FillPiece) -> f64 {
        let copper = fill_curves(fill);
        self.outline
            .iter()
            .chain(self.cutouts.iter().flatten())
            .flat_map(|edge| copper.iter().map(move |&ink| edge.gap(ink) / 1000.))
            .fold(f64::INFINITY, f64::min)
    }
}

fn fill_contains(fill: &super::FillPiece, at: Vec2) -> bool {
    fill.profile.as_ref().map_or_else(
        || {
            polygon_contains_nm(&fill.outer, at)
                && fill.holes.iter().all(|r| !polygon_contains_nm(r, at))
        },
        |profile| profile.contains(at),
    )
}

fn fill_curves(fill: &super::FillPiece) -> Vec<Curve> {
    fill.profile.as_ref().map_or_else(
        || {
            fill.edges()
                .filter(|(a, b)| a != b)
                .map(|(a, b)| Curve::Line(a.into(), b.into()))
                .collect()
        },
        |profile| profile.edges().collect(),
    )
}

pub(super) fn fill_gap(a: &super::FillPiece, b: &super::FillPiece) -> f64 {
    let aa = fill_curves(a);
    let bb = fill_curves(b);
    if aa
        .first()
        .is_some_and(|edge| fill_contains(b, edge.start()))
        || bb
            .first()
            .is_some_and(|edge| fill_contains(a, edge.start()))
    {
        return 0.;
    }
    aa.into_iter()
        .flat_map(|edge| bb.iter().map(move |&other| edge.gap(other) / 1000.))
        .fold(f64::INFINITY, f64::min)
}

pub(super) fn polygon_fill_edge_gap(
    edges: impl Iterator<Item = (Point, Point)>,
    fill: &refill::ProfileFill,
) -> f64 {
    edges
        .filter(|(a, b)| a != b)
        .map(|(a, b)| {
            fill.edges()
                .map(|copper| copper.distance_to_segment(a.into(), b.into()) / 1000.)
                .fold(f64::INFINITY, f64::min)
        })
        .fold(f64::INFINITY, f64::min)
}

fn edge_gap(edge: Curve, shape: &Shape) -> f64 {
    let rectangle_gap = |min, max| polygon_gap(edge, &rectangle(min, max));
    match shape {
        Shape::Capsule { a, b, radius } => {
            (edge.distance_to_segment((*a).into(), (*b).into()) / 1000. - f64::from(*radius))
                .max(0.)
        }
        Shape::Rect { min, max } => rectangle_gap(*min, *max),
        Shape::RoundRect { min, max, radius } => {
            let (lo, hi) = Shape::core(*min, *max, *radius);
            (rectangle_gap(lo, hi) - f64::from(*radius)).max(0.)
        }
        Shape::Polygon { points, radius } => {
            (polygon_gap(edge, points) - f64::from(*radius)).max(0.)
        }
    }
}

fn polygon_gap(edge: Curve, points: &[Point]) -> f64 {
    // If the entire profile edge is buried in copper, its endpoints suffice
    // to see it. Any partly buried edge crosses the copper ring somewhere.
    if polygon_contains_nm(points, edge.start()) {
        return 0.;
    }
    ring_edges(points)
        .map(|(a, b)| edge.distance_to_segment(a.into(), b.into()) / 1000.)
        .fold(f64::INFINITY, f64::min)
}

fn polygon_contains_nm(points: &[Point], p: Vec2) -> bool {
    ring_edges(points)
        .map(|(a, b)| Curve::Line(a.into(), b.into()).ray_crossings(p))
        .sum::<usize>()
        % 2
        == 1
}

fn compile(ring: &ProfileRing) -> Result<Vec<Curve>, String> {
    match ring {
        ProfileRing::Polygon(points) => {
            if points.len() < 3 {
                return Err("needs at least three vertices".into());
            }
            let edges: Vec<_> = points
                .iter()
                .zip(points.iter().cycle().skip(1))
                .map(|(&start, &end)| ProfileEdge::Line {
                    start: start.into(),
                    end: end.into(),
                })
                .collect();
            checked_curves(&edges)
        }
        ProfileRing::Curved(ring) => ring
            .edges
            .iter()
            .copied()
            .map(Curve::try_from)
            .collect::<Result<_, _>>()
            .map_err(str::to_owned),
    }
}

fn checked_curves(edges: &[ProfileEdge]) -> Result<Vec<Curve>, String> {
    if !(2..=MAX_CUTOUT_CORNERS).contains(&edges.len()) {
        return Err(format!("needs between 2 and {MAX_CUTOUT_CORNERS} edges"));
    }
    for (index, (a, b)) in edges.iter().zip(edges.iter().cycle().skip(1)).enumerate() {
        if a.endpoints()[1] != b.endpoints()[0] {
            return Err(format!("is open after edge {}", index + 1));
        }
    }
    let curves: Vec<_> = edges
        .iter()
        .copied()
        .enumerate()
        .map(|(i, edge)| Curve::try_from(edge).map_err(|err| format!("edge {} {err}", i + 1)))
        .collect::<Result<_, _>>()?;
    for (i, a) in curves.iter().enumerate() {
        for (j, b) in curves.iter().enumerate().skip(i + 1) {
            let limit = (j == i + 1).then(|| a.end());
            let seam = (i == 0 && j == curves.len() - 1).then(|| a.start());
            if a.touches(*b, limit.into_iter().chain(seam)) {
                return Err(format!(
                    "edges {} and {} intersect or overlap",
                    i + 1,
                    j + 1
                ));
            }
        }
    }
    let origin = curves[0].start();
    let area: f64 = curves.iter().map(|edge| edge.area_twice(origin)).sum();
    if area.abs() < 1. {
        return Err("encloses no area".into());
    }
    Ok(curves)
}

fn contains(curves: &[Curve], p: Vec2) -> bool {
    curves
        .iter()
        .map(|edge| edge.ray_crossings(p))
        .sum::<usize>()
        % 2
        == 1
}

fn touches(a: &[Curve], b: &[Curve]) -> bool {
    a.iter()
        .any(|a| b.iter().any(|&b| a.touches(b, std::iter::empty())))
}
