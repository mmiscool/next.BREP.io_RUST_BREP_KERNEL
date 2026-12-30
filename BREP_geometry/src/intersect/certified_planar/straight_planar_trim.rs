//! Outward certificates for straight trims on a stored bilinear face,
//! their bounded transfer, and the reference triangles.

use super::I;
use crate::{NurbsCurve, NurbsSurface, Vec3, Vec4};

#[path = "affine_trim_ray.rs"]
mod affine_ray;
use affine_ray::AffineRayBounds;

type Point = [I; 3];

fn xyz(point: Vec3) -> Point {
    [point.x, point.y, point.z].map(I::point)
}

fn homogeneous(pole: Vec4) -> Point {
    [pole.x, pole.y, pole.z].map(I::point)
}

fn safe_pole(pole: &Vec4) -> bool {
    pole.w > 1e-12
        && [pole.x, pole.y, pole.z, pole.w]
            .into_iter()
            .all(|n| n.is_finite() && n.abs() < 1e50)
}

fn difference(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[i] - b[i])
}

fn cross(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| {
        let j = (i + 1) % 3;
        let k = (i + 2) % 3;
        a[j] * b[k] - a[k] * b[j]
    })
}

fn dot(a: Point, b: Point) -> I {
    (0..3).fold(I::point(0.0), |sum, i| sum + a[i] * b[i])
}

fn outward_norm(vector: Point) -> Result<f64, String> {
    norm_bounds(vector)
        .map(|bound| bound.hi)
        .ok_or_else(|| "unresolved spatial bound".into())
}

fn plus(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[i] + b[i])
}

fn scale(a: Point, factor: I) -> Point {
    a.map(|coordinate| coordinate * factor)
}

fn average(a: Point, b: Point) -> Point {
    scale(plus(a, b), I::point(0.5))
}

fn divide_coordinate(value: I, divisor: I) -> Option<I> {
    let reciprocal = 1.0 / divisor.lo;
    if divisor.lo == divisor.hi
        && divisor.lo.is_normal()
        && reciprocal.is_normal()
        && divisor.lo.to_bits() & ((1_u64 << 52) - 1) == 0
    {
        let quotient = value * I::point(reciprocal);
        return quotient.finite().then_some(quotient);
    }
    value.divide(divisor)
}

fn cartesian(pole: Vec4) -> Result<Point, String> {
    if !safe_pole(&pole) {
        return Err("a control weight or coordinate is unresolved".into());
    }
    let w = I::point(pole.w);
    let [x, y, z] = homogeneous(pole).map(|coordinate| divide_coordinate(coordinate, w));
    Ok([
        x.ok_or("unresolved Cartesian point")?,
        y.ok_or("unresolved Cartesian point")?,
        z.ok_or("unresolved Cartesian point")?,
    ])
}

fn straight_span(curve: &NurbsCurve, span: [f64; 2]) -> Result<[Point; 2], String> {
    let [a, b] = curve.control_points.as_slice() else {
        return Err("a rounded planar boundary needs one straight span".into());
    };
    if curve.degree != 1
        || span[0] >= span[1]
        || curve.knots != [span[0], span[0], span[1], span[1]]
    {
        return Err("a rounded planar boundary needs the full clamped straight span".into());
    }
    Ok([cartesian(*a)?, cartesian(*b)?])
}

/// Bound a stored edge against its authoritative 3D segment. Positive weights
/// give the same segment locus even when the parameter speed differs.
pub fn edge_segment_bound(
    curve: &NurbsCurve,
    span: [f64; 2],
    ends: [Vec3; 2],
) -> Result<f64, String> {
    let points = straight_span(curve, span)?;
    Ok(outward_norm(difference(points[0], xyz(ends[0])))?
        .max(outward_norm(difference(points[1], xyz(ends[1])))?))
}

/// Equal-weight bilinear carrier with one globally injective Cartesian
/// projection. The reference plane uses three stored corners. The remaining
/// corner contributes to the carrier's charged height instead of an equality.
pub struct BilinearPlanarChart {
    corners: [Point; 4],
    poles: [Vec4; 4],
    domains: [[f64; 2]; 2],
    normal: Point,
    axis: usize,
    positive: bool,
    affine_ray: Option<AffineRayBounds>,
}

impl BilinearPlanarChart {
    pub fn new(surface: &NurbsSurface) -> Result<Self, String> {
        let [row0, row1] = surface.control_points.as_slice() else {
            return Err("the stored carrier requires a two-by-two control net".into());
        };
        let ([a, c], [b, d]) = (row0.as_slice(), row1.as_slice()) else {
            return Err("the stored carrier requires two controls per direction".into());
        };
        if (surface.degree_u, surface.degree_v) != (1, 1) || [b, c, d].iter().any(|p| p.w != a.w) {
            return Err("the stored carrier is not an equal-weight bilinear net".into());
        }
        let [u0, u1] = surface.domain_u()?;
        let [v0, v1] = surface.domain_v()?;
        if surface.knots_u != [u0, u0, u1, u1] || surface.knots_v != [v0, v0, v1, v1] {
            return Err("the stored carrier is not one clamped bilinear patch".into());
        }
        let poles = [*a, *b, *c, *d];
        let [a, b, c, d] = [
            cartesian(*a)?,
            cartesian(*b)?,
            cartesian(*c)?,
            cartesian(*d)?,
        ];
        let du = [difference(b, a), difference(d, c)];
        let dv = [difference(c, a), difference(d, b)];
        let normals = [
            cross(du[0], dv[0]),
            cross(du[0], dv[1]),
            cross(du[1], dv[0]),
            cross(du[1], dv[1]),
        ];
        let axes = [0, 1, 2];
        let axis = axes
            .into_iter()
            .filter(|&i| {
                normals.iter().all(|n| n[i].finite() && n[i].lo > 0.0)
                    || normals.iter().all(|n| n[i].finite() && n[i].hi < 0.0)
            })
            .max_by(|&i, &j| {
                normals[0][i]
                    .mid()
                    .abs()
                    .total_cmp(&normals[0][j].mid().abs())
            })
            .ok_or("the projected bilinear chart can fold")?;
        // det(DF) is affine in the parameters. Its signs at the corners
        // cover the rectangle, and F(b)-F(a)=DF((a+b)/2)(b-a) proves injectivity.
        let domains = [[u0, u1], [v0, v1]];
        Ok(Self {
            corners: [a, b, c, d],
            poles,
            domains,
            normal: normals[0],
            axis,
            positive: normals[0][axis].lo > 0.0,
            affine_ray: AffineRayBounds::new(poles, domains),
        })
    }

    /// Lower bound on the smaller rounded native partial length for an affine
    /// chart. The trim caller separately covers derivative evaluation failure.
    pub fn affine_partial_length_lower(&self) -> Option<f64> {
        self.affine_ray.as_ref().map(|bounds| bounds.partial_length_lower)
    }

    pub fn projection(&self) -> (usize, bool) {
        (self.axis, self.positive)
    }

    fn projected(&self, mut point: Point) -> Point {
        point[self.axis] = I::point(0.0);
        point
    }

    fn projected_vertex_in_chart(&self, point: Vec3) -> bool {
        // The projection is injective and each rectangle side maps to a
        // segment. The strict corner determinants orient its convex outline.
        let poly = [0, 1, 3, 2].map(|i| self.projected(self.corners[i]));
        let p = self.projected(xyz(point));
        poly.into_iter()
            .zip(poly.into_iter().cycle().skip(1))
            .all(|(a, b)| {
                let signed = cross(difference(b, a), difference(p, a))[self.axis];
                if self.positive {
                    signed.lo >= 0.0
                } else {
                    signed.hi <= 0.0
                }
            })
    }

    pub fn swept_face_bound(
        &self,
        vertices: impl Iterator<Item = Vec3>,
        edge_motion: f64,
        trim_motion: f64,
    ) -> Result<f64, String> {
        let height = |point| {
            dot(difference(point, self.corners[0]), self.normal)
                .divide(self.normal[self.axis])
                .map(|d| d.lo.abs().max(d.hi.abs()))
                .ok_or_else(|| "unresolved projected plane height".to_string())
        };
        let mut carrier = 0.0_f64;
        for point in self.corners {
            carrier = carrier.max(height(point)?);
        }
        let mut polygon = 0.0_f64;
        for point in vertices {
            if !self.projected_vertex_in_chart(point) {
                return Err("a reference vertex is outside the projected carrier".into());
            }
            polygon = polygon.max(height(xyz(point))?);
        }
        let graph_stretch = norm_bounds(self.normal)
            .and_then(|norm| {
                norm.divide(I::point(
                    self.normal[self.axis]
                        .lo
                        .abs()
                        .min(self.normal[self.axis].hi.abs()),
                ))
            })
            .ok_or("unresolved projected plane stretch")?;
        // A lateral collar displacement also moves height on an inclined
        // reference plane. The operator norm of the plane's graph lift is
        // the normal length divided by its projected component.
        let chart_motion = I::point(trim_motion) * graph_stretch;
        let departure =
            I::point(carrier) + I::point(polygon) + I::point(edge_motion) + chart_motion;
        if !departure.finite() {
            return Err("unresolved swept-face distance".into());
        }
        Ok(departure.hi)
    }

    fn lift(&self, u: I, v: I) -> Point {
        let one = I::point(1.0);
        let [a, b, c, d] = self.corners;
        plus(
            plus(scale(a, (one - u) * (one - v)), scale(b, u * (one - v))),
            plus(scale(c, (one - u) * v), scale(d, u * v)),
        )
    }

    /// The lift of a straight UV locus on a bilinear patch is quadratic.
    /// Its difference from the named segment is bounded by the three
    /// Bernstein controls, including the two endpoint departures.
    pub fn trim_sweep(&self, curve: &NurbsCurve, ends: [Vec3; 2]) -> Result<StraightTrim, String> {
        let points = straight_span(curve, curve.domain()?)?;
        let native = |point: Point, axis: usize| -> Result<I, String> {
            let [lo, hi] = self.domains[axis];
            if point[axis].lo < lo || point[axis].hi > hi {
                return Err("a straight trim leaves the bilinear chart".into());
            }
            divide_coordinate(point[axis] - I::point(lo), I::point(hi) - I::point(lo))
                .ok_or_else(|| "unresolved straight trim parameter".into())
        };
        let [a, b] = points;
        let [u0, v0, u1, v1] = [native(a, 0)?, native(a, 1)?, native(b, 0)?, native(b, 1)?];
        let [p, q] = ends.map(xyz);
        let raw = [
            self.lift(u0, v0),
            average(self.lift(u0, v1), self.lift(u1, v0)),
            self.lift(u1, v1),
        ];
        let join = outward_norm(difference(raw[0], p))?.max(outward_norm(difference(raw[2], q))?);
        let bend = outward_norm(difference(raw[1], average(p, q)))?;
        let reference = [p, q].map(|v| self.projected(v));
        let direction = difference(reference[1], reference[0]);
        if raw
            .map(|v| self.projected(v))
            .windows(2)
            .any(|w| dot(difference(w[1], w[0]), direction).lo <= 0.0)
        {
            return Err("a trim does not advance along its named side".into());
        }
        Ok(StraightTrim {
            endpoints: [[u0, v0], [u1, v1]],
            departure: join.max(bend),
        })
    }

    fn native_point(&self, uv: [f64; 2]) -> Result<[I; 2], String> {
        let native = |axis: usize| {
            let [lo, hi] = self.domains[axis];
            let value = uv[axis];
            if !value.is_finite() || value < lo || value > hi {
                return Err("a sampled trim station leaves the native chart");
            }
            divide_coordinate(I::point(value) - I::point(lo), I::point(hi) - I::point(lo))
                .ok_or("a sampled trim station has an unresolved parameter")
        };
        Ok([native(0)?, native(1)?])
    }

    fn chord_controls(&self, [a, b]: [[I; 2]; 2]) -> [Point; 3] {
        [
            self.lift(a[0], a[1]),
            average(self.lift(a[0], b[1]), self.lift(b[0], a[1])),
            self.lift(b[0], b[1]),
        ]
    }

    /// The exact lifted join contracts to the named corner. Check its middle
    /// Bernstein control too: the join need not be straight in world space.
    pub fn trim_join_departure(
        &self,
        previous: &StraightTrim,
        next: &StraightTrim,
        vertex: Vec3,
    ) -> Result<f64, String> {
        self.chord_controls([previous.endpoints[1], next.endpoints[0]])
            .into_iter()
            .try_fold(0.0_f64, |bound, point| {
                Ok(bound.max(outward_norm(difference(point, xyz(vertex)))?))
            })
    }

    /// Compare the actual rounded stations and every chord of the retained
    /// loop to the named segment. The first station of the following coedge
    /// closes the last chord, just as in the retained-loop reader.
    pub fn sampled_trim_departure(
        &self,
        stations: &[[f64; 2]],
        next: [f64; 2],
        [p, q]: [Vec3; 2],
    ) -> Result<f64, String> {
        let a = xyz(p);
        let b = xyz(q);
        let direction = difference(b, a);
        let metric = q.sub(p);
        let length_squared = metric.length_squared();
        let first = *stations.first().ok_or("a trim has no sample stations")?;
        let mut start = self.native_point(first)?;
        let mut fraction = 0.0_f64;
        let mut departure = 0.0_f64;
        for (index, xy) in stations
            .iter()
            .skip(1)
            .chain(std::iter::once(&next))
            .enumerate()
        {
            let end = self.native_point(*xy)?;
            let end_fraction = if index + 1 == stations.len() {
                1.0
            } else {
                // This only selects an ordered matching. All distances to
                // that matching are enclosed using outward arithmetic.
                let point = self.lift(end[0], end[1]);
                let point = Vec3::new(point[0].mid(), point[1].mid(), point[2].mid());
                let candidate = point.sub(p).dot(metric) / length_squared;
                if !candidate.is_finite() {
                    return Err("a sampled station could not be matched to the named side".into());
                }
                candidate.clamp(fraction, 1.0)
            };
            let c = plus(a, scale(direction, I::point(fraction)));
            let d = plus(a, scale(direction, I::point(end_fraction)));
            for (actual, reference) in
                self.chord_controls([start, end])
                    .into_iter()
                    .zip([c, average(c, d), d])
            {
                departure = departure.max(outward_norm(difference(actual, reference))?);
            }
            start = end;
            fraction = end_fraction;
        }
        Ok(departure)
    }

    /// Certify that projection normal to the ray is injective on the entire
    /// chart and enclose the ray depths of the carrier and reference faces.
    /// The oriented sign is for the chart, before applying face sense.
    pub fn ray_depth(
        &self,
        origin: Vec3,
        direction: Vec3,
        reference: impl Iterator<Item = Vec3>,
        spatial_band: f64,
    ) -> Option<([f64; 2], bool)> {
        let [a, b, c, d] = self.corners;
        let direction = xyz(direction);
        let du = [difference(b, a), difference(d, c)];
        let dv = [difference(c, a), difference(d, b)];
        let signs = [
            dot(cross(du[0], dv[0]), direction),
            dot(cross(du[0], dv[1]), direction),
            dot(cross(du[1], dv[0]), direction),
            dot(cross(du[1], dv[1]), direction),
        ];
        let positive = signs.iter().all(|sign| sign.finite() && sign.lo > 0.0);
        if !positive && !signs.iter().all(|sign| sign.finite() && sign.hi < 0.0) {
            return None;
        }
        let direction_normal = dot(self.normal, direction);
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for point in self.corners.into_iter().chain(reference.map(xyz)) {
            let depth =
                dot(difference(point, xyz(origin)), self.normal).divide(direction_normal)?;
            lo = lo.min(depth.lo);
            hi = hi.max(depth.hi);
        }
        let normal_speed = if positive {
            direction_normal
        } else {
            -direction_normal
        };
        let padding = (I::point(spatial_band) * norm_bounds(self.normal)?).divide(normal_speed)?;
        let lower = (I::point(lo) - I::point(padding.hi)).lo;
        let upper = (I::point(hi) + I::point(padding.hi)).hi;
        (lower.is_finite() && upper.is_finite()).then_some(([lower, upper], positive))
    }
}

#[path = "planar_trim_ray_guard.rs"]
mod ray_guard;

pub struct StraightTrim {
    endpoints: [[I; 2]; 2],
    pub departure: f64,
}

/// The same signed distance as a point-plane test, enclosed before comparing
/// the vertex to the importer's planar admission cap.
pub fn plane_departure(point: Vec3, origin: Vec3, u: Vec3, v: Vec3) -> Option<f64> {
    let n = cross(xyz(u), xyz(v));
    let p = dot(difference(xyz(point), xyz(origin)), n).divide(norm_bounds(n)?)?;
    Some(p.lo.abs().max(p.hi.abs()))
}

/// Lower bound on separation of two triangle projections along this axis.
pub fn triangle_axis_gap(a: [Vec3; 3], b: [Vec3; 3], axis: Vec3) -> f64 {
    let axis = xyz(axis);
    let Some(length) = norm_bounds(axis).filter(|n| n.lo > 0.0) else {
        return 0.0;
    };
    let origin = xyz(a[0]);
    let span = |points: [Vec3; 3]| {
        points
            .into_iter()
            .map(|p| dot(difference(xyz(p), origin), axis))
            .fold(I::range(f64::INFINITY, f64::NEG_INFINITY), |interval, p| {
                I::range(interval.lo.min(p.lo), interval.hi.max(p.hi))
            })
    };
    let (a, b) = (span(a), span(b));
    if !a.finite() || !b.finite() {
        return 0.0;
    }
    let gap = (I::point(b.lo) - I::point(a.hi))
        .lo
        .max((I::point(a.lo) - I::point(b.hi)).lo);
    if gap <= 0.0 {
        return 0.0;
    }
    I::point(gap).divide(length).map_or(0.0, |d| d.lo.max(0.0))
}

fn norm_bounds(v: Point) -> Option<I> {
    let squared = dot(v, v);
    if !squared.finite() || squared.hi < 0.0 {
        return None;
    }
    Some(I::range(
        squared.lo.max(0.0).sqrt().next_down().max(0.0),
        squared.hi.sqrt().next_up(),
    ))
}

/// Strict orientation in the same chart projection used for trim transfer.
pub fn triangle_orientation(triangle: [Vec3; 3], axis: usize, positive: bool) -> bool {
    let [a, b, c] = triangle.map(xyz);
    let signed = cross(difference(b, a), difference(c, a))[axis];
    signed.finite()
        && if positive {
            signed.lo > 0.0
        } else {
            signed.hi < 0.0
        }
}

/// Prove that the candidate has a vertex off the reference triangle's plane.
pub fn reference_planes_distinct(reference: [Vec3; 3], candidate: [Vec3; 3]) -> bool {
    let [a, b, c] = reference.map(xyz);
    let normal = cross(difference(b, a), difference(c, a));
    candidate.into_iter().any(|point| {
        let offset = dot(normal, difference(xyz(point), a));
        offset.finite() && !offset.contains_zero()
    })
}

/// A deterministic interior point of a nondegenerate reference triangle,
/// with the outward displacement of its rounded representation in mm.
pub fn reference_triangle_witness([a, b, c]: [Vec3; 3]) -> Option<(Vec3, f64)> {
    // Binary approximations of sqrt(2)/5 and sqrt(3)/7. Use the same stored
    // weights in the exact expression and in the rounded evaluation.
    const ALPHA: f64 = 0.282842712474619;
    const BETA: f64 = 0.247435829652697;
    let (alpha, beta) = (I::point(ALPHA), I::point(BETA));
    if alpha.lo <= 0.0 || beta.lo <= 0.0 || (I::point(1.0) - alpha - beta).lo <= 0.0 {
        return None;
    }
    let point = a.add(b.sub(a).scale(ALPHA)).add(c.sub(a).scale(BETA));
    let [a, b, c] = [a, b, c].map(xyz);
    let exact = plus(plus(a, scale(difference(b, a), alpha)), scale(difference(c, a), beta));
    let error = outward_norm(difference(exact, xyz(point))).ok()?;
    error.is_finite().then_some((point, error))
}

/// True if a complete line stays farther than the charge from a segment.
/// The projected separating axes are exactly perpendicular to the line.
pub fn line_clears_trim(origin: Vec3, direction: Vec3, ends: [Vec3; 2], charge: f64) -> bool {
    let [a, b] = ends.map(|p| difference(xyz(p), xyz(origin)));
    let d = xyz(direction);
    let axes = [
        cross(d, difference(b, a)),
        cross(d, cross(a, d)),
        cross(d, cross(b, d)),
    ];
    axes.into_iter().any(|axis| {
        let Some(scale) = norm_bounds(axis) else {
            return false;
        };
        let demand = I::point(charge) * scale;
        if !demand.finite() || scale.lo <= 0.0 {
            return false;
        }
        let [a, b] = [dot(a, axis), dot(b, axis)];
        a.finite() && b.finite() && (a.lo.min(b.lo) > demand.hi || a.hi.max(b.hi) < -demand.hi)
    })
}

/// Barycentric signs of the reference triangle projected along the line.
/// A definite hit carries its orientation, a definite miss has no sign, and
/// a query on a triangle edge takes a different ray.
pub fn line_triangle_orientation(
    origin: Vec3,
    direction: Vec3,
    triangle: [Vec3; 3],
) -> Option<Option<bool>> {
    let points = triangle.map(|p| difference(xyz(p), xyz(origin)));
    let d = xyz(direction);
    let signs = [0, 1, 2].map(|i| dot(cross(points[i], points[(i + 1) % 3]), d));
    if signs.iter().any(|sign| !sign.finite()) {
        return None;
    }
    let has_positive = signs.iter().any(|sign| sign.lo > 0.0);
    let has_negative = signs.iter().any(|sign| sign.hi < 0.0);
    if has_positive && has_negative {
        return Some(None);
    }
    signs
        .iter()
        .all(|sign| !sign.contains_zero())
        .then_some(Some(has_positive))
}
