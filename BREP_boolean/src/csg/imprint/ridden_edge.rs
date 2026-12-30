//! An edge that runs along the other wall does not pierce it.
//!
//! The recovery of a marched section's junctions asks where the edges of one
//! face pierce the other's carrier, and takes a pierce close beside the
//! section for a junction the fit missed. Where the edge lies IN that carrier
//! (the rim of a round bar on the wall of a bend that starts there) every
//! place of it is an answer, and the search returns some of its own grid. One
//! of those within the recovery's band of the section's end took that end
//! along the rim: 0.0435 mm on a bar of 6, the line right everywhere else.
//!
//! Asked only where the section's end beside the hit already stands on its true
//! place (`has_its_end` in `imprint/bent_rim.rs`, whose switch it shares). Elsewhere such a hit may
//! be all that brings a short end home, or takes a stray piece beside it away.
use super::*;
use brep_geometry::analytic_surface::recognize;
use brep_geometry::{recognize_partial_cone_torus, AnalyticSurface, PartialConeTorusKind};

/// Is the pierce of `edge` at `hit`, `beside` off the section, only a place where the edge runs along `wall`?
///
/// Never for one on the section to the weld: that is a junction whatever the
/// edge does. Else the edge must be PROVEN to lie in the wall over all its
/// length, and to rounding ([`rounding`]), not to the tolerance: an edge that
/// goes through a wall within the tolerance still crosses it. A wall without
/// an equation here, or an edge the bound does not decide, stays a pierce.
///
/// The proof goes over the wall's equation, so the surface itself must lie on
/// it as closely. The equation goes on where the face ends, so the hit must
/// lie in the face's trim ([`in_the_face`]).
pub(super) fn only_rides(
    edge: &EdgeRecord,
    hit: Vec3,
    wall: &FaceRecord,
    wall_edges: &[&EdgeRecord],
    beside: f64,
    tolerance: f64,
) -> bool {
    if beside <= assembler_weld(tolerance) {
        return false;
    }
    let Some(equation) = Wall::of(&wall.surface) else { return false };
    let near = rounding(edge.curve.control_points.iter().chain(wall.surface.control_points.iter().flatten())).min(0.25 * tolerance);
    let rides = equation.holds_surface(&wall.surface, near)
        && equation.holds(&edge.curve, near)
        && in_the_face(edge, hit, wall, wall_edges, near, tolerance);
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        // The least power of ten at which the bound holds.
        let least = |holds: &dyn Fn(f64) -> bool| (-16..0).map(|k| 10f64.powi(k)).find(|bar| holds(*bar)).unwrap_or(f64::INFINITY);
        eprintln!(
            "ridden edge: edge {} on wall {}, hit {beside:.3e} beside the section; bar {near:.1e}, edge within {:.0e}, wall within {:.0e}: {}",
            edge.id,
            wall.id,
            least(&|bar| equation.holds(&edge.curve, bar)),
            least(&|bar| equation.holds_surface(&wall.surface, bar)),
            if rides { "no pierce" } else { "stays" }
        );
    }
    rides
}

/// What a few thousand roundings make of the largest coordinate among `controls`.
fn rounding<'a>(controls: impl Iterator<Item = &'a Vec4>) -> f64 {
    let size = controls.map(|c| c.x.abs().max(c.y.abs()).max(c.z.abs()) / c.w).fold(0.0, f64::max);
    4096.0 * f64::EPSILON * size
}

/// The hit lies in the trim of `wall` or on its border, and at none of its corners.
///
/// The common rim of two walls IS the border of both, so the border as such
/// says nothing. Every border edge must be proven clear of the hit by the weld
/// ([`clear_of`]; a search that finds nothing near is no proof), or be the
/// edge's own circle or line ([`Arc`]), pass the hit and not end there; any
/// other crosses it, perhaps with the same tangent, and the hit is a true
/// corner. A hit the trim reads on its border needs such an edge to stand on.
fn in_the_face(edge: &EdgeRecord, hit: Vec3, wall: &FaceRecord, wall_edges: &[&EdgeRecord], near: f64, tolerance: f64) -> bool {
    let weld = assembler_weld(tolerance);
    // The search for the foot stops up to a tolerance off a hit that lies in the wall. Read to the weld it
    // loses none; a hit past the wall's end by less than that has the end's border within the weld, below.
    let Ok(foot) = project_point_to_surface(&wall.surface, hit) else { return false };
    if !(foot.distance <= weld) {
        return false;
    }
    let band = brep_topology::classification::surface_uv_band(&wall.surface, foot.u, foot.v, weld);
    let on_border = match crate::parameter_point_in_face(wall, Vec2 { x: foot.u, y: foot.v }, band) {
        Ok(PolygonClass::Inside) => false,
        Ok(PolygonClass::Boundary) => true,
        _ => return false,
    };
    // A border nobody handed over cannot be cleared.
    let mut coedges = wall.loops.iter().flat_map(|l| &l.coedges);
    if !coedges.all(|coedge| wall_edges.iter().any(|border| border.id == coedge.edge_id)) {
        return false;
    }
    let mut stands = false;
    for border in wall_edges.iter().filter(|border| !border.degenerate) {
        if clear_of(&border.curve, hit, weld) {
            continue;
        }
        let ends_apart = [border.t0, border.t1].into_iter().all(|t| border.curve.evaluate(t).is_ok_and(|end| end.sub(hit).length() > weld));
        let passes = project_point_to_curve(&border.curve, hit).is_ok_and(|foot| {
            foot.u > border.t0.min(border.t1)
                && foot.u < border.t0.max(border.t1)
                && border.curve.evaluate(foot.u).is_ok_and(|point| point.sub(hit).length() <= weld)
        });
        let same = || Arc::of(edge).is_some_and(|arc| arc.carries(&edge.curve, near) && arc.carries(&border.curve, near));
        if !(ends_apart && passes && same()) {
            return false;
        }
        stands = true;
    }
    stands || !on_border
}

/// Is the whole curve proven farther than `weld` from `point`? Its Bézier
/// spans lie in the boxes of their controls, halved while a box still reaches.
fn clear_of(curve: &NurbsCurve, point: Vec3, weld: f64) -> bool {
    fn apart(span: &[Vec4], point: Vec3, weld: f64, halvings: usize) -> bool {
        if !span.iter().all(|c| c.w > 0.0 && [c.x, c.y, c.z, c.w].into_iter().all(f64::is_finite)) {
            return false;
        }
        let beyond = |read: &dyn Fn(&Vec4) -> f64, at: f64| {
            span.iter().all(|c| read(c) / c.w > at + weld) || span.iter().all(|c| read(c) / c.w < at - weld)
        };
        if beyond(&|c| c.x, point.x) || beyond(&|c| c.y, point.y) || beyond(&|c| c.z, point.z) {
            return true;
        }
        if halvings == 0 {
            return false;
        }
        let mut row = span.to_vec();
        let (mut left, mut right) = (vec![row[0]], vec![row[row.len() - 1]]);
        while row.len() > 1 {
            row = row.windows(2).map(|pair| halfway(pair[0], pair[1])).collect();
            left.push(row[0]);
            right.push(row[row.len() - 1]);
        }
        right.reverse();
        apart(&left, point, weld, halvings - 1) && apart(&right, point, weld, halvings - 1)
    }
    // The boxes' own arithmetic rounds with the coordinates: that much farther, or not proven.
    let reach = weld + rounding(curve.control_points.iter().chain([&Vec4::from_point(point, 1.0)]));
    spans(&curve.knots, &curve.control_points, curve.degree).is_some_and(|spans| spans.iter().all(|span| apart(span, point, reach, 24)))
}

fn halfway(a: Vec4, b: Vec4) -> Vec4 {
    Vec4 { x: 0.5 * (a.x + b.x), y: 0.5 * (a.y + b.y), z: 0.5 * (a.z + b.z), w: 0.5 * (a.w + b.w) }
}

/// A line or a circle, as the two walls that hold it and nothing else.
struct Arc([Wall; 2]);

impl Arc {
    /// Read off three places of the edge; [`Self::carries`] proves it.
    fn of(edge: &EdgeRecord) -> Option<Self> {
        let at = |share: f64| edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * share).ok();
        let (a, b, c) = (at(0.0)?, at(0.3)?, at(0.7)?);
        let (u, v) = (b.sub(a), c.sub(a));
        let across = u.cross(v);
        if across.length() <= 1e-9 * u.length() * v.length() {
            let along = u.normalized().ok()?;
            let aside = [Vec3::X, Vec3::Y, Vec3::Z].into_iter().min_by(|p, q| p.dot(along).abs().total_cmp(&q.dot(along).abs()))?;
            let normal = along.cross(aside).normalized().ok()?;
            return Some(Self([Wall::Plane { origin: a, normal }, Wall::Plane { origin: a, normal: along.cross(normal) }]));
        }
        let from = across.cross(u).scale(v.dot(v)).add(v.cross(across).scale(u.dot(u))).scale(0.5 / across.dot(across));
        Some(Self([Wall::Plane { origin: a, normal: across.normalized().ok()? }, Wall::Ball { centre: a.add(from), radius: from.length() }]))
    }

    fn carries(&self, curve: &NurbsCurve, near: f64) -> bool {
        self.0.iter().all(|wall| wall.holds(curve, near))
    }
}

/// A wall by its equation.
pub(super) enum Wall {
    Plane { origin: Vec3, normal: Vec3 },
    /// Radius `at + slope·h` at height `h` over the origin: cylinder and cone.
    Round { origin: Vec3, axis: Vec3, at: f64, slope: f64 },
    Ball { centre: Vec3, radius: f64 },
    /// A tube of radius `tube` about a circle of radius `ring > tube`.
    Ring { centre: Vec3, axis: Vec3, ring: f64, tube: f64 },
    /// No wall, but the sheet `h² = 4·bend·x` that holds a bent rim's cut and not the rim.
    Cut { origin: Vec3, x: Vec3, along: Vec3, bend: f64 },
}

impl Wall {
    fn of(surface: &NurbsSurface) -> Option<Self> {
        let round = |origin: Vec3, axis: Vec3, from: f64, to: f64, height: f64| {
            (height.abs() > 0.0).then(|| Self::Round { origin, axis, at: from, slope: (to - from) / height })
        };
        let ring = |centre: Vec3, axis: Vec3, ring: f64, tube: f64| (tube > 0.0 && ring > tube).then_some(Self::Ring { centre, axis, ring, tube });
        match recognize(surface) {
            Some(AnalyticSurface::Plane { origin, u_dir, v_dir, .. }) => Some(Self::Plane { origin, normal: u_dir.cross(v_dir).normalized().ok()? }),
            Some(AnalyticSurface::RuledRevolution { frame, rho0, rho1, height }) => round(frame.origin, frame.axis, rho0, rho1, height),
            Some(AnalyticSurface::Sphere { frame, radius }) => Some(Self::Ball { centre: frame.origin, radius }),
            Some(AnalyticSurface::Torus { frame, major_radius, minor_radius, .. }) => ring(frame.origin, frame.axis, major_radius, minor_radius),
            _ => {
                let part = recognize_partial_cone_torus(surface)?;
                match part.kind {
                    PartialConeTorusKind::Cone { radius0, radius1, height } => round(part.frame.origin, part.frame.axis, radius0, radius1, height),
                    PartialConeTorusKind::Torus { major, minor, .. } => ring(part.frame.origin, part.frame.axis, major, minor),
                }
            }
        }
    }

    /// Does the whole curve lie within `tolerance` of the equation?
    pub(super) fn holds(&self, curve: &NurbsCurve, tolerance: f64) -> bool {
        spans(&curve.knots, &curve.control_points, curve.degree)
            .is_some_and(|spans| spans.into_iter().all(|span| self.holds_net(&[span], HALVINGS, tolerance)))
    }

    /// Does the whole surface? One read by its equation does so to rounding: no halving.
    fn holds_surface(&self, surface: &NurbsSurface, tolerance: f64) -> bool {
        let rows = surface.control_points.iter().map(|row| spans(&surface.knots_v, row, surface.degree_v)).collect::<Option<Vec<_>>>();
        rows.is_some_and(|rows| {
            (0..rows[0].len()).all(|patch| {
                // Across: the k-th control of this v-span in every row is one curve in u.
                let across: Option<Vec<_>> = (0..=surface.degree_v)
                    .map(|k| spans(&surface.knots_u, &rows.iter().map(|row| row[patch][k]).collect::<Vec<_>>(), surface.degree_u))
                    .collect();
                across.is_some_and(|across| {
                    (0..across[0].len()).all(|span| {
                        let net: Vec<Vec<Vec4>> = across.iter().map(|curve| curve[span].clone()).collect();
                        self.holds_net(&net, 0, tolerance)
                    })
                })
            })
        })
    }

    /// Along a rational span, or over a rational patch, the wall's equation is one polynomial over a
    /// power of the weight; its Bernstein coefficients bound it.
    fn holds_net(&self, net: &[Vec<Vec4>], halvings: usize, tolerance: f64) -> bool {
        // The greatest weight becomes 1: the scale of homogeneous controls says nothing.
        let greatest = net.iter().flatten().map(|control| control.w).fold(0.0, f64::max);
        let sound = |c: &Vec4| [c.x, c.y, c.z, c.w].into_iter().all(f64::is_finite) && c.w > 0.0;
        if !net.iter().flatten().all(sound) {
            return false;
        }
        let net: Vec<Vec<Vec4>> = net
            .iter()
            .map(|row| row.iter().map(|c| Vec4 { x: c.x / greatest, y: c.y / greatest, z: c.z / greatest, w: c.w / greatest }).collect())
            .collect();
        let each = |read: &dyn Fn(&Vec4) -> Term| -> Net { net.iter().map(|row| row.iter().map(read).collect()).collect() };
        let weight = each(&|control| Term::new(control.w));
        let square = times(&weight, &weight);
        // The curve from `origin`, along `direction`, times the weight.
        let along = |origin: Vec3, direction: Vec3| {
            each(&|c| {
                let part = |at: f64, from: f64, along: f64| {
                    Term { value: (at - from * c.w) * along, doubt: 4.0 * f64::EPSILON * (at.abs() + (from * c.w).abs()) * along.abs() }
                };
                [part(c.y, origin.y, direction.y), part(c.z, origin.z, direction.z)]
                    .into_iter()
                    .fold(part(c.x, origin.x, direction.x), |a, b| a.plus(b, 1.0))
            })
        };
        // The square of the distance from `origin`, times the weight's square.
        let far = |origin: Vec3| {
            [Vec3::X, Vec3::Y, Vec3::Z].map(|direction| along(origin, direction)).iter().map(|part| times(part, part)).reduce(|a, b| plus(&a, &b, 1.0)).unwrap()
        };
        // |d - r| from a bound on |d² - r²|.
        let off = |bound: f64, radius: f64| bound / (radius + (radius * radius - bound).max(0.0).sqrt());
        match self {
            Self::Plane { origin, normal } => bounded(&along(*origin, *normal), &weight, halvings, &|bound| bound <= tolerance),
            // Read along x: no nearer to the sheet than its distance.
            Self::Cut { origin, x, along: tube, bend } => {
                let height = along(*origin, *tube);
                let equation = plus(&times(&height, &height), &times(&weight, &along(*origin, *x)), -4.0 * bend);
                bounded(&equation, &square, halvings, &|bound| bound / (4.0 * bend) <= tolerance)
            }
            Self::Ball { centre, radius } => {
                bounded(&plus(&far(*centre), &square, -radius * radius), &square, halvings, &|bound| off(bound, *radius) <= tolerance)
            }
            Self::Round { origin, axis, at, slope } => {
                let height = along(*origin, *axis);
                let radius = plus(&each(&|control| Term::new(control.w * at)), &height, *slope);
                // Off the axis squared less the radius squared; the distance is no more than their difference,
                // and that no more than the bound over the least radius on the span.
                let equation = plus(&plus(&far(*origin), &times(&height, &height), -1.0), &times(&radius, &radius), -1.0);
                let least = radius.iter().flatten().zip(weight.iter().flatten()).map(|(r, w)| r.value / w.value).fold(f64::INFINITY, f64::min);
                least > 0.0 && bounded(&equation, &square, halvings, &|bound| off(bound, least) <= tolerance)
            }
            Self::Ring { centre, axis, ring, tube } => {
                // (d² - r²)(D² - r²) with d and D from the near and the far centre of the tube, D ≥ R.
                let height = along(*centre, *axis);
                let whole = far(*centre);
                let across = plus(&whole, &times(&height, &height), -1.0);
                let sum = plus(&whole, &square, ring * ring - tube * tube);
                let equation = plus(&times(&sum, &sum), &times(&square, &across), -4.0 * ring * ring);
                let other = ring * ring - tube * tube;
                bounded(&equation, &times(&square, &square), halvings, &|bound| off(bound / other, *tube) <= tolerance)
            }
        }
    }
}

/// How often a span is halved where its coefficients do not decide.
const HALVINGS: usize = 4;

/// A coefficient, and how far rounding can have put it from the exact one.
#[derive(Clone, Copy)]
struct Term {
    value: f64,
    doubt: f64,
}

impl Term {
    /// A number that one or two roundings made.
    fn new(value: f64) -> Self {
        Self { value, doubt: f64::EPSILON * value.abs() }
    }

    fn plus(self, other: Self, factor: f64) -> Self {
        let value = self.value + factor * other.value;
        Self { value, doubt: self.doubt + factor.abs() * other.doubt + 2.0 * f64::EPSILON * (self.value.abs() + (factor * other.value).abs()) }
    }

    /// The most the exact coefficient can be.
    fn most(self) -> f64 {
        self.value.abs() + self.doubt
    }
}

/// The coefficients of a polynomial in two variables in Bernstein form; one row for a curve.
type Net = Vec<Vec<Term>>;

/// The Bézier spans of a rational curve, homogeneous.
fn spans(knots: &[f64], controls: &[Vec4], degree: usize) -> Option<Vec<Vec<Vec4>>> {
    let zero = Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };
    let blend = |upper: Vec4, lower: Vec4, share: f64| {
        let mix = |upper: f64, lower: f64| lower + (upper - lower) * share;
        Vec4 { x: mix(upper.x, lower.x), y: mix(upper.y, lower.y), z: mix(upper.z, lower.z), w: mix(upper.w, lower.w) }
    };
    brep_geometry::curve::bezier_decompose_raw(knots, controls, degree, zero, blend).filter(|spans| !spans.is_empty())
}

/// `a + factor·b`.
fn plus(a: &Net, b: &Net, factor: f64) -> Net {
    a.iter().zip(b).map(|(a, b)| a.iter().zip(b).map(|(a, b)| a.plus(*b, factor)).collect()).collect()
}

/// The product of two polynomials.
fn times(a: &Net, b: &Net) -> Net {
    let choose = |n: usize, k: usize| (0..k).fold(1.0, |value, i| value * (n - i) as f64 / (i + 1) as f64);
    let share = |m: usize, i: usize, n: usize, j: usize| choose(m, i) * choose(n, j) / choose(m + n, i + j);
    let (m, n) = ([a.len() - 1, a[0].len() - 1], [b.len() - 1, b[0].len() - 1]);
    let mut product = vec![vec![Term::new(0.0); m[1] + n[1] + 1]; m[0] + n[0] + 1];
    for (p, row) in a.iter().enumerate() {
        for (q, other) in b.iter().enumerate() {
            let rows = share(m[0], p, n[0], q);
            for (i, a) in row.iter().enumerate() {
                for (j, b) in other.iter().enumerate() {
                    let (cell, share) = (&mut product[p + q][i + j], rows * share(m[1], i, n[1], j));
                    cell.value += share * a.value * b.value;
                    // At most 25 of these are added up; 16 epsilon of each cover the sum and its shares.
                    let both = a.most() * b.most() - (a.value * b.value).abs();
                    cell.doubt += share * (both + 16.0 * f64::EPSILON * (a.value * b.value).abs());
                }
            }
        }
    }
    product
}

/// Is `passes` true of a bound on `|equation / weight|` over the whole of it? Both have the same
/// degree and the weight's coefficients are positive, so the quotient is no more than the greatest
/// quotient of two coefficients.
fn bounded(equation: &Net, weight: &Net, halvings: usize, passes: &dyn Fn(f64) -> bool) -> bool {
    let mut bound = 0.0f64;
    for (term, weight) in equation.iter().flatten().zip(weight.iter().flatten()) {
        let (most, least) = (term.most(), weight.value - weight.doubt);
        // The greatest weight is 1 ([`Wall::holds_net`]); one that all but vanishes proves nothing.
        if !(most.is_finite() && least > 1e-12) {
            return false;
        }
        bound = bound.max(most / least);
    }
    if passes(bound) {
        return true;
    }
    if halvings == 0 {
        return false;
    }
    let ([a, b], [v, w]) = (halves(equation), halves(weight));
    bounded(&a, &v, halvings - 1, passes) && bounded(&b, &w, halvings - 1, passes)
}

/// De Casteljau at the middle, along the rows.
fn halves(net: &Net) -> [Net; 2] {
    let (mut before, mut after) = (Net::new(), Net::new());
    for row in net {
        let mut row = row.clone();
        let (mut left, mut right) = (vec![row[0]], vec![row[row.len() - 1]]);
        while row.len() > 1 {
            row = row.windows(2).map(|pair| Term { value: 0.5 * pair[0].value, doubt: 0.5 * pair[0].doubt }.plus(pair[1], 0.5)).collect();
            left.push(row[0]);
            right.push(row[row.len() - 1]);
        }
        right.reverse();
        before.push(left);
        after.push(right);
    }
    [before, after]
}

