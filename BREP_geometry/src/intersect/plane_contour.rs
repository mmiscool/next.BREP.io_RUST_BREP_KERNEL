//! Recover closed plane sections inside positive-weight Bézier spans when
//! ordinary surface-intersection starts find nothing.

use std::collections::{BTreeMap, BTreeSet};

use crate::{
    curve_clear::PatchPieceReader, intersect_surfaces, make_plane, NurbsSurface,
    SurfaceIntersectionCurve, SurfaceIntersectionOptions, Vec3,
};

type Domain = [[f64; 2]; 2];
type Net = Vec<Vec<f64>>;
type Graph = BTreeMap<Edge, Vec<Edge>>;

const MAX_CELLS: usize = 65_536;
const MAX_SPANS: usize = 512;

/// A directed grid edge's low corner and varying parameter. Adjacent cells
/// use the same key and therefore the same root.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Edge {
    u: usize,
    v: usize,
    along_u: bool,
}

struct Plane {
    origin: Vec3,
    u: Vec3,
    v: Vec3,
    normal: Vec3,
    width: f64,
    height: f64,
    domain: Domain,
}

impl Plane {
    fn of(surface: &NurbsSurface) -> Option<Self> {
        let [bottom, top] = surface.control_points.as_slice() else {
            return None;
        };
        let ([a, b], [c, d]) = (bottom.as_slice(), top.as_slice()) else {
            return None;
        };
        if surface.degree_u != 1
            || surface.degree_v != 1
            || a.w <= 0.0
            || !a.w.is_finite()
            || [b, c, d].iter().any(|p| p.w != a.w)
        {
            return None;
        }
        let origin = a.point().ok()?;
        let across = c.point().ok()?.sub(origin);
        let up = b.point().ok()?.sub(origin);
        let warp = d.point().ok()?.sub(origin).sub(across).sub(up);
        if warp.x != 0.0 || warp.y != 0.0 || warp.z != 0.0 {
            return None;
        }
        let u = across.normalized().ok()?;
        let v = up.normalized().ok()?;
        if u.dot(v).abs() > 64.0 * f64::EPSILON {
            return None;
        }
        Some(Self {
            origin,
            u,
            v,
            normal: u.cross(v).normalized().ok()?,
            width: across.length(),
            height: up.length(),
            domain: [surface.domain_u().ok()?, surface.domain_v().ok()?],
        })
    }

    fn height(&self, point: Vec3) -> f64 {
        point.sub(self.origin).dot(self.normal)
    }
}

/// If every active Bézier span has exactly one regular interior contour,
/// trace each component from a proved crossing. An extended affine plane
/// permits a closed trace even where the original plane's trim clips it.
/// Parameter stations are returned in both original carrier charts.
pub fn recover(
    first: &NurbsSurface,
    second: &NurbsSurface,
    options: &SurfaceIntersectionOptions,
) -> Option<Vec<SurfaceIntersectionCurve>> {
    let (plane, spline, plane_first) = if let Some(plane) = Plane::of(first) {
        (plane, second, true)
    } else {
        (Plane::of(second)?, first, false)
    };
    if spline.degree_u == 0
        || spline.degree_v == 0
        || spline.degree_u > 8
        || spline.degree_v > 8
        || spline.is_affine().ok()?
        || spline.closed_directions().ok()? != (false, false)
    {
        return None;
    }
    let spans_u = spans(&spline.knots_u, spline.degree_u);
    let spans_v = spans(&spline.knots_v, spline.degree_v);
    if spans_u.len().saturating_mul(spans_v.len()) > MAX_SPANS {
        return None;
    }
    let reader = PatchPieceReader::new(spline)?;
    let mut budget = MAX_CELLS;
    let mut curves = Vec::new();
    let tolerance = options.tolerance;
    for (i, &u) in spans_u.iter().enumerate() {
        for (j, &v) in spans_v.iter().enumerate() {
            let patch = reader.homogeneous_patch(i, j)?;
            let mut scale = 0.0f64;
            let net: Net = patch
                .iter()
                .map(|row| {
                    row.iter()
                        .map(|p| {
                            let weighted_origin = plane.origin.scale(p.w);
                            let xyz = Vec3::new(p.x, p.y, p.z);
                            scale = scale.max(xyz.length() + weighted_origin.length());
                            xyz.sub(weighted_origin).dot(plane.normal)
                        })
                        .collect()
                })
                .collect();
            // Cover homogeneous projection, knot decomposition, dyadic
            // subdivision and the first differences used for sign tests.
            let error = 2048.0 * f64::EPSILON * scale;
            if !error.is_finite() {
                return None;
            }
            if one_sign(net.iter().flatten().copied(), error) {
                continue;
            }
            // Leave contours that cross a span border to the existing lane.
            let last = net.len() - 1;
            let right = net[0].len() - 1;
            if !one_sign(
                net[0]
                    .iter()
                    .chain(&net[last])
                    .copied()
                    .chain(net.iter().flat_map(|row| [row[0], row[right]])),
                error,
            ) {
                return None;
            }
            let mut contour = None;
            for grid in [16, 32, 64, 128] {
                let mut graph = Graph::new();
                if read_cells(&net, error, [0, 0], grid, &mut budget, &mut graph).is_some() {
                    contour = Some((grid, graph));
                    break;
                }
            }
            let (grid, graph) = contour?;
            if graph.is_empty() {
                continue;
            }
            let cycle = single_cycle(&graph)?;
            let domain = [u, v];
            let uv = cycle
                .into_iter()
                .map(|edge| edge_root(spline, &plane, domain, edge, grid))
                .collect::<Option<Vec<_>>>()?;
            let mut points = Vec::with_capacity(uv.len());
            for &[u, v] in &uv {
                let point = spline.evaluate(u, v).ok()?;
                let crossing = spline.normal(u, v).ok()?.cross(plane.normal).length();
                points.push((point, crossing));
            }
            let seed = points.iter().max_by(|a, b| a.1.total_cmp(&b.1))?.0;
            // Bound the extended plane using the entire active patch. The
            // larger chart changes neither the physical plane nor trim tests.
            let mut low = [f64::INFINITY; 2];
            let mut high = [f64::NEG_INFINITY; 2];
            for control in patch.iter().flatten() {
                let delta = control.point().ok()?.sub(plane.origin);
                for (axis, at) in [delta.dot(plane.u), delta.dot(plane.v)]
                    .into_iter()
                    .enumerate()
                {
                    low[axis] = low[axis].min(at);
                    high[axis] = high[axis].max(at);
                }
            }
            let padding = (10.0 * tolerance).max(0.05 * (high[0] - low[0]).max(high[1] - low[1]));
            let origin = plane
                .origin
                .add(plane.u.scale(low[0] - padding))
                .add(plane.v.scale(low[1] - padding));
            let extended = make_plane(
                origin,
                plane.u,
                plane.v,
                high[0] - low[0] + 2.0 * padding,
                high[1] - low[1] + 2.0 * padding,
            )
            .ok()?;
            let mut seeded = options.clone();
            seeded.seed_points = vec![seed];
            seeded.seed_only = true;
            let mut traced = intersect_surfaces(spline, &extended, &seeded).ok()?;
            if traced.len() != 1 {
                return None;
            }
            let mut branch = traced.pop()?;
            if !branch.closed
                || branch.tangent
                || branch.points.len() < 4
                || !matches_contour(&branch.params_a, &uv, domain, grid)
            {
                return None;
            }
            for at in &mut branch.params_b {
                let x = at[0] + low[0] - padding;
                let y = at[1] + low[1] - padding;
                *at = [
                    plane.domain[0][0]
                        + x * (plane.domain[0][1] - plane.domain[0][0]) / plane.width,
                    plane.domain[1][0]
                        + y * (plane.domain[1][1] - plane.domain[1][0]) / plane.height,
                ];
            }
            if plane_first {
                std::mem::swap(&mut branch.params_a, &mut branch.params_b);
            }
            curves.push(branch);
        }
    }
    (!curves.is_empty()).then_some(curves)
}

fn spans(knots: &[f64], degree: usize) -> Vec<[f64; 2]> {
    knots[degree..knots.len() - degree]
        .windows(2)
        .filter_map(|pair| (pair[0] < pair[1]).then_some([pair[0], pair[1]]))
        .collect()
}

fn one_sign(values: impl Iterator<Item = f64>, error: f64) -> bool {
    fn sign(value: f64, error: f64) -> i32 {
        if value > error {
            1
        } else if value < -error {
            -1
        } else {
            0
        }
    }
    let mut values = values.map(|value| sign(value, error));
    values
        .next()
        .is_some_and(|first| first != 0 && values.all(|value| value == first))
}

fn halve_curve(values: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let mut row = values.to_vec();
    let mut low = vec![row[0]];
    let mut high = vec![row[row.len() - 1]];
    for level in 1..row.len() {
        for i in 0..row.len() - level {
            row[i] = 0.5 * row[i] + 0.5 * row[i + 1];
        }
        low.push(row[0]);
        high.push(row[row.len() - 1 - level]);
    }
    high.reverse();
    (low, high)
}

fn halve_v(net: &Net) -> (Net, Net) {
    net.iter().map(|row| halve_curve(row)).unzip()
}

fn transpose(net: &Net) -> Net {
    (0..net[0].len())
        .map(|v| net.iter().map(|row| row[v]).collect())
        .collect()
}

/// A leaf is empty or exactly one arc. A monotone derivative forbids a
/// hidden loop inside it. The edges must individually prove zero or one root.
fn read_cells(
    net: &Net,
    error: f64,
    [u, v]: [usize; 2],
    size: usize,
    budget: &mut usize,
    graph: &mut Graph,
) -> Option<()> {
    *budget = budget.checked_sub(1)?;
    if one_sign(net.iter().flatten().copied(), error) {
        return Some(());
    }
    if size > 1 {
        let transposed = transpose(net);
        let (low, high) = halve_v(&transposed);
        let half = size / 2;
        let (a, b) = halve_v(&transpose(&low));
        let (c, d) = halve_v(&transpose(&high));
        for (child, corner) in [
            (&a, [u, v]),
            (&b, [u, v + half]),
            (&c, [u + half, v]),
            (&d, [u + half, v + half]),
        ] {
            read_cells(child, error, corner, half, budget, graph)?;
        }
        return Some(());
    }
    let last = net.len() - 1;
    let right = net[0].len() - 1;
    let monotone_u = one_sign(
        net.windows(2)
            .flat_map(|rows| rows[0].iter().zip(&rows[1]).map(|(a, b)| b - a)),
        2.0 * error,
    );
    let monotone_v = one_sign(
        net.iter()
            .flat_map(|row| row.windows(2).map(|pair| pair[1] - pair[0])),
        2.0 * error,
    );
    if !monotone_u && !monotone_v {
        return None;
    }
    let mut hits = Vec::with_capacity(2);
    for (edge, coefficients) in [
        (
            Edge {
                u,
                v,
                along_u: true,
            },
            net.iter().map(|row| row[0]).collect(),
        ),
        (
            Edge {
                u,
                v: v + 1,
                along_u: true,
            },
            net.iter().map(|row| row[right]).collect(),
        ),
        (
            Edge {
                u,
                v,
                along_u: false,
            },
            net[0].clone(),
        ),
        (
            Edge {
                u: u + 1,
                v,
                along_u: false,
            },
            net[last].clone(),
        ),
    ] {
        if one_sign(coefficients.iter().copied(), error) {
            continue;
        }
        let a = coefficients[0];
        let b = coefficients[coefficients.len() - 1];
        if a.abs() <= error
            || b.abs() <= error
            || a.is_sign_positive() == b.is_sign_positive()
            || !one_sign(
                coefficients.windows(2).map(|pair| pair[1] - pair[0]),
                2.0 * error,
            )
        {
            return None;
        }
        hits.push(edge);
    }
    match hits.as_slice() {
        [] => Some(()),
        &[a, b] => {
            graph.entry(a).or_default().push(b);
            graph.entry(b).or_default().push(a);
            Some(())
        }
        _ => None,
    }
}

fn single_cycle(graph: &Graph) -> Option<BTreeSet<Edge>> {
    let start = *graph.keys().next()?;
    let mut seen = BTreeSet::new();
    let (mut before, mut at) = (None, start);
    while seen.insert(at) {
        let &[a, b] = graph.get(&at)?.as_slice() else {
            return None;
        };
        if a == b {
            return None;
        }
        let next = if Some(a) == before { b } else { a };
        before = Some(at);
        at = next;
    }
    (at == start && seen.len() == graph.len()).then_some(seen)
}

fn edge_root(
    spline: &NurbsSurface,
    plane: &Plane,
    domain: Domain,
    edge: Edge,
    grid: usize,
) -> Option<[f64; 2]> {
    let at = |t: f64| {
        let u = edge.u as f64 + if edge.along_u { t } else { 0.0 };
        let v = edge.v as f64 + if edge.along_u { 0.0 } else { t };
        [
            domain[0][0] + (domain[0][1] - domain[0][0]) * u / grid as f64,
            domain[1][0] + (domain[1][1] - domain[1][0]) * v / grid as f64,
        ]
    };
    let height = |t| {
        let [u, v] = at(t);
        Some(plane.height(spline.evaluate(u, v).ok()?))
    };
    let (mut lo, mut hi) = (0.0, 1.0);
    let low = height(lo)?;
    let high = height(hi)?;
    if !low.is_finite() || !high.is_finite() || low.is_sign_positive() == high.is_sign_positive() {
        return None;
    }
    for _ in 0..48 {
        let mid = (lo + hi) * 0.5;
        let value = height(mid)?;
        if !value.is_finite() {
            return None;
        }
        if value == 0.0 {
            return Some(at(mid));
        }
        if value.is_sign_positive() == low.is_sign_positive() {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Some(at((lo + hi) * 0.5))
}

fn matches_contour(stations: &[[f64; 2]], roots: &[[f64; 2]], domain: Domain, grid: usize) -> bool {
    if stations.iter().any(|&[u, v]| {
        !(domain[0][0] < u && u < domain[0][1] && domain[1][0] < v && v < domain[1][1])
    }) {
        return false;
    }
    let point = |[u, v]: [f64; 2]| {
        Vec3::new(
            (u - domain[0][0]) / (domain[0][1] - domain[0][0]),
            (v - domain[1][0]) / (domain[1][1] - domain[1][0]),
            0.0,
        )
    };
    let stations: Vec<_> = stations.iter().copied().map(point).collect();
    roots.iter().copied().map(point).all(|root| {
        stations
            .windows(2)
            .any(|pair| root.distance_to_segment(pair[0], pair[1], 1e-15) <= 2.0 / grid as f64)
    })
}

