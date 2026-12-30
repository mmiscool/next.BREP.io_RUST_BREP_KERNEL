//! Containment for connected straight-edged planar shells. Ordinary STEP
//! topology, orientation, validation and closure still govern shell quality.
//! This certificate concerns only disjointness and which side each cavity is on.

use super::*;
use crate::AnalyticSurface;

pub(super) const SWITCH: &str = "BREP_STEP_VOID_TRIANGLE_COVER";
use brep_geometry::certified_planar::straight_planar_trim::{
    edge_segment_bound, line_clears_trim, line_triangle_orientation, plane_departure,
    reference_planes_distinct, reference_triangle_witness, triangle_axis_gap, triangle_orientation,
    BilinearPlanarChart,
};
use brep_topology::watertight_tessellation::{
    triangulate_planar_region, valid_planar_pslg, FaceVertex,
};
use brep_topology::{
    classification::{affine_ray_trim_uv_band_upper, ray_trim_uv_band_upper},
    containment_lane, trim_sample_count, trim_station,
    ContainmentLane,
};

#[derive(Clone, Copy)]
struct Bounds {
    low: [f64; 3],
    high: [f64; 3],
}

impl Bounds {
    fn for_points(points: impl IntoIterator<Item = Vec3>) -> Self {
        let mut low = [f64::INFINITY; 3];
        let mut high = [f64::NEG_INFINITY; 3];
        for point in points {
            for (i, coord) in xyz(point).into_iter().enumerate() {
                low[i] = low[i].min(coord);
                high[i] = high[i].max(coord);
            }
        }
        Self { low, high }
    }

    fn gap(self, other: Self) -> f64 {
        (0..3)
            .map(|axis| {
                (other.low[axis] - self.high[axis])
                    .max(self.low[axis] - other.high[axis])
                    .next_down()
            })
            .fold(0.0, f64::max)
    }
}

#[derive(Clone, Copy)]
struct Triangle {
    points: [Vec3; 3],
    vertex_ids: [u64; 3],
    bounds: Bounds,
    normal: Vec3,
    sides: [Vec3; 3],
}

impl Triangle {
    fn new(points: [Vec3; 3], vertex_ids: [u64; 3]) -> Self {
        let [a, b, c] = points;
        Self {
            points,
            vertex_ids,
            bounds: Bounds::for_points(points),
            normal: b.sub(a).cross(c.sub(a)),
            sides: [b.sub(a), c.sub(b), a.sub(c)],
        }
    }

    fn vertex_order(&self) -> [usize; 3] {
        let mut order = [0, 1, 2];
        order.sort_unstable_by_key(|&i| self.vertex_ids[i]);
        order
    }

    fn gap(self, other: Self, demand: f64) -> f64 {
        let mut gap = self.bounds.gap(other.bounds);
        if gap > demand {
            return gap;
        }
        let axes = [self.normal, other.normal]
            .into_iter()
            .chain(self.sides.map(|edge| self.normal.cross(edge)))
            .chain(other.sides.map(|edge| other.normal.cross(edge)))
            .chain(
                self.sides
                    .into_iter()
                    .flat_map(|a| other.sides.map(|b| a.cross(b))),
            );
        for axis in axes {
            gap = gap.max(triangle_axis_gap(self.points, other.points, axis));
            if gap > demand {
                break;
            }
        }
        gap
    }
}

struct FaceCover {
    id: u64,
    chart: BilinearPlanarChart,
    same_sense: bool,
    boundary: Vec<[Vec3; 2]>,
    named_edges: Vec<(u64, [u64; 2])>,
    sampled_rings: Vec<Vec<[f64; 2]>>,
    uv_band: f64,
    boundary_departure: f64,
    departure: f64,
    bounds: Bounds,
    triangles: Vec<Triangle>,
}

fn xyz(point: Vec3) -> [f64; 3] {
    [point.x, point.y, point.z]
}

fn xyz_key(point: Vec3) -> [u64; 3] {
    xyz(point).map(|value| if value == 0.0 { 0 } else { value.to_bits() })
}

fn accumulate(edges: &mut HashMap<[u64; 2], i32>, [a, b]: [u64; 2]) {
    let (key, sign) = if a < b { ([a, b], 1) } else { ([b, a], -1) };
    *edges.entry(key).or_default() += sign;
}

fn certificate(
    face: &FaceRecord,
    edges: &HashMap<u64, &EdgeRecord>,
    vertices: &HashMap<u64, Vec3>,
    admission_cap: f64,
    ray_tolerance: f64,
) -> Result<FaceCover, String> {
    let Some(AnalyticSurface::Plane {
        origin,
        u_dir,
        v_dir,
        ..
    }) = face.surface.analytic()
    else {
        return Err("carrier preparation needs a recognized plane".into());
    };
    if face.surface.closed_directions()? != (false, false)
        || !matches!(
            containment_lane(face)?,
            ContainmentLane::Generic {
                sphere_chart: false
            }
        )
    {
        return Err("the trim reader does not use ordinary planar containment".into());
    }
    let chart = BilinearPlanarChart::new(&face.surface)?;
    let (axis, positive) = chart.projection();
    let positive = positive == face.same_sense;
    let [x, y] = [(axis + 1) % 3, (axis + 2) % 3];
    let winding = if positive { 1.0 } else { -1.0 };
    let mut boundary = Vec::new();
    let mut rings = Vec::new();
    let mut named_edges = Vec::new();
    let mut sampled_rings = Vec::new();
    let mut authored = HashMap::default();
    let mut by_point = HashMap::default();
    let mut boundary_departure = 0.0_f64;
    let mut edge_departure = 0.0_f64;

    for ring in &face.loops {
        let mut chain = Vec::new();
        let mut contour = Vec::new();
        let mut trims = Vec::new();
        let mut sampled = Vec::new();
        let mut segments = Vec::new();
        for coedge in &ring.coedges {
            let edge = edges.get(&coedge.edge_id).ok_or("missing boundary edge")?;
            if edge.degenerate {
                return Err(format!("edge {} is degenerate", edge.id));
            }
            let [a, b] = [edge.start_vertex_id, edge.end_vertex_id];
            let [p, q] = [
                *vertices.get(&a).ok_or("missing vertex")?,
                *vertices.get(&b).ok_or("missing vertex")?,
            ];
            edge_departure = edge_departure.max(
                edge_segment_bound(&edge.curve, [edge.t0, edge.t1], [p, q])
                    .map_err(|why| format!("edge {}: {why}", edge.id))?,
            );
            let ([a, b], [p, q]) = if coedge.forward {
                ([a, b], [p, q])
            } else {
                ([b, a], [q, p])
            };
            let distance = plane_departure(p, *origin, *u_dir, *v_dir)
                .ok_or_else(|| format!("vertex {a} has no finite plane distance"))?;
            if distance > admission_cap {
                return Err(format!(
                    "vertex {a} is {distance:.9e} mm off its plane, cap {admission_cap:.9e} mm"
                ));
            }
            if a == b || by_point.insert(xyz_key(p), a).is_some() {
                return Err(format!("vertex {a} repeats a reference boundary point"));
            }
            let trim = chart
                .trim_sweep(&coedge.pcurve, [p, q])
                .map_err(|why| format!("coedge {}: {why}", coedge.id))?;
            boundary_departure = boundary_departure.max(trim.departure);
            trims.push(trim);

            // Use the same parameters and the same rounded evaluation as the
            // classifier's sampled retained loop, including its omitted end.
            let curve = &coedge.pcurve;
            let [start, end] = curve.domain()?;
            let count = trim_sample_count(curve);
            let stations = (0..count)
                .map(|i| {
                    curve
                        .evaluate(trim_station(start, end, i, count))
                        .map(|p| [p.x, p.y])
                })
                .collect::<Result<Vec<_>, _>>()?;
            sampled.push(stations);
            chain.push([a, b]);
            named_edges.push((edge.id, [a, b]));
            accumulate(&mut authored, [a, b]);
            segments.push([p, q]);
            let coord = xyz(p);
            contour.push(FaceVertex {
                uv: [coord[x], winding * coord[y]],
                position: p,
            });
        }
        if chain.len() < 3 {
            return Err("a reference ring needs at least three directed edges".into());
        }
        for (i, ends) in segments.iter().copied().enumerate() {
            let next = (i + 1) % chain.len();
            if chain[i][1] != chain[next][0] {
                return Err("a reference ring does not close by vertex ID".into());
            }
            boundary_departure = boundary_departure
                .max(chart.trim_join_departure(&trims[i], &trims[next], ends[1])?)
                .max(chart.sampled_trim_departure(&sampled[i], sampled[next][0], ends)?);
        }
        boundary.extend(segments);
        rings.push(contour);
        sampled_rings.push(sampled.into_iter().flatten().collect());
    }
    let (outer, holes) = rings.split_first().ok_or("no retained face bounds")?;
    if !valid_planar_pslg(outer, holes) {
        return Err("reference polygon with holes has unproved order".into());
    }
    let departure = chart
        .swept_face_bound(
            by_point.values().map(|id| vertices[id]),
            edge_departure,
            boundary_departure,
        )?
        .max(boundary_departure)
        .max(edge_departure);
    boundary_departure = boundary_departure.max(edge_departure);
    let points = |ring: &[FaceVertex]| ring.iter().map(|p| (p.uv, p.position)).collect::<Vec<_>>();
    let hole_points = holes.iter().map(|ring| points(ring)).collect::<Vec<_>>();
    let triangles = triangulate_planar_region(&points(outer), &hole_points);
    if triangles.is_empty() {
        return Err("reference triangulation is empty".into());
    }
    let mut covered = HashMap::default();
    let mut reference_triangles = Vec::with_capacity(triangles.len());
    for triangle in triangles {
        if !triangle_orientation(triangle, axis, positive) {
            return Err("a reference triangle lacks strict positive orientation".into());
        }
        let [Some(a), Some(b), Some(c)] = triangle.map(|p| by_point.get(&xyz_key(p)).copied())
        else {
            return Err("the triangulation changed a named vertex".into());
        };
        for side in [[a, b], [b, c], [c, a]] {
            accumulate(&mut covered, side);
        }
        reference_triangles.push(Triangle::new(triangle, [a, b, c]));
    }
    covered.retain(|_, count| *count != 0);
    if covered != authored {
        return Err("directed triangle edges do not cancel to the retained loops".into());
    }

    // Each exact or sampled retained boundary is matched to its indexed
    // reference chain by straight strips. For sampled paths this includes
    // the actual rounded stations and the shortcut to the next coedge. The
    // strips and all filled material project inside the grown reference
    // footprint by winding invariance. The full height envelope puts the
    // stored face, reference triangles and strips in the same vertical slab
    // over that footprint, inside the charged triangle cover.
    //
    // The actual face minus its reference, closed with these strips, is a
    // cycle. Outside the slab it has zero winding: a vertical half-line
    // pointing away from the slab escapes to infinity. This argument works
    // with either retained-loop interpretation without asking their local
    // trims to sew exactly on adjacent faces.
    let uv_band = match chart.affine_partial_length_lower() {
        Some(lower) => affine_ray_trim_uv_band_upper(&face.surface, ray_tolerance, lower),
        None => ray_trim_uv_band_upper(&face.surface, ray_tolerance),
    };
    Ok(FaceCover {
        id: face.id,
        chart,
        same_sense: face.same_sense,
        boundary,
        named_edges,
        sampled_rings,
        uv_band,
        boundary_departure,
        departure,
        bounds: Bounds::for_points(reference_triangles.iter().flat_map(|triangle| triangle.points)),
        triangles: reference_triangles,
    })
}

fn certify_reference_cycle(faces: &[FaceCover]) -> Result<(), String> {
    let mut uses = HashMap::default();
    for &(edge, [a, b]) in faces.iter().flat_map(|face| &face.named_edges) {
        let (first, count) = uses.entry(edge).or_insert(([a, b], 0));
        if *count > 0 && *first != [b, a] {
            return Err(format!(
                "reference edge {edge} lacks an opposite directed incidence"
            ));
        }
        *count += 1;
    }
    if let Some((edge, _)) = uses.iter().find(|(_, (_, count))| *count != 2) {
        return Err(format!("reference edge {edge} has no unique opposite use"));
    }
    Ok(())
}

fn separate(first: &[FaceCover], second: &[FaceCover], margin: f64) -> Result<(), String> {
    for a in first {
        for b in second {
            let demand = ((a.departure + b.departure).next_up() + margin).next_up();
            if !demand.is_finite() {
                return Err("inter-shell clearance demand is not finite".into());
            }
            if a.bounds.gap(b.bounds) > demand {
                continue;
            }
            for &p in &a.triangles {
                for &q in &b.triangles {
                    let gap = p.gap(q, demand);
                    if gap <= demand {
                        return Err(format!(
                            "faces {} and {}: triangle gap lower bound {gap:.9e} mm, demand {demand:.9e} mm",
                            a.id, b.id
                        ));
                    }
                }
            }
        }
    }
    Ok(())
}

/// Resolve every forward crossing of the closed reference shell and its
/// retained faces. The ray misses the strips connecting the two readings.
/// Their projected windings agree, and their depths share an interval that
/// lies wholly forward or wholly behind the witness. Forward intervals are
/// isolated and their signs alternate from the exterior at infinity. The real
/// trim reader must give the same material answer at every possible hit.
fn ray_side(
    point: Vec3,
    direction: Vec3,
    shell: &[FaceCover],
    inward: bool,
    margin: f64,
) -> Option<bool> {
    let mut hits = Vec::new();
    for face in shell {
        let reference = face.triangles.iter().flat_map(|triangle| triangle.points);
        let (depth, forward) = face.chart.ray_depth(point, direction, reference, margin)?;
        if depth[1] < 0.0 {
            continue;
        }
        let charge = (face.boundary_departure + margin).next_up();
        if !charge.is_finite()
            || face
                .boundary
                .iter()
                .any(|&edge| !line_clears_trim(point, direction, edge, charge))
        {
            return None;
        }
        let mut material = false;
        for triangle in &face.triangles {
            if let Some(orientation) = line_triangle_orientation(point, direction, triangle.points)?
            {
                if material || orientation != (forward == face.same_sense) {
                    return None;
                }
                material = true;
            }
        }
        if !face.chart.ray_trim_agrees(
            point,
            direction,
            &face.sampled_rings,
            margin,
            face.uv_band,
            material,
        ) {
            return None;
        }
        if material {
            if depth[0] <= 0.0 {
                return None;
            }
            let outward = (forward == face.same_sense) != inward;
            hits.push((depth, outward));
        }
    }
    hits.sort_unstable_by(|a, b| b.0[0].total_cmp(&a.0[0]));
    let mut inside = false;
    let mut previous = f64::INFINITY;
    for ([near, far], outward) in hits {
        if far >= previous || outward == inside {
            return None;
        }
        inside = outward;
        previous = near;
    }
    Some(inside)
}

fn witness_side(
    source: &[FaceCover],
    target: &[FaceCover],
    inward: bool,
    margin: f64,
) -> Option<bool> {
    // The connected reference triangles link all source faces along their
    // named edges. Their charged slabs include the motion to the actual source
    // patches and collars. Inter-shell separation keeps all these sets off the
    // target cycle and its slabs, so the source side is constant throughout.
    const WITNESS_LIMIT: usize = 8;
    let directions = [
        Vec3::new(1.0, 0.41, 0.73),
        Vec3::new(0.29, -1.0, 0.58),
        Vec3::new(-0.63, 0.37, 1.0),
        Vec3::new(1.0, -0.729, -0.247),
        Vec3::new(-0.366, 1.0, -0.803),
    ];
    let attempt = |point, charge| {
        directions
            .into_iter()
            .find_map(|direction| ray_side(point, direction, target, inward, charge))
    };
    let mut visited = HashSet::default();
    let vertex = source
        .iter()
        .flat_map(|face| &face.triangles)
        .flat_map(|triangle| triangle.points)
        .filter(|&point| visited.insert(xyz_key(point)))
        .take(WITNESS_LIMIT)
        .find_map(|point| attempt(point, margin));
    if vertex.is_some() {
        return vertex;
    }

    // Aligned shells can put every vertex on a level where the rounded trim
    // crossings are undecided. Try one interior start per distinct plane.
    let mut faces: Vec<_> = source.iter().collect();
    faces.sort_unstable_by_key(|face| face.id);
    let mut planes = Vec::new();
    for face in faces {
        let Some(triangle) = face.triangles.iter()
            .filter(|triangle| {
                planes.iter().all(|&plane| reference_planes_distinct(plane, triangle.points))
            })
            .min_by_key(|triangle| triangle.vertex_order().map(|i| triangle.vertex_ids[i]))
        else {
            continue;
        };
        let ordered = triangle.vertex_order().map(|i| triangle.points[i]);
        let Some((point, error)) = reference_triangle_witness(ordered) else {
            continue;
        };
        // The rounded start and its exact reference point remain on the same
        // side of the target when their displacement fits the separation margin.
        if error >= margin {
            continue;
        }
        planes.push(triangle.points);
        if let Some(side) = attempt(point, (margin + error).next_up()) {
            return Some(side);
        }
        if planes.len() == WITNESS_LIMIT {
            break;
        }
    }
    None
}

pub(super) fn certify(
    solid: &BrepSolid,
    band: f64,
    admission_cap: f64,
    ray_tolerance: f64,
) -> Result<(), String> {
    let connectivity = crate::solid_connectivity(solid);
    if connectivity
        .shells
        .iter()
        .any(|shell| shell.components != 1)
        || !connectivity.cross_shell_edges.is_empty()
        || !connectivity.pinch_vertices.is_empty()
    {
        return Err("the reference witness requires one connected component per shell".into());
    }
    let extent = solid
        .vertices
        .iter()
        .map(|v| v.point.length())
        .fold(1.0_f64, f64::max);
    let margin = band.max(1024.0 * f64::EPSILON * extent);
    let edges = solid.edges.iter().map(|edge| (edge.id, edge)).collect();
    let vertices = solid
        .vertices
        .iter()
        .map(|vertex| (vertex.id, vertex.point))
        .collect();
    let mut shells = Vec::new();
    // Bound the pair work independently of the adaptive carrier/trim proof.
    const TRIANGLE_LIMIT: usize = 2048;
    let mut triangles = 0;
    for shell in &solid.shells {
        let mut faces = Vec::new();
        for face in &shell.faces {
            let cover = certificate(face, &edges, &vertices, admission_cap, ray_tolerance)
                .map_err(|why| format!("shell {} face {}: {why}", shell.id, face.id))?;
            triangles += cover.triangles.len();
            if triangles > TRIANGLE_LIMIT {
                return Err(format!("triangle budget {TRIANGLE_LIMIT} exceeded"));
            }
            faces.push(cover);
        }
        certify_reference_cycle(&faces).map_err(|why| format!("shell {}: {why}", shell.id))?;
        shells.push(faces);
    }
    for (i, first) in shells.iter().enumerate() {
        for second in shells.iter().skip(i + 1) {
            separate(first, second, margin)?;
        }
    }
    for (i, source) in shells.iter().enumerate().skip(1) {
        for (j, target) in shells.iter().enumerate().filter(|(j, _)| *j != i) {
            let side = witness_side(source, target, j > 0, margin).ok_or_else(|| {
                format!("no isolated stored-shell witness for void {i} against shell {j}")
            })?;
            if side != (j == 0) {
                return Err(if j == 0 {
                    format!("void {i} is outside the outer shell")
                } else {
                    format!("void {i} lies inside void {j}")
                });
            }
        }
    }
    Ok(())
}

