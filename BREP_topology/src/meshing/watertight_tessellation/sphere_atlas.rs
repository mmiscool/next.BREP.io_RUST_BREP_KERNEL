//! Watertight tessellation of a spherical face through the pole-free cube atlas.
//!
//! The generic path meshes a face in its own parameter domain.  For a sphere that
//! domain is polar, and every one of its defects lands in the mesh: the two poles
//! are whole parameter lines collapsed to a point, so the triangulation fans
//! thousands of slivers into them and the surface normal there has to be faked;
//! the seam is a periodic identification, so a trim region that straddles it is
//! not a connected parameter set at all and needs an unwrapping pass to become
//! one.  A cut placed ON either defect is where the special cases run out.
//!
//! Here the face is meshed in the six cube charts of
//! [`crate::sphere_chart::SphereAtlas`] instead.  Each chart is a regular square
//! with no pole and no periodicity, so a former pole is an ordinary interior
//! point and a former seam is an ordinary interior line.  The charts are internal
//! and must stay so:
//!
//! * **No topology.**  The face keeps its identity, its name and its loops; the
//!   atlas mints no edge and no face, and nothing about it is stored.
//! * **No crack.**  A chart boundary is subdivided ONCE, by the cube edge that
//!   carries it, and both charts read that one subdivision through a shared
//!   vertex table keyed by global index — so the two charts meeting along a cube
//!   edge emit the identical vertices, not merely coincident ones.
//! * **No T-junction against the neighbouring face.**  Where a trim polyline
//!   crosses a chart boundary, the crossing must be a point the shared
//!   edge-sample table already holds, so the face on the other side of that edge
//!   has it too.  `edge_sampling::sample_all_edges` inserts them for exactly this
//!   reason; this module only consumes what is there and never invents a boundary
//!   point of its own.
//!
//! Material is decided by [`crate::sphere_chart::SphericalRegion`] — the same
//! classifier the trim query uses — so the mesh and `parameter_point_in_face`
//! cannot disagree about which side of a trim curve is solid.
//!
//! The lane declines (returns `false`, leaving the face to the existing path
//! untouched) whenever anything is not as it expects: a surface that is not a
//! sphere, a chart whose constrained triangulation had to split a constraint, or
//! a chart mesh that fails its own manifold check.

use super::*;
use super::triangulate::BoundaryIndex;
use crate::sphere_chart::{
    chart_grid_divisions, chart_grid_parameters, cube_edge_divisions, cube_edge_parameters,
    ChartSide, SphereAtlas, SphericalRegion, CHART_COUNT, CUBE_CORNER_COUNT, CUBE_EDGE_COUNT,
};

/// Slack, in chart coordinates, for "this trim vertex is ON the chart square's
/// boundary".  Trim vertices land there because a boundary crossing was solved
/// for them, so the residual is rounding, not modelling error.
///
/// This is the SAME test [`chart_uv`] clamps by, and that is the point: a vertex
/// the clamp moves onto the boundary but the pinning does not file against the
/// cube edge becomes a second vertex at a position the ring already holds, and
/// the triangulator refuses the coincidence. One test, one answer.
const ON_EDGE_TOLERANCE: f64 = 1e-9;

/// Interior grid points closer than this fraction of the local grid spacing to a
/// constraint are dropped: they would only produce slivers against it.
const CONSTRAINT_CLEARANCE: f64 = 0.35;
const REFINE_CONSTRAINT_CLEARANCE: f64 = 1e-9;

/// Small charts can scan their constraints without building an index.
const CONSTRAINT_INDEX_MIN_TESTS: usize = 100_000;

/// Refinement passes that may add interior points to hold the chord tolerance in
/// a chart the trim left coarse.
const MAX_REFINE_PASSES: usize = 3;
const CERTIFIED_REFINE_PASSES: usize = 10;
const CERTIFIED_FACE_POINTS: usize = 6_000_000;

/// Refinement passes inside a small material cap ([`small_material_cap`]) whose
/// trim lies within one chart grid step of its axis, while
/// [`SMALL_CAP_REFINE_POINTS`] holds: the chart grid stops at 96 divisions a
/// quarter turn, so such a cap has no interior grid point and three passes leave
/// its triangles far over the chord (brep-bench
/// tangent/thin-lens: each cap 0.0045 across on a ball of radius 5 meshed 1.6 %
/// under the lens's volume at every chord from 1e-9 to 1e-11). A wider cap has
/// grid points of its own, and more passes there only split slivers at its cusps
/// (midsphere-common's corner patches: vertices closer than a float apart).
const SMALL_CAP_REFINE_PASSES: usize = 24;

/// The interior points a chart may gain from refinement inside a small cap.
const SMALL_CAP_REFINE_POINTS: usize = 200_000;

/// A vertex of the atlas mesh, addressed by a GLOBAL index so that a point on a
/// cube edge or corner is one vertex, not one per chart.
struct AtlasVertices {
    positions: Vec<Vec3>,
    /// Cube corner index -> global vertex index, allocated on first use.
    corners: [Option<usize>; CUBE_CORNER_COUNT],
}

impl AtlasVertices {
    fn new() -> Self {
        Self {
            positions: Vec::new(),
            corners: [None; CUBE_CORNER_COUNT],
        }
    }

    fn push(&mut self, position: Vec3) -> usize {
        self.positions.push(position);
        self.positions.len() - 1
    }
}

/// One subdivision point of a cube edge: its edge parameter and the global
/// vertex it names.  Both charts that meet along the edge walk this same list.
#[derive(Clone, Copy)]
struct EdgePoint {
    q: f64,
    vertex: usize,
}

/// A trim polyline piece confined to one chart, in that chart's coordinates.
struct ChartChain {
    /// `(s, t)` and global vertex index, in traversal order.
    points: Vec<([f64; 2], usize)>,
}

/// Decline this face to the existing path, naming the reason when asked.
///
/// A decline is not a failure — it is the lane refusing to guess — but a SILENT
/// decline is indistinguishable from the lane never having engaged, and that
/// difference is most of what a diagnostic session needs to know.
fn decline(face_id: u32, why: &str) -> Result<bool, String> {
    if brep_geometry::env_read::var("BREP_DEBUG_SPHERE_CHARTS").is_ok() {
        eprintln!("[sphere-atlas] face {face_id}: DECLINED — {why}");
    }
    Ok(false)
}

pub(super) fn tessellate_spherical_face_watertight(
    face: &FaceRecord,
    samples: &HashMap<u64, EdgeSamples>,
    chord_tolerance: f64,
    face_id: u32,
    mesh: &mut Mesh,
) -> Result<bool, String> {
    let mode = sphere_certificate::mode();
    if mode == crate::env_read::Mode::Off || env_read!("BREP_NO_SPHERE_CHARTS").is_some() {
        return tessellate_spherical_face(face, samples, chord_tolerance, face_id, mesh, None);
    }
    let Some(atlas) = SphereAtlas::of_surface(&face.surface) else {
        return Ok(false);
    };
    let Some(certificate) = sphere_certificate::Certificate::recognize(&face.surface, atlas) else {
        if mode == crate::env_read::Mode::Check || env_read!("BREP_DEBUG_SPHERE_CHARTS").is_some() {
            eprintln!("SPHERE_ATLAS_CERTIFIED_CHORD id={} carrier reconstruction declined", face.id);
        }
        return tessellate_spherical_face(face, samples, chord_tolerance, face_id, mesh, None);
    };
    let chord = export_chord_for_radius(chord_tolerance, atlas.radius);
    let fits_legacy_grid = certificate
        .divisions(chord)
        .is_some_and(|(seam, grid)| seam <= 80 && grid <= 96);
    let start = MeshEnd::at(mesh);
    if mode == crate::env_read::Mode::Check {
        let result = tessellate_spherical_face(face, samples, chord_tolerance, face_id, mesh, None);
        report_certificate(face, "legacy", mesh, start.indices, chord, certificate, &result);
        if fits_legacy_grid && result == Ok(true) && certificate.accepts_mesh(mesh, start.indices, chord) {
            report_certificate(face, "candidate_reused", mesh, start.indices, chord, certificate, &result);
        } else {
            let mut trial = Mesh::default();
            let proposed = tessellate_spherical_face(face, samples, chord_tolerance, face_id, &mut trial, Some(certificate));
            report_certificate(face, "candidate", &trial, 0, chord, certificate, &proposed);
        }
        return result;
    }
    // Keep already certified meshes at ordinary resolutions. At fine chords
    // the legacy station caps would cause an expensive uncertified trial.
    if fits_legacy_grid {
        let result = tessellate_spherical_face(face, samples, chord_tolerance, face_id, mesh, None);
        if result == Ok(true) && certificate.accepts_mesh(mesh, start.indices, chord) {
            return result;
        }
        start.restore(mesh);
    }
    if tessellate_spherical_face(face, samples, chord_tolerance, face_id, mesh, Some(certificate)) == Ok(true) {
        return Ok(true);
    }
    start.restore(mesh);
    tessellate_spherical_face(face, samples, chord_tolerance, face_id, mesh, None)
}

pub(super) fn metric_interior_mode() -> crate::env_read::Mode {
    crate::mode_switch!("BREP_SPHERE_ATLAS_METRIC_INTERIOR", true)
}

/// Default off. A chart crossing found on a boundary chord within
/// [`ON_EDGE_TOLERANCE`] times the radius of the chord's end is that end, when
/// the end itself lies on the chart square's side: see
/// [`absorb_crossings_at_samples`].
pub(super) fn crossing_at_sample() -> bool {
    crate::switch!("BREP_SPHERE_CHART_CROSSING_AT_SAMPLE", true)
}

/// Drop a piece of a split boundary chord that only joins a shared edge sample
/// to a chart crossing beside it, and let the next piece start at the sample.
///
/// `sample_all_edges` puts a sample where the edge CURVE crosses a cube edge;
/// [`SphereAtlas::split_segment`] then solves the crossing again on the CHORD
/// from that sample to the next. The two roots differ by rounding (1e-11 to
/// 3e-9 on the conformance suite's rounded prisms and two-sphere overlap, and
/// further when a second sphere's crossing was merged into the first), and
/// when the gap is over the splitter's endpoint fraction the sphere gains a
/// boundary vertex the neighbouring face does not hold: three open edges at
/// each such sample. The sample is kept only when [`chart_sides`] files it on
/// a side of both charts the dropped crossing joined, so step 3 pins it to the
/// cube edge as it pins a sample that lies exactly on it; otherwise the pieces
/// are left as they were.
fn absorb_crossings_at_samples(atlas: &SphereAtlas, pieces: &mut Vec<crate::sphere_chart::ChartSegment>, a: Vec3, b: Vec3) {
    let reach = ON_EDGE_TOLERANCE * atlas.radius;
    // On the side of BOTH charts: whichever of them names the point first in
    // step 3 then files it against the cube edge.
    let on_both_sides = |near: usize, far: usize, point: Vec3| {
        !chart_sides(atlas, near, point).is_empty() && !chart_sides(atlas, far, point).is_empty()
    };
    let same = |p: Vec3, q: Vec3| p.x.to_bits() == q.x.to_bits() && p.y.to_bits() == q.y.to_bits() && p.z.to_bits() == q.z.to_bits();
    if pieces.len() >= 2
        && same(pieces[0].start, a)
        && pieces[0].end.sub(a).length() <= reach
        && on_both_sides(pieces[0].chart, pieces[1].chart, a)
    {
        pieces.remove(0);
        pieces[0].start = a;
    }
    let last = pieces.len().wrapping_sub(1);
    if pieces.len() >= 2
        && same(pieces[last].end, b)
        && pieces[last].start.sub(b).length() <= reach
        && on_both_sides(pieces[last].chart, pieces[last - 1].chart, b)
    {
        pieces.pop();
        pieces[last - 1].end = b;
    }
}

#[derive(Clone, Copy)]
enum InteriorGrid {
    EqualAngle,
    Metric,
}

fn report_certificate(
    face: &FaceRecord,
    label: &str,
    mesh: &Mesh,
    first: usize,
    chord: f64,
    certificate: sphere_certificate::Certificate,
    outcome: &Result<bool, String>,
) {
    let (count, outside, max, mean) = certificate.mesh_stats(mesh, first, chord);
    eprintln!(
        "SPHERE_ATLAS_CERTIFIED_CHORD id={} {label} chord={chord:.9e} triangles={count} over={outside} max_bound={max:.9e} mean_bound={mean:.9e} result={outcome:?}",
        face.id,
    );
}

fn certify_chart_seam(
    atlas: &SphereAtlas,
    edge: usize,
    mut points: Vec<EdgePoint>,
    trim_spans: &[(f64, f64)],
    vertices: &mut AtlasVertices,
    certificate: sphere_certificate::Certificate,
    chord: f64,
) -> Result<Option<Vec<EdgePoint>>, String> {
    for _ in 0..8 {
        let mut next = Vec::with_capacity(points.len() * 2);
        for pair in points.windows(2) {
            let (a, b) = (&pair[0], &pair[1]);
            next.push(*a);
            let p = vertices.positions[a.vertex];
            let r = vertices.positions[b.vertex];
            if certificate.triangle([p, r, r]) <= chord {
                continue;
            }
            let q = 0.5 * (a.q + b.q);
            if trim_spans.iter().any(|&(low, high)| (low..=high).contains(&q))
                || certificate.triangle([p; 3]) >= chord
                || certificate.triangle([r; 3]) >= chord
            {
                return Ok(None);
            }
            next.push(EdgePoint { q, vertex: vertices.push(atlas.edge_point(edge, q)?) });
        }
        if next.len() + 1 == points.len() {
            return Ok(Some(points));
        }
        let last = points.last().expect("cube edge ends");
        next.push(EdgePoint { q: last.q, vertex: last.vertex });
        if next.len() > 8192 {
            return Ok(None);
        }
        points = next;
    }
    Ok(None)
}

fn tessellate_spherical_face(
    face: &FaceRecord,
    samples: &HashMap<u64, EdgeSamples>,
    chord_tolerance: f64,
    face_id: u32,
    mesh: &mut Mesh,
    certificate: Option<sphere_certificate::Certificate>,
) -> Result<bool, String> {
    if env_read!("BREP_NO_SPHERE_CHARTS").is_some() {
        return Ok(false);
    }
    let Some(atlas) = SphereAtlas::of_surface(&face.surface) else {
        return Ok(false);
    };
    let chord_tolerance = export_chord_for_radius(chord_tolerance, atlas.radius);
    // Which way the surface's OWN parameterization faces.  The loop convention
    // (material to the left) is stated against `Su x Sv`, and a reflected sphere
    // has it pointing inward, so this cannot be assumed.
    let outward = atlas.parameterization_is_outward(&face.surface)?;

    // 1. The trim, as 3D segments built from the SHARED edge samples: the exact
    //    positions the neighbouring faces will use.
    //
    //    An edge used TWICE by this one face is a SLIT — the parametric seam of a
    //    ball the trim never cut. It bounds no material, and it is dropped here
    //    rather than left to cancel later, so the classifier and the triangulation
    //    see the same boundary. Leaving it in would also stitch a column of
    //    constraint points down the seam and hem it with slivers, which is the
    //    polar domain's artefact reappearing in a mesh that has no seam.
    let mut slit: HashMap<u64, usize> = HashMap::new();
    for coedge in face.loops.iter().flat_map(|record| record.coedges.iter()) {
        *slit.entry(coedge.edge_id).or_insert(0) += 1;
    }
    let mut boundary: Vec<(Vec3, Vec3)> = Vec::new();
    for coedge in face.loops.iter().flat_map(|record| record.coedges.iter()) {
        if slit.get(&coedge.edge_id).copied().unwrap_or(0) >= 2 {
            continue;
        }
        let edge_samples = samples
            .get(&coedge.edge_id)
            .ok_or("sphere atlas: missing edge samples")?;
        let count = edge_samples.positions.len();
        for index in 0..count.saturating_sub(1) {
            let (a, b) = if coedge.forward {
                (edge_samples.positions[index], edge_samples.positions[index + 1])
            } else {
                (
                    edge_samples.positions[count - 1 - index],
                    edge_samples.positions[count - 2 - index],
                )
            };
            boundary.push((a, b));
        }
    }
    // The material-left convention is stated against the FACE normal, which for a
    // cavity wall points INTO the sphere: `same_sense` alone and the surface
    // normal alone are each half the answer.
    let outward_face_normal = face.same_sense == outward;
    let region = SphericalRegion::from_segments(atlas.centre, &boundary, outward_face_normal);
    if !region.is_decidable() {
        // The classifier could not place a seed. Declining hands the face to the
        // existing path unchanged; answering anyway would keep every triangle and
        // mesh the whole ball twice, with nothing in the output to say so.
        return decline(face_id, "no seed: the region could not be classified");
    }

    // SMALL CAP: the material lies in a cap the trim bounds, so refinement
    // outside it only builds triangles step 7 throws away.
    let material_cap = small_material_cap(&atlas, &boundary, &region, chord_tolerance, certificate.is_some());

    // 2. Cut every trim segment at the chart boundaries.  Pieces come back
    //    already assigned to one chart each; a crossing point is a function of
    //    the segment alone, so the two charts sharing it agree exactly.
    let mut vertices = AtlasVertices::new();
    let mut segments = Vec::new();
    let absorb = crossing_at_sample();
    for &(a, b) in &boundary {
        let mut pieces = atlas.split_segment(a, b)?;
        if absorb {
            absorb_crossings_at_samples(&atlas, &mut pieces, a, b);
        }
        segments.extend(pieces);
    }
    if let Some(certificate) = certificate {
        if segments.iter().any(|piece| certificate.triangle([piece.start, piece.end, piece.end]) > chord_tolerance) {
            return decline(face_id, "an authored trim segment exceeds the certified sphere chord");
        }
    }

    // 3. Name every trim vertex once, and file the ones that landed on a cube
    //    edge or corner against that edge or corner so the chart boundary is
    //    subdivided at exactly the same place from both sides.
    let mut trim_vertex: HashMap<[u64; 3], usize> = HashMap::new();
    let mut edge_pinned: Vec<Vec<(f64, usize)>> = vec![Vec::new(); CUBE_EDGE_COUNT];
    let key = |p: Vec3| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
    let name = |vertices: &mut AtlasVertices,
                trim_vertex: &mut HashMap<[u64; 3], usize>,
                edge_pinned: &mut Vec<Vec<(f64, usize)>>,
                chart: usize,
                point: Vec3|
     -> usize {
        if let Some(&index) = trim_vertex.get(&key(point)) {
            return index;
        }
        let index = vertices.push(point);
        trim_vertex.insert(key(point), index);
        let sides = chart_sides(&atlas, chart, point);
        for &(side, edge, q) in &sides {
            let _ = side;
            edge_pinned[edge].push((q, index));
        }
        if sides.len() >= 2 {
            // Two sides at once is a cube CORNER. Pin it so all three charts
            // meeting there address one vertex, by name rather than by proximity.
            let (_, edge, q) = sides[0];
            let corner = crate::sphere_chart::cube_edge_corner(edge, q > 0.0);
            vertices.corners[corner] = Some(index);
        }
        index
    };

    // Stretches of a cube edge the trim itself runs along. The trim's own samples
    // are the ONLY subdivision the neighbouring face has there, so the shared
    // edge list must not carry a generated point inside one: that point would be
    // on the sphere's boundary polyline and absent from the neighbour's — a
    // T-junction, which is a crack.
    let mut edge_spans: Vec<Vec<(f64, f64)>> = vec![Vec::new(); CUBE_EDGE_COUNT];
    for segment in &segments {
        name(&mut vertices, &mut trim_vertex, &mut edge_pinned, segment.chart, segment.start);
        name(&mut vertices, &mut trim_vertex, &mut edge_pinned, segment.chart, segment.end);
        if let Some((edge, a, b)) = shared_chart_side(&atlas, segment.chart, segment.start, segment.end)
        {
            edge_spans[edge].push((a.min(b), a.max(b)));
        }
    }

    // 4. Subdivide the twelve cube edges once each, merging the pinned trim
    //    points into the shared parameter list.  A generated point that collides
    //    with a pinned one is dropped: the pinned point is the one the trim (and
    //    therefore the neighbouring face) already holds.
    let layout = if let Some(certificate) = certificate {
        let Some((seam, grid)) = certificate.divisions(chord_tolerance) else {
            return decline(face_id, "certified sphere station budget");
        };
        Some((certificate, seam, grid))
    } else {
        None
    };
    let divisions = layout.map_or_else(
        || cube_edge_divisions(atlas.radius, chord_tolerance),
        |(_, seam, _)| seam,
    );
    let base = cube_edge_parameters(divisions);
    let spacing = 2.0 / divisions as f64;
    let mut edge_points: Vec<Vec<EdgePoint>> = Vec::with_capacity(CUBE_EDGE_COUNT);
    for edge in 0..CUBE_EDGE_COUNT {
        let mut pinned = edge_pinned[edge].clone();
        pinned.sort_by(|a, b| a.0.total_cmp(&b.0));
        pinned.dedup_by(|a, b| (a.0 - b.0).abs() <= 1e-12);
        let mut list: Vec<EdgePoint> = Vec::with_capacity(base.len() + pinned.len());
        for &q in &base {
            if q.abs() >= 1.0 {
                let corner = crate::sphere_chart::cube_edge_corner(edge, q > 0.0);
                // A trim point that landed on this corner IS the corner: it is
                // what the neighbouring face holds, and minting the canonical
                // point beside it would leave two vertices a few ulps apart —
                // one per face — which is a crack however small it looks.
                let vertex = match pinned
                    .iter()
                    .find(|(pin, _)| (pin - q).abs() <= 1e-9)
                    .map(|(_, vertex)| *vertex)
                    .or(vertices.corners[corner])
                {
                    Some(existing) => existing,
                    None => {
                        let point = corner_point(&atlas, corner)?;
                        let index = vertices.push(point);
                        vertices.corners[corner] = Some(index);
                        index
                    }
                };
                list.push(EdgePoint { q, vertex });
                continue;
            }
            if pinned
                .iter()
                .any(|(pin, _)| (pin - q).abs() <= 0.25 * spacing)
            {
                continue;
            }
            if edge_spans[edge]
                .iter()
                .any(|(low, high)| q > low + 1e-12 && q < high - 1e-12)
            {
                continue;
            }
            list.push(EdgePoint {
                q,
                vertex: vertices.push(atlas.edge_point(edge, q)?),
            });
        }
        for &(q, vertex) in &pinned {
            list.push(EdgePoint { q, vertex });
        }
        list.sort_by(|a, b| a.q.total_cmp(&b.q));
        list.dedup_by(|a, b| a.vertex == b.vertex);
        if let Some((certificate, _, _)) = layout {
            let Some(repaired) = certify_chart_seam(
                &atlas, edge, list, &edge_spans[edge], &mut vertices, certificate, chord_tolerance,
            )? else {
                return decline(face_id, "a cube seam could not meet the certified sphere chord");
            };
            list = repaired;
        }
        edge_points.push(list);
    }

    // 5. Trim segments, grouped per chart into chains, and the set of vertex
    //    pairs that a mesh edge may not cross (the material boundary).
    let mut blocking: rustc_hash::FxHashSet<(usize, usize)> = rustc_hash::FxHashSet::default();
    let mut chains: Vec<Vec<ChartChain>> = (0..CHART_COUNT).map(|_| Vec::new()).collect();
    for segment in &segments {
        let start = trim_vertex[&key(segment.start)];
        let end = trim_vertex[&key(segment.end)];
        if start == end {
            continue;
        }
        blocking.insert(ordered(start, end));
        // A segment that runs ALONG a cube edge is already in that edge's
        // subdivision; adding it again would cross the boundary constraint and
        // force the triangulator to split one of them.  Blocking the covered
        // stretch of the edge is the same instruction without the conflict.
        if shared_chart_side(&atlas, segment.chart, segment.start, segment.end)
            .is_some_and(|(edge, _, _)| {
                block_edge_span(&edge_points[edge], start, end, &mut blocking)
            })
        {
            continue;
        }
        let chart = segment.chart;
        let (Some(a), Some(b)) = (
            chart_uv(&atlas, chart, segment.start),
            chart_uv(&atlas, chart, segment.end),
        ) else {
            return decline(face_id, "a trim segment fell outside the chart it was assigned");
        };
        chains[chart].push(ChartChain {
            points: vec![(a, start), (b, end)],
        });
    }

    let charts = FaceCharts {
        face_id,
        atlas: &atlas,
        edge_points: &edge_points,
        chains: &chains,
        chord_tolerance,
        material_cap,
        blocking: &blocking,
        region: &region,
        outward,
        same_sense: face.same_sense,
        boundary_count: boundary.len(),
        segment_count: segments.len(),
        certified: layout.map(|(certificate, _, grid)| (certificate, grid)),
    };
    let exterior_mode = crate::mode_switch!("BREP_SPHERE_ATLAS_EXTERIOR_CHARTS", true);
    let exterior = if exterior_mode == crate::env_read::Mode::Off && certificate.is_none() {
        [false; CHART_COUNT]
    } else {
        std::array::from_fn(|chart| {
            chains[chart].is_empty()
                && ChartSide::ALL.iter().all(|side| edge_pinned[side.edge(chart).0].is_empty())
                && exterior_chart(&atlas, &region, chart)
        })
    };
    let build = |vertices: &mut AtlasVertices, mesh: &mut Mesh, grid| {
        build_face_charts(&charts, vertices, exterior, exterior_mode, grid, mesh)
    };
    let Some((certificate, _)) = charts.certified else {
        return build(&mut vertices, mesh, InteriorGrid::EqualAngle);
    };
    let metric_mode = metric_interior_mode();
    if metric_mode == crate::env_read::Mode::Off {
        return build(&mut vertices, mesh, InteriorGrid::EqualAngle);
    }

    // Both layouts consume the same trim and cube-edge station table. Only
    // their free interior vertices are discarded between attempts.
    let start = MeshEnd::at(mesh);
    let prior_vertices = vertices.positions.len();
    if metric_mode == crate::env_read::Mode::Check {
        let mut trial = Mesh::default();
        let proposed = build(&mut vertices, &mut trial, InteriorGrid::Metric);
        vertices.positions.truncate(prior_vertices);
        let reference = build(&mut vertices, mesh, InteriorGrid::EqualAngle);
        let (reference_count, reference_over, reference_max, reference_mean) =
            certificate.mesh_stats(mesh, start.indices, chord_tolerance);
        let (trial_count, trial_over, trial_max, trial_mean) =
            certificate.mesh_stats(&trial, 0, chord_tolerance);
        eprintln!(
            "SPHERE_ATLAS_METRIC_INTERIOR id={} chord={chord_tolerance:.9e} reference={reference:?} reference_triangles={reference_count} reference_over={reference_over} reference_max={reference_max:.9e} reference_mean={reference_mean:.9e} trial={proposed:?} trial_triangles={trial_count} trial_over={trial_over} trial_max={trial_max:.9e} trial_mean={trial_mean:.9e}",
            face.id,
        );
        return reference;
    }
    if build(&mut vertices, mesh, InteriorGrid::Metric) == Ok(true) {
        return Ok(true);
    }
    start.restore(mesh);
    vertices.positions.truncate(prior_vertices);
    build(&mut vertices, mesh, InteriorGrid::EqualAngle)
}

fn build_face_charts(
    charts: &FaceCharts<'_>,
    vertices: &mut AtlasVertices,
    exterior: [bool; CHART_COUNT],
    exterior_mode: crate::env_read::Mode,
    grid: InteriorGrid,
    mesh: &mut Mesh,
) -> Result<bool, String> {
    let face_id = charts.face_id;
    let full = [false; CHART_COUNT];
    let start = MeshEnd::at(mesh);
    let mut ends = [start; CHART_COUNT + 1];
    if !exterior.contains(&true) {
        return charts.mesh(vertices, full, grid, mesh, &mut ends)
            .map(|built| built && !mesh.indices.is_empty());
    }

    // Charts only append to the shared table. Both draws start with the same
    // trim vertices and cube-edge lists.
    let prior_vertices = vertices.positions.len();
    if exterior_mode == crate::env_read::Mode::Check {
        let mut trial = Mesh::default();
        let mut trial_ends = [MeshEnd::default(); CHART_COUNT + 1];
        let proposed = charts.mesh(vertices, exterior, grid, &mut trial, &mut trial_ends);
        vertices.positions.truncate(prior_vertices);
        let reference = charts.mesh(vertices, full, grid, mesh, &mut ends);
        check_exterior_chart_output(
            face_id, exterior, mesh, &ends, &reference, &trial, &trial_ends, &proposed,
        );
        return reference.map(|built| built && !mesh.indices.is_empty());
    }

    let result = charts.mesh(vertices, exterior, grid, mesh, &mut ends);
    if result == Ok(true)
        && exterior.iter().enumerate().all(|(chart, &skip)| {
            !skip || ends[chart] == ends[chart + 1]
        })
    {
        return Ok(!mesh.indices.is_empty());
    }
    // A ring that fails to triangulate, or that the material flood wants to
    // emit, leaves the entire face to the ordinary chart build.
    start.restore(mesh);
    vertices.positions.truncate(prior_vertices);
    charts.mesh(vertices, full, grid, mesh, &mut ends)
        .map(|built| built && !mesh.indices.is_empty())
}

/// Prove every trim arc misses the closed cube chart. The short arc is the
/// normalized positive span of its endpoints, so one separating side plane
/// suffices for both ends. Material is constant inside a chart with no trim.
fn exterior_chart(atlas: &SphereAtlas, region: &SphericalRegion, index: usize) -> bool {
    if region.is_whole_sphere() {
        return false;
    }
    let chart = atlas.chart(index);
    let planes = [
        chart.normal.add(chart.tangent_s),
        chart.normal.sub(chart.tangent_s),
        chart.normal.add(chart.tangent_t),
        chart.normal.sub(chart.tangent_t),
    ];
    let margin = 2.0 * ON_EDGE_TOLERANCE;
    if !region.arcs.iter().all(|arc| {
        arc.start.dot(arc.end) > -1.0 + margin
            && arc.normal.dot(arc.normal) > 0.0
            && planes.iter().any(|plane| {
                plane.dot(arc.start) < -margin && plane.dot(arc.end) < -margin
            })
    }) {
        return false;
    }
    [(0.0, 0.0), (-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)]
        .into_iter()
        .all(|(s, t)| atlas.point(index, s, t).is_ok_and(|point| {
            region.clear_of_boundary(atlas.centre, point, ON_EDGE_TOLERANCE)
                && !region.contains(atlas.centre, point)
        }))
}

#[derive(Clone, Copy, Default, Eq, PartialEq)]
struct MeshEnd {
    positions: usize,
    normals: usize,
    indices: usize,
    face_ids: usize,
}

impl MeshEnd {
    fn at(mesh: &Mesh) -> Self {
        Self {
            positions: mesh.positions.len(),
            normals: mesh.normals.len(),
            indices: mesh.indices.len(),
            face_ids: mesh.face_ids.len(),
        }
    }

    fn restore(self, mesh: &mut Mesh) {
        mesh.positions.truncate(self.positions);
        mesh.normals.truncate(self.normals);
        mesh.indices.truncate(self.indices);
        mesh.face_ids.truncate(self.face_ids);
    }
}

type ChartEnds = [MeshEnd; CHART_COUNT + 1];

fn check_exterior_chart_output(
    face_id: u32,
    exterior: [bool; CHART_COUNT],
    reference: &Mesh,
    reference_ends: &ChartEnds,
    reference_result: &Result<bool, String>,
    trial: &Mesh,
    trial_ends: &ChartEnds,
    trial_result: &Result<bool, String>,
) {
    let pruned = exterior.into_iter().filter(|&skip| skip).count();
    if reference_result != trial_result {
        eprintln!(
            "[sphere-exterior] DIFFERENCE face {face_id} exterior={exterior:?}:              full={reference_result:?} reduced={trial_result:?}",
        );
        return;
    }
    if reference_result != &Ok(true) {
        eprintln!("[sphere-exterior] face {face_id} same outcome {reference_result:?} pruned={pruned}");
        return;
    }
    let same_bits = |a: &[f64], b: &[f64]| {
        a.iter().map(|v| v.to_bits()).eq(b.iter().map(|v| v.to_bits()))
    };
    let base = (reference_ends[0].positions / 3) as u32;
    let mut differences = 0;
    for chart in 0..CHART_COUNT {
        let (a, b) = (reference_ends[chart], reference_ends[chart + 1]);
        let (c, d) = (trial_ends[chart], trial_ends[chart + 1]);
        if !same_bits(&reference.positions[a.positions..b.positions], &trial.positions[c.positions..d.positions])
            || !same_bits(&reference.normals[a.normals..b.normals], &trial.normals[c.normals..d.normals])
            || !reference.indices[a.indices..b.indices].iter()
                .map(|&index| index.wrapping_sub(base))
                .eq(trial.indices[c.indices..d.indices].iter().copied())
            || reference.face_ids[a.face_ids..b.face_ids] != trial.face_ids[c.face_ids..d.face_ids]
        {
            differences += 1;
            eprintln!("[sphere-exterior] DIFFERENCE face {face_id} chart {chart}");
        }
    }
    eprintln!("[sphere-exterior] face {face_id} compared={CHART_COUNT} pruned={pruned} differences={differences}");
}

struct FaceCharts<'a> {
    face_id: u32,
    atlas: &'a SphereAtlas,
    edge_points: &'a [Vec<EdgePoint>],
    chains: &'a [Vec<ChartChain>],
    chord_tolerance: f64,
    material_cap: Option<(Vec3, f64, Option<f64>)>,
    blocking: &'a rustc_hash::FxHashSet<(usize, usize)>,
    region: &'a SphericalRegion,
    outward: bool,
    same_sense: bool,
    boundary_count: usize,
    segment_count: usize,
    certified: Option<(sphere_certificate::Certificate, usize)>,
}

impl FaceCharts<'_> {
    fn mesh(
        &self,
        vertices: &mut AtlasVertices,
        ring_only: [bool; CHART_COUNT],
        grid: InteriorGrid,
        mesh: &mut Mesh,
        output: &mut ChartEnds,
    ) -> Result<bool, String> {
        let Self {
            face_id, atlas, edge_points, chains, chord_tolerance, material_cap,
            blocking, region, outward, same_sense, boundary_count, segment_count, certified,
        } = *self;
        let ccw = same_sense == outward;
        // 6. Mesh each chart, then weld: shared global indices mean the charts are
        //    already one mesh, with no seam to stitch and nothing to snap.
        let mut triangles: Vec<[usize; 3]> = Vec::new();
        let mut chart_ends = [0; CHART_COUNT];
        for chart in 0..CHART_COUNT {
            let Some(chart_triangles) = mesh_chart(
                face_id,
                atlas,
                chart,
                edge_points,
                &chains[chart],
                vertices,
                chord_tolerance,
                material_cap,
                ring_only[chart],
                certified,
                grid,
                sphere_lattice::enabled(),
            )?
            else {
                return decline(face_id, &format!("chart {chart} could not be triangulated"));
            };
            triangles.extend(chart_triangles);
            chart_ends[chart] = triangles.len();
        }
        if triangles.is_empty() {
            return decline(face_id, "no triangles");
        }

        // 7. Keep the material triangles.  Flood across mesh edges that are not the
        //    trim, so each connected region is classified once, by the same
        //    solid-angle test the trim query uses.
        let keep = material_regions(&triangles, blocking, vertices, atlas, region);
        if let Some((certificate, _)) = certified {
            for (triangle, keep) in triangles.iter().zip(&keep) {
                if *keep {
                    let bound = certificate.triangle(triangle.map(|i| vertices.positions[i]));
                    if bound > chord_tolerance {
                        return decline(face_id, &format!("material triangle bound {bound:.9e} exceeds chord {chord_tolerance:.9e}"));
                    }
                }
            }
        }

        if brep_geometry::env_read::var("BREP_DEBUG_SPHERE_CHARTS").is_ok() {
            let kept = keep.iter().filter(|value| **value).count();
            eprintln!(
                "[sphere-atlas] face {face_id}: boundary={} segments={} whole={} triangles={} kept={} outward={outward} same_sense={}",
                boundary_count,
                segment_count,
                region.is_whole_sphere(),
                triangles.len(),
                kept,
                same_sense,
            );
        }
        // 8. Emit.  A chart is oriented so `∂p/∂s x ∂p/∂t` points out of the sphere,
        //    so a chart-counter-clockwise triangle faces outward; the face wants that
        //    winding exactly when its own sense and its parameterization agree.
        let base_index = (mesh.positions.len() / 3) as u32;
        let mut emitted: HashMap<usize, u32> = HashMap::new();
        let mut used: Vec<u32> = Vec::new();
        let mut first = 0;
        for (chart, end) in chart_ends.into_iter().enumerate() {
            for (triangle, keep) in triangles[first..end].iter().zip(&keep[first..end]) {
                if !keep {
                    continue;
                }
                let mut corners = [0u32; 3];
                for (slot, &vertex) in triangle.iter().enumerate() {
                    corners[slot] = match emitted.get(&vertex) {
                        Some(&existing) => existing,
                        None => {
                            let position = vertices.positions[vertex];
                            let mut normal = position.sub(atlas.centre).normalized()?;
                            if !ccw {
                                normal = normal.scale(-1.0);
                            }
                            mesh.positions.extend([position.x, position.y, position.z]);
                            mesh.normals.extend([normal.x, normal.y, normal.z]);
                            let new = base_index + used.len() as u32;
                            used.push(new);
                            emitted.insert(vertex, new);
                            new
                        }
                    };
                }
                if corners[0] == corners[1] || corners[1] == corners[2] || corners[2] == corners[0] {
                    continue;
                }
                if ccw {
                    mesh.indices.extend(corners);
                } else {
                    mesh.indices.extend([corners[0], corners[2], corners[1]]);
                }
                mesh.face_ids.push(face_id);
            }
            first = end;
            output[chart + 1] = MeshEnd::at(mesh);
        }
        Ok(true)
    }

}

/// The cap (unit axis, cosine of its half-angle, and when its trim lies within one grid
/// step of the axis the cosine of 1.25 times the trim's reach) that holds all of this face's
/// material, when the trim is small: every boundary point lies within 60 degrees of
/// the axis (the mean of their directions) and the antipode of the axis is not
/// material. Outside a cap smaller than a hemisphere the sphere is one connected
/// piece, so a trim inside the cap leaves everything outside it on the antipode's
/// side; if the antipode is not material, nothing outside the cap is. The cap is
/// widened by two interior grid steps.
///
/// brep-bench tangent/thin-lens: each cap of the lens is 0.0045 across on a ball of
/// radius 5, and refining the whole ball at the runner's chord built 2 991 298
/// triangles to keep 3 542 (80 s a tessellation). Refinement only adds interior
/// points, and a constrained triangulation does not see past the trim, so the
/// triangles inside the trim are the ones it built before.
fn small_material_cap(
    atlas: &SphereAtlas,
    boundary: &[(Vec3, Vec3)],
    region: &SphericalRegion,
    chord_tolerance: f64,
    certified: bool,
) -> Option<(Vec3, f64, Option<f64>)> {
    if boundary.is_empty() || region.is_whole_sphere() {
        return None;
    }
    let directions: Vec<Vec3> = boundary
        .iter()
        .filter_map(|(start, _)| start.sub(atlas.centre).normalized().ok())
        .collect();
    let axis = directions
        .iter()
        .fold(Vec3::new(0.0, 0.0, 0.0), |sum, direction| sum.add(*direction))
        .normalized()
        .ok()?;
    let lowest = directions
        .iter()
        .map(|direction| direction.dot(axis))
        .fold(1.0f64, f64::min);
    if !(lowest > if certified { 0.0 } else { 0.5 }) {
        return None;
    }
    if region.contains(atlas.centre, atlas.centre.sub(axis.scale(atlas.radius))) {
        return None;
    }
    let step = std::f64::consts::FRAC_PI_2
        / crate::sphere_chart::chart_grid_divisions(atlas.radius, chord_tolerance) as f64;
    let reach = lowest.clamp(-1.0, 1.0).acos();
    let angle = (reach + 2.0 * step).min(std::f64::consts::FRAC_PI_2);
    Some((axis, angle.cos(), (reach < step).then(|| (1.25 * reach).cos())))
}

fn ordered(a: usize, b: usize) -> (usize, usize) {
    if a <= b {
        (a, b)
    } else {
        (b, a)
    }
}

/// The canonical 3D point of a cube corner.  Summed in a FIXED axis order so
/// every chart and every cube edge that reaches this corner computes the same
/// bits — the corner belongs to none of them and must not depend on the route.
fn corner_point(atlas: &SphereAtlas, corner: usize) -> Result<Vec3, String> {
    let sign = |bit: usize| if corner & (1 << bit) != 0 { 1.0 } else { -1.0 };
    let direction = atlas.basis[0]
        .scale(sign(0))
        .add(atlas.basis[1].scale(sign(1)))
        .add(atlas.basis[2].scale(sign(2)))
        .normalized()?;
    Ok(atlas.centre.add(direction.scale(atlas.radius)))
}

/// The sides of `chart`'s square that `point` lies on, with the cube edge each
/// carries and the point's parameter along it.
///
/// Expressed in the chart's own coordinates rather than in the sphere's axis
/// coordinates, so it answers the same question [`chart_uv`]'s clamp does. One
/// entry along a side, two at a corner, none in the interior.
fn chart_sides(atlas: &SphereAtlas, chart: usize, point: Vec3) -> Vec<(ChartSide, usize, f64)> {
    let Some((s, t)) = atlas.coordinates(chart, point) else {
        return Vec::new();
    };
    let mut sides = Vec::new();
    let mut push = |side: ChartSide, free: f64| {
        let (edge, sign) = side.edge(chart);
        sides.push((side, edge, (sign * free).clamp(-1.0, 1.0)));
    };
    if s >= 1.0 - ON_EDGE_TOLERANCE {
        push(ChartSide::SPlus, t);
    } else if s <= -1.0 + ON_EDGE_TOLERANCE {
        push(ChartSide::SMinus, t);
    }
    if t >= 1.0 - ON_EDGE_TOLERANCE {
        push(ChartSide::TPlus, s);
    } else if t <= -1.0 + ON_EDGE_TOLERANCE {
        push(ChartSide::TMinus, s);
    }
    sides
}

/// The cube edge a segment RUNS ALONG, with both endpoints' parameters on it.
///
/// Both ends and the midpoint must share one side of the chart square, so a
/// chord that merely joins two points of the same side across the interior is
/// not mistaken for one that follows it.
fn shared_chart_side(
    atlas: &SphereAtlas,
    chart: usize,
    a: Vec3,
    b: Vec3,
) -> Option<(usize, f64, f64)> {
    let start = chart_sides(atlas, chart, a);
    let end = chart_sides(atlas, chart, b);
    let middle = chart_sides(atlas, chart, a.add(b).scale(0.5));
    start.iter().find_map(|&(side, edge, qa)| {
        let (_, _, qb) = *end.iter().find(|(candidate, _, _)| *candidate == side)?;
        middle
            .iter()
            .any(|(candidate, _, _)| *candidate == side)
            .then_some((edge, qa, qb))
    })
}

/// Block every subdivision step of a cube edge between two of its own points, so
/// a trim that runs along the edge separates the two charts that share it.
fn block_edge_span(
    points: &[EdgePoint],
    start: usize,
    end: usize,
    blocking: &mut rustc_hash::FxHashSet<(usize, usize)>,
) -> bool {
    let position = |vertex: usize| points.iter().position(|point| point.vertex == vertex);
    let (Some(first), Some(last)) = (position(start), position(end)) else {
        return false;
    };
    let (lo, hi) = (first.min(last), first.max(last));
    for index in lo..hi {
        blocking.insert(ordered(points[index].vertex, points[index + 1].vertex));
    }
    first != last
}

/// Chart coordinates, clamped to the closed square.  A trim vertex solved onto a
/// chart boundary can land a rounding step outside it; the 3D position is the
/// shared one either way, so only the parameter is nudged.
fn chart_uv(atlas: &SphereAtlas, chart: usize, point: Vec3) -> Option<[f64; 2]> {
    let (s, t) = atlas.coordinates(chart, point)?;
    Some([s.clamp(-1.0, 1.0), t.clamp(-1.0, 1.0)])
}

pub(super) fn stereographic_stations(divisions: usize, seed: &mut impl FnMut([f64; 2])) {
    use std::f64::consts::{FRAC_PI_2, SQRT_2};

    let sqrt_3 = 3.0_f64.sqrt();
    let chord_angle = 1.08 * SQRT_2 * FRAC_PI_2 / divisions as f64;
    // The circumradius of an equilateral triangle is its edge divided by
    // sqrt(3). Stereographic coordinates halve the scale at the chart centre.
    let edge = 0.94 * sqrt_3 * chord_angle / 4.0;
    let row_height = edge * sqrt_3 * 0.5;
    let reach = SQRT_2 - 1.0;
    let rows = (reach / row_height).ceil() as i32;
    let columns = (reach / edge).ceil() as i32;
    for row in -rows..=rows {
        let y = row as f64 * row_height;
        let offset = row.rem_euclid(2) as f64 * 0.5;
        for column in -columns..=columns {
            let x = (column as f64 + offset) * edge;
            // Convert chart-centred stereographic coordinates to the cube
            // chart used by the constrained Delaunay triangulation.
            let scale = 2.0 / (1.0 - x * x - y * y);
            let s = scale * x;
            let t = scale * y;
            if s.abs() < 1.0 && t.abs() < 1.0 {
                seed([s, t]);
            }
        }
    }
}

/// Triangulate one chart square: its four sides come from the shared cube-edge
/// subdivisions, its interior from a grid, and the trim pieces inside it are
/// constraints.  Returns `None` when the constrained triangulation could not
/// reproduce the input, so the caller can decline the whole face.
fn mesh_chart(
    face_id: u32,
    atlas: &SphereAtlas,
    chart: usize,
    edge_points: &[Vec<EdgePoint>],
    chains: &[ChartChain],
    vertices: &mut AtlasVertices,
    chord_tolerance: f64,
    material_cap: Option<(Vec3, f64, Option<f64>)>,
    ring_only: bool,
    certified: Option<(sphere_certificate::Certificate, usize)>,
    interior_grid: InteriorGrid,
    lattice: bool,
) -> Result<Option<Vec<[usize; 3]>>, String> {
    use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
    let first_vertex = vertices.positions.len();
    // The chart again, triangulated whole.
    let whole = |vertices: &mut AtlasVertices| {
        vertices.positions.truncate(first_vertex);
        mesh_chart(face_id, atlas, chart, edge_points, chains, vertices, chord_tolerance, material_cap, ring_only, certified, interior_grid, false)
    };
    let refuse = |why: &str, points: &[([f64; 2], usize)], ring: usize| -> Option<Vec<[usize; 3]>> {
        if brep_geometry::env_read::var("BREP_DEBUG_SPHERE_CHARTS").is_ok() {
            eprintln!("[sphere-atlas] face {face_id} chart {chart}: {why}");
            for (slot, (uv, vertex)) in points.iter().enumerate() {
                if uv[0].abs() < 1.0 - 1e-9 && uv[1].abs() < 1.0 - 1e-9 {
                    continue;
                }
                eprintln!(
                    "[sphere-atlas]     {} slot {slot} v{vertex} ({:.15}, {:.15})",
                    if slot < ring { "ring " } else { "chain" },
                    uv[0],
                    uv[1]
                );
            }
        }
        None
    };

    // The closed square ring, counter-clockwise in (s, t), walked side by side
    // out of the shared cube-edge lists.
    let mut ring: Vec<([f64; 2], usize)> = Vec::new();
    for (side, ascending) in [
        (ChartSide::TMinus, true),
        (ChartSide::SPlus, true),
        (ChartSide::TPlus, false),
        (ChartSide::SMinus, false),
    ] {
        let (edge, sign) = side.edge(chart);
        let list = &edge_points[edge];
        let mut side_points: Vec<([f64; 2], usize)> = list
            .iter()
            .map(|point| {
                let free = sign * point.q;
                let (s, t) = side.coords(free);
                ([s, t], point.vertex)
            })
            .collect();
        side_points.sort_by(|a, b| {
            let axis = usize::from(matches!(side, ChartSide::SPlus | ChartSide::SMinus));
            a.0[axis].total_cmp(&b.0[axis])
        });
        if !ascending {
            side_points.reverse();
        }
        // The first point of each side is the previous side's last.
        side_points.pop();
        ring.extend(side_points);
    }
    if ring.len() < 4 {
        return Ok(refuse("ring has fewer than four points", &[], 0));
    }

    let mut points: Vec<([f64; 2], usize)> = ring.clone();
    let mut constraints: Vec<(usize, usize)> = Vec::new();
    for index in 0..ring.len() {
        constraints.push((index, (index + 1) % ring.len()));
    }
    let mut seen: HashMap<usize, usize> = ring
        .iter()
        .enumerate()
        .map(|(slot, (_, vertex))| (*vertex, slot))
        .collect();
    for chain in chains {
        let mut previous: Option<usize> = None;
        for (uv, vertex) in &chain.points {
            let slot = *seen.entry(*vertex).or_insert_with(|| {
                points.push((*uv, *vertex));
                points.len() - 1
            });
            if let Some(previous) = previous {
                if previous != slot {
                    constraints.push((previous, slot));
                }
            }
            previous = Some(slot);
        }
    }

    let mut triangulation = ConstrainedDelaunayTriangulation::<AtlasPoint>::new();
    let mut handles = Vec::with_capacity(points.len());
    for (slot, (uv, _)) in points.iter().enumerate() {
        let handle = triangulation
            .insert(AtlasPoint {
                // A chart coordinate within 2^-142 of zero but not zero is
                // one spade refuses as `TooSmall` (the box fillet's exact
                // octants carried one, 2026-10-18); it is zero to the chart's
                // own precision, so it is inserted as zero. Every coordinate
                // spade accepts passes unchanged, so no chart that inserted
                // before moves.
                position: spade::mitigate_underflow(Point2::new(uv[0], uv[1])),
                authored: slot,
            })
            .map_err(|error| format!("sphere atlas: chart insert failed: {error:?}"))?;
        if handle.index() != slot {
            return Ok(refuse(
                &format!(
                    "point {slot} at ({:.15}, {:.15}) coincided with an existing vertex",
                    points[slot].0[0], points[slot].0[1]
                ),
                &points,
                ring.len(),
            ));
        }
        handles.push(handle);
    }
    for &(a, b) in &constraints {
        let added = triangulation.try_add_constraint(handles[a], handles[b]);
        if added.len() > 1 || !triangulation.exists_constraint(handles[a], handles[b]) {
            return Ok(refuse(
                &format!(
                    "constraint slot {a}-{b} ({:.15},{:.15})-({:.15},{:.15}) became {} edges",
                    points[a].0[0], points[a].0[1], points[b].0[0], points[b].0[1],
                    added.len()
                ),
                &points,
                ring.len(),
            ));
        }
    }
    // The lattice cells emitted as they stand, and their rim between slots.
    let mut deep_triangles: Vec<[usize; 3]> = Vec::new();
    let mut rim: rustc_hash::FxHashSet<(usize, usize)> = rustc_hash::FxHashSet::default();
    if !ring_only {
        // Both interior layouts use the chord-derived chart spacing and leave
        // clearance around the shared constraints.
        let divisions = certified.map_or_else(
            || chart_grid_divisions(atlas.radius, chord_tolerance),
            |(_, grid)| grid,
        );
        let grid = chart_grid_parameters(divisions);
        let clearance = CONSTRAINT_CLEARANCE * 2.0 / divisions as f64;
        let segments: Vec<([f64; 2], [f64; 2])> = constraints
            .iter()
            .map(|&(a, b)| (points[a].0, points[b].0))
            .collect();
        // A fine chart asks the same proximity question for many grid stations
        // and refinement centroids. The bucket margin is twice the largest
        // query distance to leave room for floating-point cell boundaries.
        let max_clearance = clearance.max(REFINE_CONSTRAINT_CLEARANCE);
        let grid_tests = (grid.len() * grid.len()).saturating_mul(segments.len());
        let index = (grid_tests >= CONSTRAINT_INDEX_MIN_TESTS)
            .then(|| BoundaryIndex::new(&segments, &[], [1.0; 2], 2.0 * max_clearance));
        let near_constraint = |uv, margin| {
            let near = |a, b| distance_to_segment(uv, a, b) < margin;
            match &index {
                Some(index) => index.near_segment_by(uv, near),
                None => segments.iter().any(|&(a, b)| near(a, b)),
            }
        };
        let mut interior: Vec<[f64; 2]> = Vec::new();
        let outside_cap = |uv: [f64; 2]| {
            certified.is_some() && material_cap.is_some_and(|(axis, cosine, _)| {
                let direction = atlas.direction(chart, uv[0], uv[1]);
                direction.dot(axis) < cosine * direction.length()
            })
        };
        let deep = (lattice && certified.is_some() && matches!(interior_grid, InteriorGrid::Metric))
            .then(|| sphere_lattice::deep(divisions, &segments, |uv| !outside_cap(uv)))
            .flatten();
        let mut seed = |uv: [f64; 2]| {
            if outside_cap(uv) {
                return;
            }
            if !near_constraint(uv, clearance) {
                interior.push(uv);
            }
        };
        if let Some(deep) = &deep {
            deep.others.iter().copied().for_each(&mut seed);
        } else if matches!(interior_grid, InteriorGrid::Metric) {
            stereographic_stations(divisions, &mut seed);
        } else {
            for &s in &grid {
                for &t in &grid {
                    seed([s, t]);
                }
            }
        }

        if certified.is_some() && vertices.positions.len() + interior.len() + deep.as_ref().map_or(0, |deep| deep.nodes.len()) > CERTIFIED_FACE_POINTS {
            return Ok(refuse("certified sphere grid point budget", &[], 0));
        }
        for uv in interior {
            insert_free_point(&mut triangulation, atlas, chart, uv, &mut points, vertices)?;
        }
        if let (Some(deep), Some((certificate, _))) = (&deep, certified) {
            let mut ids = Vec::with_capacity(deep.nodes.len());
            for uv in &deep.nodes {
                ids.push(vertices.push(atlas.point(chart, uv[0], uv[1])?));
            }
            deep_triangles.extend(deep.triangles.iter().map(|corners| corners.map(|node| ids[node as usize])));
            if deep_triangles.iter().any(|corners| certificate.triangle(corners.map(|id| vertices.positions[id])) > chord_tolerance) {
                return whole(vertices);
            }
            if debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!("sphere lattice: face {face_id} chart {chart} cells={} collar points={}", deep.triangles.len(), points.len());
            }
            let mut placed: rustc_hash::FxHashMap<u32, _> = rustc_hash::FxHashMap::default();
            for &edge in &deep.rim {
                let mut ends = Vec::with_capacity(2);
                for node in edge {
                    if let Some(&end) = placed.get(&node) {
                        ends.push(end);
                        continue;
                    }
                    let (uv, slot, before) = (deep.nodes[node as usize], points.len(), triangulation.num_vertices());
                    let handle = triangulation.insert(AtlasPoint { position: spade::mitigate_underflow(Point2::new(uv[0], uv[1])), authored: slot });
                    let (Ok(handle), true) = (handle, triangulation.num_vertices() == before + 1) else {
                        return whole(vertices);
                    };
                    points.push((uv, ids[node as usize]));
                    placed.insert(node, (slot, handle));
                    ends.push((slot, handle));
                }
                let [(a, from), (b, to)] = [ends[0], ends[1]];
                if !triangulation.can_add_constraint(from, to)
                    || triangulation.try_add_constraint(from, to).len() > 1
                    || !triangulation.exists_constraint(from, to)
                {
                    return whole(vertices);
                }
                rim.insert((a, b));
            }
        }

        // Refine until the chord sag of every triangle is under tolerance, or the
        // pass budget runs out.  Only interior points are ever added, so no boundary
        // and no constraint is touched.
        // a cap narrower than a grid step refines only within 1.25 times its trim's reach:
        // the trim's constrained loop encloses its triangles, which no point outside it moves;
        // there refinement runs [`SMALL_CAP_REFINE_PASSES`] passes (or until no triangle is
        // over the chord, or [`SMALL_CAP_REFINE_POINTS`] would be passed) instead of
        // [`MAX_REFINE_PASSES`]
        let narrow = material_cap.and_then(|(_, _, tight)| tight);
        let narrow_cap = narrow.is_some();
        let passes = if certified.is_some() {
            CERTIFIED_REFINE_PASSES
        } else if narrow_cap {
            SMALL_CAP_REFINE_PASSES
        } else {
            MAX_REFINE_PASSES
        };
        let protected: rustc_hash::FxHashSet<_> = if certified.is_some() {
            constraints.iter().chain(&rim).map(|&(a, b)| ordered(a, b)).collect()
        } else {
            rustc_hash::FxHashSet::default()
        };
        let mut refined = 0usize;
        for _ in 0..passes {
            let mut additions: Vec<[f64; 2]> = Vec::new();
            let Some(covered) = sphere_lattice::covered(&triangulation, &rim, |point| point.authored) else {
                return whole(vertices);
            };
            for face in triangulation.inner_faces() {
                if covered.contains(&face.fix().index()) {
                    continue;
                }
                let slots = face.vertices().map(|vertex| vertex.data().authored);
                let uv = slots.map(|slot| points[slot].0);
                let corners: [Vec3; 3] = [
                    vertices.positions[points[slots[0]].1],
                    vertices.positions[points[slots[1]].1],
                    vertices.positions[points[slots[2]].1],
                ];
                let sag = certified.map_or_else(
                    || triangle_sag(atlas, corners),
                    |(certificate, _)| certificate.triangle(corners),
                );
                if sag <= chord_tolerance {
                    continue;
                }
                if let Some((axis, cosine, _)) = material_cap {
                    let cosine = if certified.is_some() { cosine } else { narrow.unwrap_or(cosine) };
                    let direction = corners[0]
                        .add(corners[1])
                        .add(corners[2])
                        .sub(atlas.centre.scale(3.0));
                    if direction.dot(axis) < cosine * direction.length() {
                        continue;
                    }
                }
                let mut centre = [
                    (uv[0][0] + uv[1][0] + uv[2][0]) / 3.0,
                    (uv[0][1] + uv[1][1] + uv[2][1]) / 3.0,
                ];
                if let Some((certificate, _)) = certified {
                    let pairs = [(0, 1), (1, 2), (2, 0)];
                    if let Some((_, a, b)) = pairs.into_iter()
                        .filter(|&(a, b)| !protected.contains(&ordered(slots[a], slots[b])))
                        .map(|(a, b)| (certificate.triangle([corners[a], corners[b], corners[b]]), a, b))
                        .filter(|(sag, _, _)| *sag > chord_tolerance)
                        .max_by(|a, b| a.0.total_cmp(&b.0))
                    {
                        centre = [(uv[a][0] + uv[b][0]) * 0.5, (uv[a][1] + uv[b][1]) * 0.5];
                    }
                }
                let margin = if certified.is_some() { 1e-11 } else { REFINE_CONSTRAINT_CLEARANCE };
                if near_constraint(centre, margin) {
                    continue;
                }
                additions.push(centre);
            }
            if additions.is_empty()
                || (certified.is_none() && narrow_cap && refined + additions.len() > SMALL_CAP_REFINE_POINTS)
            {
                break;
            }
            if certified.is_some() {
                additions.sort_unstable_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
                additions.dedup();
                if vertices.positions.len() + additions.len() > CERTIFIED_FACE_POINTS {
                    return Ok(refuse("certified sphere refinement point budget", &[], 0));
                }
            }
            refined += additions.len();
            let before = points.len();
            for uv in additions {
                if certified.is_some()
                    && matches!(
                        triangulation.locate(Point2::new(uv[0], uv[1])),
                        spade::PositionInTriangulation::OnVertex(_)
                    )
                {
                    continue;
                }
                insert_free_point(&mut triangulation, atlas, chart, uv, &mut points, vertices)?;
            }
            if certified.is_some() && points.len() == before {
                break;
            }
        }
    }

    let Some(covered) = sphere_lattice::covered(&triangulation, &rim, |point| point.authored) else {
        return whole(vertices);
    };
    let mut triangles = deep_triangles;
    for face in triangulation.inner_faces() {
        if covered.contains(&face.fix().index()) {
            continue;
        }
        let slots = face.vertices().map(|vertex| vertex.data().authored);
        let uv = slots.map(|slot| points[slot].0);
        let mut corners = [
            points[slots[0]].1,
            points[slots[1]].1,
            points[slots[2]].1,
        ];
        if corners[0] == corners[1] || corners[1] == corners[2] || corners[2] == corners[0] {
            continue;
        }
        // Counter-clockwise in (s, t), which is outward on the sphere.
        let area = (uv[1][0] - uv[0][0]) * (uv[2][1] - uv[0][1])
            - (uv[2][0] - uv[0][0]) * (uv[1][1] - uv[0][1]);
        if area < 0.0 {
            corners.swap(1, 2);
        }
        triangles.push(corners);
    }
    Ok(Some(triangles))
}


/// Insert an unconstrained interior point, keeping `points` and the
/// triangulation's vertex indexing in lockstep.
///
/// `spade::insert` on a position that already carries a vertex returns the
/// EXISTING handle and overwrites its payload — which would silently repoint an
/// already-placed vertex at the wrong chart coordinate.  Growth of the vertex
/// count is the only reliable signal that a new vertex was actually made, so the
/// insertion is rolled back whenever the count does not move.
fn insert_free_point(
    triangulation: &mut spade::ConstrainedDelaunayTriangulation<AtlasPoint>,
    atlas: &SphereAtlas,
    chart: usize,
    uv: [f64; 2],
    points: &mut Vec<([f64; 2], usize)>,
    vertices: &mut AtlasVertices,
) -> Result<(), String> {
    use spade::{Point2, Triangulation};
    let before = triangulation.num_vertices();
    let slot = points.len();
    let inserted = triangulation.insert(AtlasPoint {
        position: Point2::new(uv[0], uv[1]),
        authored: slot,
    });
    if inserted.is_err() || triangulation.num_vertices() != before + 1 {
        return Ok(());
    }
    points.push((uv, vertices.push(atlas.point(chart, uv[0], uv[1])?)));
    Ok(())
}

#[derive(Clone, Copy)]
struct AtlasPoint {
    position: spade::Point2<f64>,
    authored: usize,
}

impl spade::HasPosition for AtlasPoint {
    type Scalar = f64;
    fn position(&self) -> spade::Point2<f64> {
        self.position
    }
}

/// How far the sphere bulges from the plane of a triangle whose three corners lie
/// on it — the chord sag the tolerance is stated against.
fn triangle_sag(atlas: &SphereAtlas, corners: [Vec3; 3]) -> f64 {
    let normal = corners[1]
        .sub(corners[0])
        .cross(corners[2].sub(corners[0]));
    let Ok(unit) = normal.normalized() else {
        return 0.0;
    };
    let distance = corners[0].sub(atlas.centre).dot(unit).abs();
    (atlas.radius - distance).max(0.0)
}

fn distance_to_segment(point: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let length = dx * dx + dy * dy;
    if length <= 0.0 {
        return ((point[0] - a[0]).powi(2) + (point[1] - a[1]).powi(2)).sqrt();
    }
    let t = (((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / length).clamp(0.0, 1.0);
    ((point[0] - a[0] - t * dx).powi(2) + (point[1] - a[1] - t * dy).powi(2)).sqrt()
}

trait IncidentTriangles: Default {
    fn push_triangle(&mut self, triangle: usize);
    fn triangles(&self) -> &[usize];
}

impl IncidentTriangles for Vec<usize> {
    fn push_triangle(&mut self, triangle: usize) {
        self.push(triangle);
    }

    fn triangles(&self) -> &[usize] {
        self
    }
}

#[derive(Default)]
enum InlineIncidence {
    #[default]
    Empty,
    One(usize),
    Two([usize; 2]),
    // Preserve every incident triangle in insertion order on a multi-use edge.
    Many(Vec<usize>),
}

impl IncidentTriangles for InlineIncidence {
    fn push_triangle(&mut self, triangle: usize) {
        match self {
            Self::Empty => *self = Self::One(triangle),
            Self::One(first) => *self = Self::Two([*first, triangle]),
            Self::Two([first, second]) => *self = Self::Many(vec![*first, *second, triangle]),
            Self::Many(incidence) => incidence.push(triangle),
        }
    }

    fn triangles(&self) -> &[usize] {
        match self {
            Self::Empty => &[],
            Self::One(triangle) => std::slice::from_ref(triangle),
            Self::Two(triangles) => triangles,
            Self::Many(triangles) => triangles,
        }
    }
}

fn flood_material_regions<I: IncidentTriangles>(
    triangles: &[[usize; 3]],
    blocking: &rustc_hash::FxHashSet<(usize, usize)>,
) -> Vec<Vec<usize>> {
    let mut adjacency = rustc_hash::FxHashMap::<(usize, usize), I>::default();
    for (index, triangle) in triangles.iter().enumerate() {
        for (a, b) in [(0, 1), (1, 2), (2, 0)] {
            let pair = ordered(triangle[a], triangle[b]);
            if blocking.contains(&pair) {
                continue;
            }
            adjacency.entry(pair).or_default().push_triangle(index);
        }
    }
    let mut label = vec![usize::MAX; triangles.len()];
    let mut regions: Vec<Vec<usize>> = Vec::new();
    for seed in 0..triangles.len() {
        if label[seed] != usize::MAX {
            continue;
        }
        let id = regions.len();
        let mut members = Vec::new();
        let mut queue = vec![seed];
        label[seed] = id;
        while let Some(current) = queue.pop() {
            members.push(current);
            for (a, b) in [(0, 1), (1, 2), (2, 0)] {
                let pair = ordered(triangles[current][a], triangles[current][b]);
                let Some(neighbours) = adjacency.get(&pair) else {
                    continue;
                };
                for &neighbour in neighbours.triangles() {
                    if label[neighbour] == usize::MAX {
                        label[neighbour] = id;
                        queue.push(neighbour);
                    }
                }
            }
        }
        regions.push(members);
    }
    regions
}

/// Which triangles are material.
///
/// Flooding first and classifying second means the solid-angle test runs a few
/// times per REGION rather than once per triangle, and — more importantly — that
/// the answer is constant across a region by construction, so a triangle whose
/// centroid happens to sit close to a trim curve cannot come out different from
/// its neighbours.  A region whose probes disagree is classified triangle by
/// triangle instead of trusting a vote.
fn material_regions(
    triangles: &[[usize; 3]],
    blocking: &rustc_hash::FxHashSet<(usize, usize)>,
    vertices: &AtlasVertices,
    atlas: &SphereAtlas,
    region: &SphericalRegion,
) -> Vec<bool> {
    use crate::env_read::Mode;

    if region.is_whole_sphere() {
        return vec![true; triangles.len()];
    }
    let mode = crate::mode_switch!("BREP_SPHERE_ATLAS_INLINE_INCIDENCE", true);
    let regions = match mode {
        Mode::Off => flood_material_regions::<Vec<usize>>(triangles, blocking),
        Mode::On => flood_material_regions::<InlineIncidence>(triangles, blocking),
        Mode::Check => {
            let reference = flood_material_regions::<Vec<usize>>(triangles, blocking);
            let candidate = flood_material_regions::<InlineIncidence>(triangles, blocking);
            let same = reference == candidate;
            eprintln!(
                "SPHERE_ATLAS_INLINE_INCIDENCE triangles={} regions={} ordered_flood_equal={same}",
                triangles.len(),
                reference.len(),
            );
            reference
        }
    };
    let centroid = |triangle: &[usize; 3]| -> Vec3 {
        vertices.positions[triangle[0]]
            .add(vertices.positions[triangle[1]])
            .add(vertices.positions[triangle[2]])
            .scale(1.0 / 3.0)
    };
    if brep_geometry::env_read::var("BREP_DEBUG_SPHERE_CHARTS").is_ok() {
        let mut present: rustc_hash::FxHashSet<(usize, usize)> = rustc_hash::FxHashSet::default();
        for triangle in triangles {
            for (a, b) in [(0, 1), (1, 2), (2, 0)] {
                present.insert(ordered(triangle[a], triangle[b]));
            }
        }
        let gaps: Vec<&(usize, usize)> =
            blocking.iter().filter(|pair| !present.contains(pair)).collect();
        eprintln!(
            "[sphere-atlas]   regions={} sizes={:?} blocking={} gaps={}",
            regions.len(),
            regions.iter().map(Vec::len).take(8).collect::<Vec<_>>(),
            blocking.len(),
            gaps.len()
        );
        for pair in gaps.iter().take(6) {
            eprintln!(
                "[sphere-atlas]   gap {:?} -> {:?}",
                vertices.positions[pair.0], vertices.positions[pair.1]
            );
        }
    }
    let debug = brep_geometry::env_read::var("BREP_DEBUG_SPHERE_CHARTS").is_ok();
    let mut keep = vec![false; triangles.len()];
    for members in &regions {
        // Probe the members whose classification is least marginal first, and
        // require them to agree before letting them speak for the region.
        // Spread the probes across the region rather than taking a prefix of the
        // flood order, which is a contiguous patch. Do NOT rank them by
        // separation: a probe whose crossing count is wrong because its path
        // grazed a vertex has the LOWEST separation, so ranking by it selects
        // exactly the probes that cannot be trusted.
        let stride = (members.len() / 8).max(1);
        let probes: Vec<(usize, bool)> = members
            .iter()
            .step_by(stride)
            .take(16)
            .map(|&index| {
                let point = centroid(&triangles[index]);
                (
                    region.separation(atlas.centre, point),
                    region.contains(atlas.centre, point),
                )
            })
            .collect();
        let sample: Vec<bool> = probes.iter().map(|(_, inside)| *inside).collect();
        if debug {
            eprintln!(
                "[sphere-atlas]   region size={} best separation={:?} probes={:?}",
                members.len(),
                probes.first().map(|(separation, _)| *separation),
                sample
            );
        }
        let unanimous = sample.first().map(|first| sample.iter().all(|value| value == first));
        match unanimous {
            Some(true) => {
                let inside = sample[0];
                for &index in members {
                    keep[index] = inside;
                }
            }
            _ => {
                for &index in members {
                    keep[index] = region.contains(atlas.centre, centroid(&triangles[index]));
                }
            }
        }
    }
    keep
}


