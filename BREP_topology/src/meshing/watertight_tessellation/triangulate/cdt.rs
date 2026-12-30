use super::*;
pub use super::bridge::point_in_polygon;
use super::box_index::BoxIndex;
use rustc_hash::{FxHashMap, FxHashSet};

/// Parameter-space box of a ring, `[u_min, u_max, v_min, v_max]`.
fn ring_box(ring: &[FaceVertex]) -> [f64; 4] {
    ring.iter().fold(
        [f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY],
        |[u0, u1, v0, v1], vertex| {
            [
                u0.min(vertex.uv[0]),
                u1.max(vertex.uv[0]),
                v0.min(vertex.uv[1]),
                v1.max(vertex.uv[1]),
            ]
        },
    )
}

/// True when the two boxes are separated by more than `margin` on some axis.
fn boxes_apart(a: [f64; 4], b: [f64; 4], margin: f64) -> bool {
    a[1] + margin < b[0] || b[1] + margin < a[0] || a[3] + margin < b[2] || b[3] + margin < a[2]
}

/// Which hole rings a point can lie in: the rings whose box, grown by a
/// rounding margin, holds it. `point_in_polygon` is exactly false outside
/// the grown box — above or below the ring no edge straddles the ray's
/// height; right of it every straddling edge's crossing lies left of the
/// point (the crossing is an interpolation between the edge's ends, which
/// rounds past their larger abscissa by ulps, inside the margin); left of it
/// every straddling edge counts, and a closed ring straddles a height an
/// even number of times — so skipping those rings answers the same boolean.
/// The plate's planar faces asked all 37 rings about each of 1 226
/// centroids.
pub struct HoleBoxes {
    boxes: Vec<[f64; 4]>,
    margin: f64,
    index: BoxIndex,
}

impl HoleBoxes {
    pub fn new(holes: &[Vec<FaceVertex>]) -> Self {
        let boxes: Vec<[f64; 4]> = holes.iter().map(|hole| ring_box(hole)).collect();
        let magnitude = boxes
            .iter()
            .flat_map(|b| b.iter().map(|value| value.abs()))
            .fold(0.0f64, f64::max);
        let margin = 64.0 * f64::EPSILON * magnitude.max(1e-300);
        let expanded = boxes.iter().map(|b| [b[0] - margin, b[1] + margin, b[2] - margin, b[3] + margin]).collect::<Vec<_>>();
        Self { boxes, margin, index: BoxIndex::new(&expanded) }
    }

    /// `holes.iter().any(|hole| point_in_polygon(hole, p))`, asking only the
    /// rings whose grown box holds `p`.
    pub fn any_contains(&self, holes: &[Vec<FaceVertex>], p: [f64; 2]) -> bool {
        self.any_contains_except(holes, p, None)
    }

    fn any_contains_except(&self, holes: &[Vec<FaceVertex>], p: [f64; 2], except: Option<usize>) -> bool {
        // Store the original grown-box bounds, rather than growing the query:
        // p >= min-margin and p+margin >= min can round differently at a rim.
        self.index.visit([p[0], p[0], p[1], p[1]], 0.0, |i| {
            let b = self.boxes[i];
            except != Some(i)
                && p[0] >= b[0] - self.margin
                && p[0] <= b[1] + self.margin
                && p[1] >= b[2] - self.margin
                && p[1] <= b[3] + self.margin
                && point_in_polygon(&holes[i], p)
        })
    }
}

pub fn certified_planar_trim(
    v: &[FaceVertex],
    ts: &[[usize; 3]],
    outer: &[FaceVertex],
    holes: &[Vec<FaceVertex>],
) -> bool {
    tess_profile(|p| p.certify_calls += 1);
    if ts.is_empty() {
        return false;
    }
    let expected =
        signed_area(outer).abs() - holes.iter().map(|h| signed_area(h).abs()).sum::<f64>();
    if !expected.is_finite() || expected <= 0.0 {
        return false;
    }
    let (lo, hi) = outer.iter().chain(holes.iter().flatten()).fold(
        ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]),
        |(mut lo, mut hi), p| {
            for k in 0..2 {
                lo[k] = lo[k].min(p.uv[k]);
                hi[k] = hi[k].max(p.uv[k]);
            }
            (lo, hi)
        },
    );
    let scale = ((hi[0] - lo[0]) * (hi[1] - lo[1])).abs().max(expected);
    type K = (u64, u64);
    let key = |p: &FaceVertex| (p.uv[0].to_bits(), p.uv[1].to_bits());
    let ek = |a: K, b: K| if a <= b { (a, b) } else { (b, a) };
    let hole_boxes = HoleBoxes::new(holes);
    let mut boundary = FxHashSet::default();
    let mut directed_boundary = FxHashSet::default();
    for ring in std::iter::once(outer).chain(holes.iter().map(Vec::as_slice)) {
        for i in 0..ring.len() {
            let edge = (key(&ring[i]), key(&ring[(i + 1) % ring.len()]));
            if !boundary.insert(ek(edge.0, edge.1)) || !directed_boundary.insert(edge) {
                return false;
            }
        }
    }
    let mut area = 0.0;
    let mut edges = FxHashMap::default();
    let mut directed_edges = FxHashMap::default();
    let mut unique = FxHashSet::default();
    for &[a, b, c] in ts {
        if a >= v.len() || b >= v.len() || c >= v.len() {
            return false;
        }
        let uv = [v[a].uv, v[b].uv, v[c].uv];
        let signed = triangle_area(uv[0], uv[1], uv[2]);
        if !signed.is_finite() || signed <= 0.0 {
            return false;
        }
        let ar = signed;
        area += ar;
        if ar > 64.0 * f64::EPSILON * scale {
            let p = [
                (uv[0][0] + uv[1][0] + uv[2][0]) / 3.0,
                (uv[0][1] + uv[1][1] + uv[2][1]) / 3.0,
            ];
            tess_profile(|p| p.certify_centroid_tests += 1);
            if !point_in_polygon(outer, p) || hole_boxes.any_contains(holes, p) {
                return false;
            }
        }
        let mut t = [key(&v[a]), key(&v[b]), key(&v[c])];
        if t[0] == t[1] || t[1] == t[2] || t[2] == t[0] {
            return false;
        }
        t.sort_unstable();
        if !unique.insert(t) {
            return false;
        }
        for (x, y) in [(a, b), (b, c), (c, a)] {
            *edges.entry(ek(key(&v[x]), key(&v[y]))).or_insert(0usize) += 1;
            *directed_edges
                .entry((key(&v[x]), key(&v[y])))
                .or_insert(0usize) += 1;
        }
    }
    let roundoff = 64.0 * f64::EPSILON * scale * (ts.len() + boundary.len()) as f64;
    (area - expected).abs() <= roundoff
        && (area - expected).abs() <= expected * 1e-10
        && boundary.iter().all(|e| edges.get(e).copied() == Some(1))
        && edges
            .iter()
            .all(|(e, &n)| n == if boundary.contains(e) { 1 } else { 2 })
        && directed_boundary.iter().all(|&(a, b)| {
            directed_edges.get(&(a, b)).copied() == Some(1)
                && directed_edges.get(&(b, a)).copied().unwrap_or(0) == 0
        })
        && directed_edges.iter().all(|(&(a, b), &n)| {
            n == 1
                && (directed_boundary.contains(&(a, b))
                    || directed_edges.get(&(b, a)).copied() == Some(1))
        })
}

pub fn valid_planar_pslg(outer: &[FaceVertex], holes: &[Vec<FaceVertex>]) -> bool {
    let _timer = stage_timer(Stage::Pslg);
    let rings = std::iter::once(outer)
        .chain(holes.iter().map(Vec::as_slice))
        .collect::<Vec<_>>();
    if signed_area(outer) <= 0.0 || holes.iter().any(|hole| signed_area(hole) >= 0.0) {
        return false;
    }
    let (lo, hi) = rings.iter().flat_map(|ring| ring.iter()).fold(
        ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]),
        |(mut lo, mut hi), vertex| {
            for axis in 0..2 {
                lo[axis] = lo[axis].min(vertex.uv[axis]);
                hi[axis] = hi[axis].max(vertex.uv[axis]);
            }
            (lo, hi)
        },
    );
    let span = (hi[0] - lo[0]).abs().max((hi[1] - lo[1]).abs()).max(1e-12);
    let epsilon = 256.0 * f64::EPSILON * span * span;
    let on_segment = |point: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        triangle_area(a, b, point).abs() <= epsilon
            && point[0] >= a[0].min(b[0]) - epsilon
            && point[0] <= a[0].max(b[0]) + epsilon
            && point[1] >= a[1].min(b[1]) - epsilon
            && point[1] <= a[1].max(b[1]) + epsilon
    };
    // A pair of segments whose boxes sit more than `epsilon` apart on an axis
    // can neither touch nor cross: `on_segment` wants the point inside the
    // other segment's box grown by `epsilon`, and a proper crossing (both
    // pairs of ends strictly on opposite sides of the other's line) meets at
    // a point of both boxes. Rings whose boxes sit that far apart hold no
    // such pair at all. Every pair the scan still tests gets the same test,
    // so the boolean is the one the all-pairs scan returned (683 140 pairs on
    // the plate's 37-ring face).
    let margin = epsilon + 4.0 * f64::EPSILON * span;
    let ring_boxes: Vec<[f64; 4]> = rings.iter().map(|ring| ring_box(ring)).collect();
    let segment_box = |a: [f64; 2], b: [f64; 2]| -> [f64; 4] {
        [a[0].min(b[0]), a[0].max(b[0]), a[1].min(b[1]), a[1].max(b[1])]
    };
    let ring_index = BoxIndex::new(&ring_boxes);
    for (ring_a, a) in rings.iter().enumerate() {
        // The same box predicate used to run once per edge and other ring.
        // Query it once per ring; keep authored order for rejection diagnostics.
        let mut nearby = Vec::new();
        ring_index.visit(ring_boxes[ring_a], margin, |ring_b| {
            if ring_b >= ring_a { nearby.push(ring_b); }
            false
        });
        nearby.sort_unstable();
        for edge_a in 0..a.len() {
            let (a0, a1) = (a[edge_a].uv, a[(edge_a + 1) % a.len()].uv);
            if a0 == a1 {
                return false;
            }
            let box_a = segment_box(a0, a1);
            for &ring_b in &nearby {
                let b = rings[ring_b];
                if ring_a != ring_b && boxes_apart(ring_boxes[ring_a], ring_boxes[ring_b], margin) {
                    continue;
                }
                for edge_b in 0..b.len() {
                    if ring_a == ring_b
                        && (edge_a == edge_b
                            || (edge_a + 1) % a.len() == edge_b
                            || (edge_b + 1) % b.len() == edge_a)
                    {
                        continue;
                    }
                    let (b0, b1) = (b[edge_b].uv, b[(edge_b + 1) % b.len()].uv);
                    if boxes_apart(box_a, segment_box(b0, b1), margin) {
                        continue;
                    }
                    tess_profile(|p| p.pslg_segment_tests += 1);
                    let cross = segments_properly_cross(a0, a1, b0, b1, epsilon);
                    let touch = on_segment(a0, b0, b1)
                        || on_segment(a1, b0, b1)
                        || on_segment(b0, a0, a1)
                        || on_segment(b1, a0, a1);
                    if cross || touch {
                        if brep_geometry::env_read::var("BREP_DEBUG_PSLG").is_ok() {
                            eprintln!(
                                "[pslg] reject {} ringA={ring_a}(e{edge_a}) ringB={ring_b}(e{edge_b}) a=[{:.6},{:.6}]->[{:.6},{:.6}] b=[{:.6},{:.6}]->[{:.6},{:.6}]",
                                if cross { "CROSS" } else { "TOUCH" },
                                a0[0], a0[1], a1[0], a1[1], b0[0], b0[1], b1[0], b1[1]
                            );
                        }
                        return false;
                    }
                }
            }
        }
    }
    for hole in holes {
        if !point_in_polygon(outer, hole[0].uv) {
            return false;
        }
    }
    if holes.iter().flatten().flat_map(|v| v.uv).all(|x| x.is_finite() && x.abs() <= f64::MAX / 4.0) {
        let hole_boxes = HoleBoxes::new(holes);
        for (i, hole) in holes.iter().enumerate() {
            if hole_boxes.any_contains_except(holes, hole[0].uv, Some(i)) {
                return false;
            }
        }
    } else {
        // An invalid ring can have an odd ray count even outside its box
        // (e.g. a NaN edge removes only one crossing). Preserve the original
        // all-pairs answer there; extreme differences must not overflow the
        // interpolation used by the grown-box containment proof either.
        for a in 0..holes.len() {
            for b in a + 1..holes.len() {
                if point_in_polygon(&holes[a], holes[b][0].uv)
                    || point_in_polygon(&holes[b], holes[a][0].uv)
                {
                    return false;
                }
            }
        }
    }
    true
}

pub struct DirectPlanar {
    pub vertices: Vec<FaceVertex>,
    pub triangles: Vec<[usize; 3]>,
}
#[derive(Clone, Copy)]
struct IndexedPoint {
    position: spade::Point2<f64>,
    authored: usize,
}
impl spade::HasPosition for IndexedPoint {
    type Scalar = f64;
    fn position(&self) -> spade::Point2<f64> {
        self.position
    }
}

pub fn direct_planar_cdt(
    mut outer: Vec<FaceVertex>,
    mut holes: Vec<Vec<FaceVertex>>,
) -> Option<DirectPlanar> {
    use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
    if outer.len() < 3 || holes.is_empty() || holes.iter().any(|h| h.len() < 3) {
        return None;
    }
    let canon = |r: &mut Vec<FaceVertex>| {
        let s = (0..r.len()).min_by(|&a, &b| {
            r[a].uv[0]
                .total_cmp(&r[b].uv[0])
                .then_with(|| r[a].uv[1].total_cmp(&r[b].uv[1]))
        })?;
        r.rotate_left(s);
        Some(())
    };
    canon(&mut outer)?;
    for h in &mut holes {
        canon(h)?;
    }
    holes.sort_by(|a, b| {
        a[0].uv[0]
            .total_cmp(&b[0].uv[0])
            .then_with(|| a[0].uv[1].total_cmp(&b[0].uv[1]))
            .then_with(|| a.len().cmp(&b.len()))
    });
    if !valid_planar_pslg(&outer, &holes) {
        return None;
    }
    let mut vertices = outer.clone();
    let mut ranges = vec![0..outer.len()];
    for h in &holes {
        let s = vertices.len();
        vertices.extend_from_slice(h);
        ranges.push(s..vertices.len());
    }
    let mut seen = rustc_hash::FxHashSet::default();
    if vertices
        .iter()
        .any(|p| !seen.insert((p.uv[0].to_bits(), p.uv[1].to_bits())))
    {
        return None;
    }
    let first = 0;
    let second = (1..vertices.len()).max_by(|&a, &b| {
        let d = |i: usize| {
            let x = vertices[i].uv[0] - vertices[0].uv[0];
            let y = vertices[i].uv[1] - vertices[0].uv[1];
            x * x + y * y
        };
        d(a).total_cmp(&d(b))
    })?;
    let third = (0..vertices.len())
        .filter(|&i| i != first && i != second)
        .max_by(|&a, &b| {
            triangle_area(vertices[first].uv, vertices[second].uv, vertices[a].uv)
                .abs()
                .total_cmp(
                    &triangle_area(vertices[first].uv, vertices[second].uv, vertices[b].uv).abs(),
                )
        })?;
    let p = vertices[first].uv;
    let q = vertices[second].uv;
    let r = vertices[third].uv;
    let (a, b, c, d) = (q[0] - p[0], q[1] - p[1], r[0] - p[0], r[1] - p[1]);
    let det = a * d - b * c;
    if det == 0.0 {
        return None;
    }
    let o = vertices[first].position;
    let d1 = vertices[second].position.sub(o);
    let d2 = vertices[third].position.sub(o);
    let su = d1.scale(d).sub(d2.scale(b)).scale(1.0 / det);
    let sv = d2.scale(a).sub(d1.scale(c)).scale(1.0 / det);
    let ps = vertices
        .iter()
        .map(|x| x.position.sub(o).length())
        .fold(1e-6f64, f64::max);
    // The caller only sets `planar_trim` (and thus reaches here) for a face whose
    // analytic surface IS a Plane, so the uv->3d map is affine by construction;
    // the only deviation from the 3-point affine fit is ordinary boundary-sample
    // fit noise (edge points land a surface-fit tolerance off the nominal plane).
    // The historic 1e-9 relative gate demanded picometer planarity and so kept a
    // KNOWN-BROKEN ear-clip trim for any planar face with normal micron-scale fit
    // noise (this path runs only after the legacy trim already FAILED
    // certification). A standard 1e-6 relative planarity tolerance still rejects a
    // genuinely non-planar boundary, and the CDT output is re-certified by
    // `certified_planar_trim` below regardless, so relaxing this can only replace
    // a broken triangulation with a certified-correct one — never regress a face.
    if vertices.iter().any(|x| {
        o.add(su.scale(x.uv[0] - p[0]))
            .add(sv.scale(x.uv[1] - p[1]))
            .sub(x.position)
            .length()
            > ps * 1e-6
    }) {
        return None;
    }
    let mut cdt = ConstrainedDelaunayTriangulation::<IndexedPoint>::new();
    let mut handles = Vec::new();
    for (i, p) in vertices.iter().enumerate() {
        // Underflow residues are zero (see `surface_cdt`).
        let h = cdt
            .insert(IndexedPoint {
                position: spade::mitigate_underflow(Point2::new(p.uv[0], p.uv[1])),
                authored: i,
            })
            .ok()?;
        if h.index() != i {
            return None;
        }
        handles.push(h);
    }
    if cdt.num_vertices() != vertices.len() {
        return None;
    }
    let mut boundary = rustc_hash::FxHashSet::default();
    let mut directed_boundary = rustc_hash::FxHashSet::default();
    for range in &ranges {
        for i in range.clone() {
            let n = if i + 1 == range.end {
                range.start
            } else {
                i + 1
            };
            let made = cdt.try_add_constraint(handles[i], handles[n]);
            if made.len() > 1 || !cdt.exists_constraint(handles[i], handles[n]) {
                return None;
            }
            boundary.insert((i.min(n), i.max(n)));
            directed_boundary.insert((i, n));
        }
    }
    let actual = cdt
        .undirected_edges()
        .filter(|e| e.data().is_constraint_edge())
        .map(|e| {
            let [a, b] = e.vertices();
            let (a, b) = (a.data().authored, b.data().authored);
            (a.min(b), a.max(b))
        })
        .collect::<rustc_hash::FxHashSet<_>>();
    if actual != boundary {
        return None;
    }
    let mut triangles = Vec::new();
    let hole_boxes = HoleBoxes::new(&holes);
    for f in cdt.inner_faces() {
        let mut t = f.vertices().map(|x| x.data().authored);
        let uv = t.map(|i| vertices[i].uv);
        let m = [
            (uv[0][0] + uv[1][0] + uv[2][0]) / 3.0,
            (uv[0][1] + uv[1][1] + uv[2][1]) / 3.0,
        ];
        if !point_in_polygon(&outer, m) || hole_boxes.any_contains(&holes, m) {
            continue;
        }
        let ar = triangle_area(uv[0], uv[1], uv[2]);
        if ar == 0.0 {
            return None;
        }
        if ar < 0.0 {
            t.swap(1, 2);
        }
        let minimum = (0..3).min_by_key(|&index| t[index]).unwrap_or(0);
        t.rotate_left(minimum);
        triangles.push(t);
    }
    triangles.sort_unstable();
    if !certified_planar_trim(&vertices, &triangles, &outer, &holes) {
        return None;
    }
    let mut used = vec![false; vertices.len()];
    let mut dir = rustc_hash::FxHashMap::default();
    let mut uniq = rustc_hash::FxHashSet::default();
    for &[a, b, c] in &triangles {
        for i in [a, b, c] {
            used[i] = true;
        }
        let mut k = [a, b, c];
        k.sort_unstable();
        if !uniq.insert(k) {
            return None;
        }
        for e in [(a, b), (b, c), (c, a)] {
            *dir.entry(e).or_insert(0usize) += 1;
        }
    }
    if used.iter().any(|&x| !x) {
        return None;
    }
    for &(a, b) in &directed_boundary {
        if dir.get(&(a, b)).copied() != Some(1) || dir.get(&(b, a)).copied().unwrap_or(0) != 0 {
            return None;
        }
    }
    for (&(a, b), &n) in &dir {
        if n != 1 || (!directed_boundary.contains(&(a, b)) && dir.get(&(b, a)).copied() != Some(1))
        {
            return None;
        }
    }
    Some(DirectPlanar {
        vertices,
        triangles,
    })
}

/// The result of a constrained-Delaunay triangulation of a face's trim region:
/// the boundary vertices (outer loop then each hole, concatenated) and the
/// triangles indexing them, plus the constraint (loop) edges that refinement
/// must never split.
pub(in crate::watertight_tessellation) struct CdtMesh {
    pub(in crate::watertight_tessellation) vertices: Vec<FaceVertex>,
    pub(in crate::watertight_tessellation) triangles: Vec<[usize; 3]>,
    pub(in crate::watertight_tessellation) boundary_pairs: rustc_hash::FxHashSet<(usize, usize)>,
}

/// Constrained-Delaunay triangulation of ANY (planar or curved) face's trim
/// region, from its outer loop + hole loops in UV. Generalises
/// [`direct_planar_cdt`]: it does NOT assume the surface is planar, and it feeds
/// the Delaunay predicate METRIC-SCALED uv (`scale = [√E, √G]`, the per-axis
/// first-fundamental-form magnitudes) so the triangulation is well-shaped on the
/// real surface rather than in a distorted parameter box — the fix for the
/// extreme-aspect / non-uniform-parameterization folds the ear-clip path
/// produces. Holes are constraints (no bridging), the region of a simple PSLG
/// triangulates without stalls or fans, and the result of a simple constrained
/// domain is always a valid, orientable triangulation (no junction odd cycle).
///
/// Boundary vertices are inserted verbatim as constraints, so they are never
/// moved or dropped — shared-edge coincidence (watertightness) is preserved
/// exactly. `refine_interior` (which works on triangle edges, skipping
/// `boundary_pairs`) then densifies the interior for curvature.
///
/// Returns `None` — the caller falls back to bridge+ear-clip — when the loops do
/// not form a simple PSLG or the Delaunay does not reproduce every constraint
/// edge, so a face this can't safely handle keeps its existing path bit-for-bit.
pub(in crate::watertight_tessellation) fn surface_cdt(outer: &[FaceVertex], holes: &[Vec<FaceVertex>], scale: [f64; 2], purpose: MeshPurpose) -> Option<CdtMesh> {
    let _timer = stage_timer(Stage::Cdt);
    use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
    let decline = |why: &str| -> Option<CdtMesh> {
        if brep_geometry::env_read::var("BREP_DEBUG_CDT").is_ok() {
            eprintln!("[cdt] decline: {why} (outer={}, holes={})", outer.len(), holes.len());
        }
        None
    };
    if outer.len() < 3 || holes.iter().any(|h| h.len() < 3) {
        return decline("degenerate loop");
    }
    if !valid_planar_pslg(outer, holes) {
        // An outer loop that is simple but for touching itself at vertices it
        // visits twice (a wall pinched to a point, as where a tee's branch
        // touches the main pipe's crown) is triangulated here rather than left
        // to the ear clip, whose fan the flipper then spends hundreds of rounds
        // converting.
        // Likewise a hole that touches itself at a corner, under its switch.
        if holes.is_empty() || pinched_holes_enabled(purpose) {
            if let Some(mesh) = pinched_cdt(outer, holes, scale) {
                return Some(mesh);
            }
        }
        return decline("not a simple PSLG");
    }
    // Concatenate loops into one vertex list; record each loop's index range so
    // the constraint edges (and the caller's boundary_pairs) follow the loops.
    let mut vertices: Vec<FaceVertex> = outer.to_vec();
    let mut ranges = vec![0..outer.len()];
    for h in holes {
        let s = vertices.len();
        vertices.extend_from_slice(h);
        ranges.push(s..vertices.len());
    }
    // Reject exact uv-duplicates (a degenerate PSLG spade can't constrain).
    let mut seen = FxHashSet::default();
    if vertices
        .iter()
        .any(|p| !seen.insert((p.uv[0].to_bits(), p.uv[1].to_bits())))
    {
        return decline("exact uv duplicate");
    }
    let [su, sv] = [scale[0].max(1e-12), scale[1].max(1e-12)];
    let build_timer = stage_timer(Stage::CdtBuild);
    let mut cdt = ConstrainedDelaunayTriangulation::<IndexedPoint>::new();
    let mut handles = Vec::with_capacity(vertices.len());
    let insert_timer = stage_timer(Stage::CdtInsert);
    for (i, p) in vertices.iter().enumerate() {
        // Metric-scaled uv: Delaunay quality is judged in ~unrolled 3D lengths.
        // A station on a domain end can carry a residue like 8e-44 for its
        // zero (a rational pcurve evaluated at its clamped end); spade refuses
        // any nonzero coordinate below 2^-142, which declined the whole face to
        // the ear clip. Such a value IS zero at every scale this mesher works at.
        let position = spade::mitigate_underflow(Point2::new(p.uv[0] * su, p.uv[1] * sv));
        let h = cdt.insert(IndexedPoint { position, authored: i });
        let Ok(h) = h else {
            if brep_geometry::env_read::var("BREP_DEBUG_CDT").is_ok() {
                eprintln!("[cdt] insert {i}: {:?} uv=({:e},{:e}) scaled=({:e},{:e})", h.err(), p.uv[0], p.uv[1], position.x, position.y);
            }
            return decline("insert error");
        };
        if h.index() != i {
            return decline("coincident insert");
        }
        handles.push(h);
    }
    if cdt.num_vertices() != vertices.len() {
        return decline("vertex count mismatch");
    }
    drop(insert_timer);
    let constraint_timer = stage_timer(Stage::CdtConstraint);
    let mut boundary_pairs: rustc_hash::FxHashSet<(usize, usize)> = rustc_hash::FxHashSet::default();
    let mut directed_boundary: FxHashSet<(usize, usize)> = FxHashSet::default();
    for range in &ranges {
        for i in range.clone() {
            let n = if i + 1 == range.end { range.start } else { i + 1 };
            let made = cdt.try_add_constraint(handles[i], handles[n]);
            if made.len() > 1 || !cdt.exists_constraint(handles[i], handles[n]) {
                return decline("constraint had to be split");
            }
            boundary_pairs.insert((i.min(n), i.max(n)));
            directed_boundary.insert((i, n));
        }
    }
    // Every authored constraint edge must survive as a CDT constraint (no more,
    // no fewer) — else the region is not the one we intended.
    let actual = cdt
        .undirected_edges()
        .filter(|e| e.data().is_constraint_edge())
        .map(|e| {
            let [a, b] = e.vertices();
            let (a, b) = (a.data().authored, b.data().authored);
            (a.min(b), a.max(b))
        })
        .collect::<rustc_hash::FxHashSet<_>>();
    if actual != boundary_pairs {
        return decline("constraint set mismatch");
    }
    drop(constraint_timer);
    drop(build_timer);
    let flood_timer = stage_timer(Stage::CdtFlood);
    // Keep only faces inside the outer loop and outside every hole, determined
    // TOPOLOGICALLY by flooding from the outer (infinite) face and counting
    // CONSTRAINT-edge crossings: a face is in the trimmed region iff that parity
    // is odd (inside the outer, then back out of each hole). This is exact and
    // orientation-free, replacing the horizontal-ray parity test which grazes
    // the near-collinear edges of an axis-aligned rim/hole on a thin
    // metric-scaled wall and mis-counts (ABC 00000333 rings: it kept slivers
    // straddling the rim, so the manifold check rejected an otherwise clean CDT).
    let mut adjacency = vec![[(None, false); 3]; cdt.num_all_faces()];
    let mut queue: std::collections::VecDeque<(usize, bool)> = std::collections::VecDeque::new();
    for face in cdt.inner_faces() {
        let face_index = face.fix().index();
        let mut entry = [(None, false); 3];
        for (slot, edge) in face.adjacent_edges().into_iter().enumerate() {
            let is_constraint = edge.is_constraint_edge();
            let neighbor = edge.rev().face();
            if neighbor.is_outer() {
                // Crossing from the outer face (parity 0) into this face.
                queue.push_back((face_index, is_constraint));
            } else if let Some(inner) = neighbor.as_inner() {
                entry[slot] = (Some(inner.index()), is_constraint);
            }
        }
        adjacency[face_index] = entry;
    }
    let mut inside = vec![None; cdt.num_all_faces()];
    while let Some((face_index, parity)) = queue.pop_front() {
        if inside[face_index].is_some() {
            continue;
        }
        inside[face_index] = Some(parity);
        for &(neighbor, is_constraint) in &adjacency[face_index] {
            if let Some(neighbor) = neighbor {
                if inside[neighbor].is_none() {
                    queue.push_back((neighbor, parity ^ is_constraint));
                }
            }
        }
    }
    let mut triangles: Vec<[usize; 3]> = Vec::new();
    for f in cdt.inner_faces() {
        if !inside[f.fix().index()].unwrap_or(false) {
            continue;
        }
        let mut t = f.vertices().map(|x| x.data().authored);
        let uv = t.map(|i| vertices[i].uv);
        // Keep zero-area slivers (like the ear-clip path) so the manifold edge
        // count stays exact; the emission filter drops point-coincident ones
        // downstream. Orient CCW in uv (the same_sense emission convention).
        if triangle_area(uv[0], uv[1], uv[2]) < 0.0 {
            t.swap(1, 2);
        }
        triangles.push(t);
    }
    drop(flood_timer);
    if triangles.len() < ranges.iter().map(|r| r.len()).sum::<usize>().saturating_sub(2) {
        // A valid trim triangulation has at least (boundary_verts - 2 - 2*holes)
        // triangles; far fewer means the inside filter rejected the real region
        // (e.g. an inverted outer loop). Decline and let ear-clip try.
        return decline("too few interior triangles");
    }
    let _check_timer = stage_timer(Stage::CdtCheck);
    // Manifold check: every kept triangle's directed edges are unique, every
    // boundary edge is used from ONE side only, and every interior edge is shared
    // by an opposite twin. A SLIT loop (an edge traversed both ways) or a filter
    // that kept an outside triangle both violate this — decline and let the
    // ear-clip path (which tolerates degenerate slit trims via slivers) own them.
    let mut dir: FxHashMap<(usize, usize), usize> = FxHashMap::default();
    for &[a, b, c] in &triangles {
        for e in [(a, b), (b, c), (c, a)] {
            *dir.entry(e).or_insert(0) += 1;
        }
    }
    for (&(a, b), &n) in &dir {
        if n != 1 {
            return decline("overlapping triangles (directed edge reused)");
        }
        let opp = dir.get(&(b, a)).copied().unwrap_or(0);
        if directed_boundary.contains(&(a, b)) {
            if opp != 0 {
                if brep_geometry::env_read::var("BREP_DEBUG_CDT").is_ok() {
                    eprintln!(
                        "[cdt]   both-sides edge a={a} b={b} uv_a=({:.5},{:.5}) uv_b=({:.5},{:.5})",
                        vertices[a].uv[0], vertices[a].uv[1], vertices[b].uv[0], vertices[b].uv[1]
                    );
                }
                return decline("boundary edge used from both sides");
            }
        } else if opp != 1 {
            if brep_geometry::env_read::var("BREP_DEBUG_CDT").is_ok() {
                eprintln!(
                    "[cdt]   no-twin edge a={a} b={b} uv_a=({:.5},{:.5}) uv_b=({:.5},{:.5})",
                    vertices[a].uv[0], vertices[a].uv[1], vertices[b].uv[0], vertices[b].uv[1]
                );
            }
            return decline("interior edge not shared by a twin");
        }
    }
    Some(CdtMesh {
        vertices,
        triangles,
        boundary_pairs,
    })
}


/// A trim region whose loops touch themselves at corners is triangulated exactly
/// when it has holes too. Off by default; `BREP_PINCHED_HOLES=1` turns it on, for a picture only.
pub(in crate::watertight_tessellation) fn pinched_holes_enabled(purpose: MeshPurpose) -> bool {
    purpose == MeshPurpose::Picture && crate::switch!("BREP_PINCHED_HOLES", false)
}

/// The constrained Delaunay triangulation of a region some of whose loops
/// visit some uv points twice, touching themselves there and nowhere else:
/// each such point is inserted once, and the loop's constraint edges join the
/// shared vertex on both of its visits. `None` declines (the ear clip
/// answers) unless:
///
/// - every repeated point is an exact uv duplicate, visited exactly twice by
///   ONE loop, not on consecutive stations, at one point in space where the
///   face has holes, and its two visits KISS rather than cross: the rays there (each visit's outgoing direction and its
///   incoming one reversed) do not alternate around the point;
/// - no two segments cross, and none touches another except at a shared
///   endpoint (a pair sharing one must not overlap along a line), so no loop
///   touches another;
/// - the triangulation reproduces every constraint edge unsplit, its kept
///   triangles use every boundary edge once from one side and every interior
///   edge twice, once each way, and their uv area is the outer loop's less
///   the holes'.
fn pinched_cdt(outer: &[FaceVertex], holes: &[Vec<FaceVertex>], scale: [f64; 2]) -> Option<CdtMesh> {
    use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
    if outer.len() < 4 || signed_area(outer) <= 0.0 || holes.iter().any(|hole| signed_area(hole) >= 0.0) {
        return None;
    }
    let mut stations: Vec<FaceVertex> = outer.to_vec();
    // Of every station: its loop, and the stations after and before it there.
    let mut ring_of = vec![0usize; outer.len()];
    for (ring, hole) in holes.iter().enumerate() {
        stations.extend_from_slice(hole);
        ring_of.resize(stations.len(), ring + 1);
    }
    let n = stations.len();
    let (mut next, mut previous) = (vec![0usize; n], vec![0usize; n]);
    let mut start = 0;
    for ring in std::iter::once(outer).chain(holes.iter().map(Vec::as_slice)) {
        for k in 0..ring.len() {
            let (here, after) = (start + k, start + (k + 1) % ring.len());
            next[here] = after;
            previous[after] = here;
        }
        start += ring.len();
    }
    // Canonical vertex of every station: the first station at its uv bits.
    let mut first_at: FxHashMap<(u64, u64), usize> = FxHashMap::default();
    let mut vertices: Vec<FaceVertex> = Vec::with_capacity(n);
    let mut canonical = Vec::with_capacity(n);
    let mut visits: FxHashMap<usize, Vec<usize>> = FxHashMap::default();
    for (station, vertex) in stations.iter().enumerate() {
        if !(vertex.uv[0].is_finite() && vertex.uv[1].is_finite()) {
            return None;
        }
        let key = (vertex.uv[0].to_bits(), vertex.uv[1].to_bits());
        let index = *first_at.entry(key).or_insert_with(|| {
            vertices.push(*vertex);
            vertices.len() - 1
        });
        canonical.push(index);
        visits.entry(index).or_default().push(station);
    }
    let repeated: Vec<(usize, Vec<usize>)> = visits.into_iter().filter(|(_, at)| at.len() > 1).collect();
    if repeated.is_empty() || repeated.len() > 16 || repeated.iter().any(|(_, at)| at.len() != 2) {
        return None;
    }
    let uv = |station: usize| stations[station].uv;
    let angle = |from: [f64; 2], to: [f64; 2]| (to[1] - from[1]).atan2(to[0] - from[0]);
    // Counterclockwise sweep from `start` to `x`, in [0, 2π).
    let sweep = |start: f64, x: f64| (x - start).rem_euclid(std::f64::consts::TAU);
    for (_, at) in &repeated {
        let (i, j) = (at[0], at[1]);
        if ring_of[i] != ring_of[j] || next[i] == j || next[j] == i {
            return None;
        }
        // The visits become one mesh vertex, so with holes they must be one point in space too:
        // the second visit's edges would else leave the neighbouring faces' boundary.
        if !holes.is_empty() && !same_point(stations[i].position, stations[j].position) {
            return None;
        }
        let wedge = |k: usize| {
            let here = uv(k);
            (angle(here, uv(next[k])), angle(here, uv(previous[k])))
        };
        let ((out_i, in_i), (out_j, in_j)) = (wedge(i), wedge(j));
        let inside = |out: f64, back: f64, x: f64| {
            let width = sweep(out, back);
            let at = sweep(out, x);
            at > 0.0 && at < width
        };
        // Kissing: the second visit's two rays lie in the same arc of the
        // first's (both inside its wedge, where the region is the two wedges'
        // overlap, or both outside, where it is their union). Alternating
        // rays are a crossing; a ray along another is neither and declines.
        let rays = [out_j, in_j];
        if rays.iter().any(|&x| [out_i, in_i].iter().any(|&y| sweep(y, x) == 0.0)) {
            return None;
        }
        let count = rays.iter().filter(|&&x| inside(out_i, in_i, x)).count();
        if count == 1 {
            return None;
        }
    }
    // No crossing, and a touch only at a shared endpoint.
    let (lo, hi) = outer.iter().fold(([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]), |(mut lo, mut hi), v| {
        for axis in 0..2 {
            lo[axis] = lo[axis].min(v.uv[axis]);
            hi[axis] = hi[axis].max(v.uv[axis]);
        }
        (lo, hi)
    });
    let span = (hi[0] - lo[0]).abs().max((hi[1] - lo[1]).abs()).max(1e-12);
    let epsilon = 256.0 * f64::EPSILON * span * span;
    let margin = epsilon + 4.0 * f64::EPSILON * span;
    let on_segment = |point: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        triangle_area(a, b, point).abs() <= epsilon
            && point[0] >= a[0].min(b[0]) - epsilon
            && point[0] <= a[0].max(b[0]) + epsilon
            && point[1] >= a[1].min(b[1]) - epsilon
            && point[1] <= a[1].max(b[1]) + epsilon
    };
    let boxes: Vec<[f64; 4]> = (0..n)
        .map(|k| {
            let (a, b) = (uv(k), uv(next[k]));
            [a[0].min(b[0]), a[0].max(b[0]), a[1].min(b[1]), a[1].max(b[1])]
        })
        .collect();
    let index = BoxIndex::new(&boxes);
    for e in 0..n {
        if canonical[e] == canonical[next[e]] {
            return None;
        }
        let (a0, a1) = (uv(e), uv(next[e]));
        let (ca0, ca1) = (canonical[e], canonical[next[e]]);
        let mut bad = false;
        index.visit(boxes[e], margin, |f| {
            if f <= e {
                return false;
            }
            let (b0, b1) = (uv(f), uv(next[f]));
            let (cb0, cb1) = (canonical[f], canonical[next[f]]);
            tess_profile(|p| p.pslg_segment_tests += 1);
            if segments_properly_cross(a0, a1, b0, b1, epsilon) {
                bad = true;
                return true;
            }
            let shared = [ca0, ca1].iter().filter(|c| **c == cb0 || **c == cb1).count();
            let touch = match shared {
                // Disjoint segments: no touch at all.
                0 => on_segment(a0, b0, b1) || on_segment(a1, b0, b1) || on_segment(b0, a0, a1) || on_segment(b1, a0, a1),
                // One shared endpoint: neither segment's other end on the other.
                1 => {
                    let a_other = if ca0 == cb0 || ca0 == cb1 { a1 } else { a0 };
                    let b_other = if cb0 == ca0 || cb0 == ca1 { b1 } else { b0 };
                    on_segment(a_other, b0, b1) || on_segment(b_other, a0, a1)
                }
                // The same segment twice.
                _ => true,
            };
            if touch {
                bad = true;
            }
            bad
        });
        if bad {
            return None;
        }
    }
    let [su, sv] = [scale[0].max(1e-12), scale[1].max(1e-12)];
    let mut cdt = ConstrainedDelaunayTriangulation::<IndexedPoint>::new();
    let mut handles = Vec::with_capacity(vertices.len());
    for (i, p) in vertices.iter().enumerate() {
        let position = spade::mitigate_underflow(Point2::new(p.uv[0] * su, p.uv[1] * sv));
        let h = cdt.insert(IndexedPoint { position, authored: i }).ok()?;
        if h.index() != i {
            return None;
        }
        handles.push(h);
    }
    if cdt.num_vertices() != vertices.len() {
        return None;
    }
    let mut boundary_pairs: rustc_hash::FxHashSet<(usize, usize)> = rustc_hash::FxHashSet::default();
    let mut directed_boundary: FxHashSet<(usize, usize)> = FxHashSet::default();
    for e in 0..n {
        let (a, b) = (canonical[e], canonical[next[e]]);
        let made = cdt.try_add_constraint(handles[a], handles[b]);
        if made.len() > 1 || !cdt.exists_constraint(handles[a], handles[b]) {
            return None;
        }
        if !boundary_pairs.insert((a.min(b), a.max(b))) {
            return None;
        }
        directed_boundary.insert((a, b));
    }
    let actual = cdt
        .undirected_edges()
        .filter(|e| e.data().is_constraint_edge())
        .map(|e| {
            let [a, b] = e.vertices();
            let (a, b) = (a.data().authored, b.data().authored);
            (a.min(b), a.max(b))
        })
        .collect::<rustc_hash::FxHashSet<_>>();
    if actual != boundary_pairs {
        return None;
    }
    // Inside by constraint-crossing parity from the outer face, as above.
    let mut adjacency = vec![[(None, false); 3]; cdt.num_all_faces()];
    let mut queue: std::collections::VecDeque<(usize, bool)> = std::collections::VecDeque::new();
    for face in cdt.inner_faces() {
        let face_index = face.fix().index();
        let mut entry = [(None, false); 3];
        for (slot, edge) in face.adjacent_edges().into_iter().enumerate() {
            let is_constraint = edge.is_constraint_edge();
            let neighbor = edge.rev().face();
            if neighbor.is_outer() {
                queue.push_back((face_index, is_constraint));
            } else if let Some(inner) = neighbor.as_inner() {
                entry[slot] = (Some(inner.index()), is_constraint);
            }
        }
        adjacency[face_index] = entry;
    }
    let mut inside = vec![None; cdt.num_all_faces()];
    while let Some((face_index, parity)) = queue.pop_front() {
        if inside[face_index].is_some() {
            continue;
        }
        inside[face_index] = Some(parity);
        for &(neighbor, is_constraint) in &adjacency[face_index] {
            if let Some(neighbor) = neighbor {
                if inside[neighbor].is_none() {
                    queue.push_back((neighbor, parity ^ is_constraint));
                }
            }
        }
    }
    let mut triangles: Vec<[usize; 3]> = Vec::new();
    let mut area = 0.0f64;
    for f in cdt.inner_faces() {
        if !inside[f.fix().index()].unwrap_or(false) {
            continue;
        }
        let mut t = f.vertices().map(|x| x.data().authored);
        let corners = t.map(|i| vertices[i].uv);
        let signed = triangle_area(corners[0], corners[1], corners[2]);
        if signed < 0.0 {
            t.swap(1, 2);
        }
        area += signed.abs();
        triangles.push(t);
    }
    let expected = signed_area(outer) + holes.iter().map(|hole| signed_area(hole)).sum::<f64>();
    let roundoff = 64.0 * f64::EPSILON * span * span * (triangles.len() + n) as f64;
    if !((area - expected).abs() <= roundoff.max(expected * 1e-10)) {
        return None;
    }
    let mut dir: FxHashMap<(usize, usize), usize> = FxHashMap::default();
    for &[a, b, c] in &triangles {
        for e in [(a, b), (b, c), (c, a)] {
            *dir.entry(e).or_insert(0) += 1;
        }
    }
    for (&(a, b), &count) in &dir {
        let opposite = dir.get(&(b, a)).copied().unwrap_or(0);
        let fine = count == 1 && if directed_boundary.contains(&(a, b)) { opposite == 0 } else { opposite == 1 };
        if !fine {
            return None;
        }
    }
    if !directed_boundary.iter().all(|edge| dir.get(edge) == Some(&1)) {
        return None;
    }
    Some(CdtMesh { vertices, triangles, boundary_pairs })
}


