//! The board view's pour fills as triangle meshes, kept between frames.
//!
//! The view painted each zone's fill by re-triangulating every stored piece on
//! every frame with [`brep_ecad_core::board::zones::fill_triangles`]. That
//! function cuts the whole piece into a strip at EVERY vertex height, so a
//! ground pour with thousands of clearance holes became millions of triangles
//! (2.57 million for 106 thousand fill vertices on a 740-part board), rebuilt
//! and sent to the renderer every frame. Its strips share every inner edge,
//! which the 3D board model needs, so it stays as it is for that.
//!
//! Here a piece is cut into trapezoids that run on for as long as the same two
//! edges bound them, which is a few per vertex instead of one per strip
//! crossed, and the result is kept in board units for as long as the piece's
//! rings are exactly the same. A frame then only maps the kept corners to the
//! screen, which is all that pan and zoom change.
use brep_ecad_core::Point;
use brep_ecad_core::board::Board;
use std::collections::BTreeMap;

/// One fill piece's rings (the key) and its triangles in board units.
struct PieceMesh {
    rings: Vec<Vec<Point>>,
    vertices: Vec<(f64, f64)>,
    indices: Vec<u32>,
}

/// Every zone's fill, piece by piece, in the board's zone order.
#[derive(Default)]
pub(crate) struct PourMeshes {
    zones: Vec<Vec<PieceMesh>>,
}

impl PourMeshes {
    /// Bring the meshes up to `board`'s fills: a piece whose rings equal the
    /// kept piece's keeps its mesh, any other is cut again.
    pub(crate) fn refresh(&mut self, board: &Board) {
        self.zones.resize_with(board.zones.len(), Vec::new);
        for (kept, zone) in self.zones.iter_mut().zip(&board.zones) {
            kept.truncate(zone.fill.len());
            for (k, piece) in zone.fill.iter().enumerate() {
                let rings = piece.display_rings();
                let same = kept.get(k).is_some_and(|mesh| {
                    mesh.rings.len() == rings.len() && mesh.rings.iter().zip(&rings).all(|(a, b)| a.as_slice() == b.as_ref())
                });
                if same {
                    continue;
                }
                let rings: Vec<Vec<Point>> = rings.iter().map(|ring| ring.to_vec()).collect();
                let borrowed: Vec<&[Point]> = rings.iter().map(Vec::as_slice).collect();
                let (vertices, indices) = region_trapezoids(&borrowed);
                let mesh = PieceMesh { rings, vertices, indices };
                if k < kept.len() {
                    kept[k] = mesh;
                } else {
                    kept.push(mesh);
                }
            }
        }
    }

    /// Zone `z`'s fill as one mesh, each corner mapped by `screen`.
    pub(crate) fn mesh(&self, z: usize, color: egui::Color32, screen: impl Fn(f64, f64) -> egui::Pos2) -> egui::epaint::Mesh {
        let mut mesh = egui::epaint::Mesh::default();
        for piece in self.zones.get(z).into_iter().flatten() {
            let base = mesh.vertices.len() as u32;
            mesh.vertices.reserve(piece.vertices.len());
            for &(x, y) in &piece.vertices {
                mesh.colored_vertex(screen(x, y), color);
            }
            mesh.indices.extend(piece.indices.iter().map(|i| base + i));
        }
        mesh
    }
}

/// The even-odd region of `rings` as trapezoids, two triangles each: corners
/// and the indices of their triangles. The region is the one
/// [`brep_ecad_core::board::zones::fill_triangles`] covers, cut at the heights
/// where the pair of edges bounding a span changes, not at every vertex height.
pub(crate) fn region_trapezoids(rings: &[&[Point]]) -> (Vec<(f64, f64)>, Vec<u32>) {
    type Edge = ((f64, f64), (f64, f64));
    let mut edges: Vec<Edge> = vec![];
    let mut ys: Vec<i32> = vec![];
    for ring in rings {
        for i in 0..ring.len() {
            let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
            ys.push(a.y);
            if a.y != b.y {
                let (a, b) = if a.y < b.y { (a, b) } else { (b, a) };
                edges.push(((f64::from(a.x), f64::from(a.y)), (f64::from(b.x), f64::from(b.y))));
            }
        }
    }
    ys.sort_unstable();
    ys.dedup();
    edges.sort_by(|a, b| a.0.1.total_cmp(&b.0.1));
    // An edge's x at `y`, exact at both of its ends.
    let x_at = |e: &Edge, y: f64| {
        if y == e.0.1 {
            e.0.0
        } else if y == e.1.1 {
            e.1.0
        } else {
            e.0.0 + (e.1.0 - e.0.0) * (y - e.0.1) / (e.1.1 - e.0.1)
        }
    };
    let mut vertices = vec![];
    let mut indices = vec![];
    let mut emit = |l: &Edge, r: &Edge, top: f64, bottom: f64| {
        let base = vertices.len() as u32;
        vertices.extend([(x_at(l, top), top), (x_at(r, top), top), (x_at(r, bottom), bottom), (x_at(l, bottom), bottom)]);
        indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
    };
    // The spans open after the last strip: (left edge, right edge) to top.
    let mut open: BTreeMap<(usize, usize), f64> = BTreeMap::new();
    let mut active: Vec<usize> = vec![];
    let mut next = 0;
    for w in ys.windows(2) {
        let (y0, y1) = (f64::from(w[0]), f64::from(w[1]));
        while next < edges.len() && edges[next].0.1 <= y0 {
            active.push(next);
            next += 1;
        }
        active.retain(|&e| edges[e].1.1 > y0);
        let mid = 0.5 * (y0 + y1);
        let mut here: Vec<(f64, usize)> = active.iter().map(|&e| (x_at(&edges[e], mid), e)).collect();
        here.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        // A span bounded by the same two edges as one open runs on; any other
        // open span ends here.
        let mut still = BTreeMap::new();
        for pair in here.chunks_exact(2) {
            let key = (pair[0].1, pair[1].1);
            still.insert(key, open.remove(&key).unwrap_or(y0));
        }
        for ((l, r), top) in std::mem::replace(&mut open, still) {
            emit(&edges[l], &edges[r], top, y0);
        }
    }
    if let Some(&last) = ys.last() {
        for ((l, r), top) in open {
            emit(&edges[l], &edges[r], top, f64::from(last));
        }
    }
    (vertices, indices)
}

