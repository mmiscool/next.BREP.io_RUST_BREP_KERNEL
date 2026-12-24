//! The board view's pour fills as triangle meshes, kept between frames.
//!
//! The view painted each zone's fill by re-triangulating every stored piece on
//! every frame, a strip at every vertex height: millions of triangles for a
//! ground pour with thousands of clearance holes (2.57 million for 106
//! thousand fill vertices on a 740-part board), rebuilt and sent to the
//! renderer every frame. Now a piece is cut once by
//! [`brep_ecad_core::board::zones::fill_triangles`], whose trapezoids run on
//! while the same two edges bound them and share every corner with their
//! neighbours (the 3D board model draws the same triangles), and the result is
//! kept in board units for as long as the piece's rings are exactly the same.
//! A frame then only maps the kept corners to the screen, which is all that pan
//! and zoom change.
use brep_ecad_core::Point;
use brep_ecad_core::board::Board;
use brep_ecad_core::board::zones::fill_triangles;
use std::collections::HashMap;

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
                let (vertices, indices) = indexed(&fill_triangles(&borrowed));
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

/// Triangles as corners and the indices of each triangle's three: a corner
/// the triangles share is one vertex.
fn indexed(triangles: &[[(f64, f64); 3]]) -> (Vec<(f64, f64)>, Vec<u32>) {
    let mut vertices = vec![];
    let mut index: HashMap<(u64, u64), u32> = HashMap::new();
    let mut indices = Vec::with_capacity(triangles.len() * 3);
    for triangle in triangles {
        for &(x, y) in triangle {
            indices.push(*index.entry((x.to_bits(), y.to_bits())).or_insert_with(|| {
                vertices.push((x, y));
                (vertices.len() - 1) as u32
            }));
        }
    }
    (vertices, indices)
}

