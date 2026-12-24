//! The middle of a sphere's cube chart, triangulated by its own lattice.
//!
//! The certified atlas fills a chart with a triangular lattice laid out in
//! stereographic coordinates, where circles stay circles and every cell is
//! an equal equilateral triangle. Away from the chart's sides and the trim
//! those cells are the mesh: [`deep`] lists them, and the constrained
//! triangulation is left the collar between their rim and the constraints.
//! The rim is a constraint of that triangulation, so both parts share its
//! edges and vertices.
//!
//! `BREP_SPHERE_LATTICE` (default off). Any doubt (a node that does not insert, a rim edge that
//! is split, a flood that leaves the rim) hands the chart back to the whole triangulation.
use spade::{ConstrainedDelaunayTriangulation, Triangulation};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_SPHERE_LATTICE", false)
}

/// Coarser charts are mostly collar.
const LEAST_DIVISIONS: usize = 32;

/// Cells between a constraint's end and the nearest deep node. No constraint
/// is longer than [`LONGEST`] cells, so none comes within two cells of one.
const COLLAR: i32 = 3;
const LONGEST: f64 = 2.0;

/// The lattice of `stereographic_stations`, node for node.
struct Lattice {
    edge: f64,
    row_height: f64,
    rows: i32,
    columns: i32,
}

impl Lattice {
    fn new(divisions: usize) -> Self {
        use std::f64::consts::{FRAC_PI_2, SQRT_2};
        let sqrt_3 = 3.0_f64.sqrt();
        let chord_angle = 1.08 * SQRT_2 * FRAC_PI_2 / divisions as f64;
        let edge = 0.94 * sqrt_3 * chord_angle / 4.0;
        let row_height = edge * sqrt_3 * 0.5;
        let reach = SQRT_2 - 1.0;
        Self { edge, row_height, rows: (reach / row_height).ceil() as i32, columns: (reach / edge).ceil() as i32 }
    }

    fn chart(&self, row: i32, column: i32) -> [f64; 2] {
        let y = row as f64 * self.row_height;
        let x = (column as f64 + row.rem_euclid(2) as f64 * 0.5) * self.edge;
        let scale = 2.0 / (1.0 - x * x - y * y);
        [scale * x, scale * y]
    }

    /// A chart point in cells: columns (without the row's offset) and rows.
    fn cells(&self, [s, t]: [f64; 2]) -> [f64; 2] {
        let back = 1.0 / (1.0 + (1.0 + s * s + t * t).sqrt());
        [s * back / self.edge, t * back / self.row_height]
    }

    fn index(&self, row: i32, column: i32) -> Option<usize> {
        (row.abs() <= self.rows && column.abs() <= self.columns)
            .then(|| (row + self.rows) as usize * self.width() + (column + self.columns) as usize)
    }

    fn width(&self) -> usize {
        2 * self.columns as usize + 1
    }
}

pub(super) struct Deep {
    /// The chart coordinates of the nodes the triangles use.
    pub(super) nodes: Vec<[f64; 2]>,
    /// Counter-clockwise in the chart.
    pub(super) triangles: Vec<[u32; 3]>,
    /// The triangles' free edges, the triangles on their left.
    pub(super) rim: Vec<[u32; 2]>,
    /// The lattice's other nodes inside the chart, in its order.
    pub(super) others: Vec<[f64; 2]>,
}

/// The lattice cells clear of `constraints` whose nodes `admits` takes, or
/// `None` where the chart is coarse, a constraint is long, or no cell is.
pub(super) fn deep(
    divisions: usize,
    constraints: &[([f64; 2], [f64; 2])],
    admits: impl Fn([f64; 2]) -> bool,
) -> Option<Deep> {
    if divisions < LEAST_DIVISIONS {
        return None;
    }
    let lattice = Lattice::new(divisions);
    const FREE: u32 = u32::MAX;
    const TAKEN: u32 = u32::MAX - 1;
    let mut state = vec![FREE; (2 * lattice.rows as usize + 1) * lattice.width()];
    for &(a, b) in constraints {
        let [p, q] = [lattice.cells(a), lattice.cells(b)];
        if !((p[0] - q[0]).hypot(p[1] - q[1]) <= LONGEST) {
            return None;
        }
        for [x, y] in [p, q] {
            let (column, row) = (x.round() as i32, y.round() as i32);
            // One more each way for the rounding, one for the row's offset.
            for r in row - COLLAR - 1..=row + COLLAR + 1 {
                for c in column - COLLAR - 2..=column + COLLAR + 1 {
                    if let Some(i) = lattice.index(r, c) {
                        state[i] = TAKEN;
                    }
                }
            }
        }
    }
    for row in -lattice.rows..=lattice.rows {
        for column in -lattice.columns..=lattice.columns {
            let at = lattice.index(row, column)?;
            let uv = lattice.chart(row, column);
            if state[at] == FREE && !(uv[0].abs() < 1.0 && uv[1].abs() < 1.0 && admits(uv)) {
                state[at] = TAKEN;
            }
        }
    }
    let is_deep = |state: &[u32], (row, column): (i32, i32)| lattice.index(row, column).is_some_and(|i| state[i] != TAKEN);
    let mut nodes = Vec::new();
    let mut triangles = Vec::new();
    let mut rim = Vec::new();
    for row in -lattice.rows..lattice.rows {
        let odd = row.rem_euclid(2);
        for column in -lattice.columns..=lattice.columns {
            // The cell on the edge from (row, column) to the next node, and
            // the one that stands on its point beside it; with each side,
            // the node across it.
            let (a, b) = ((row, column), (row, column + 1));
            let (c, d) = ((row + 1, column + odd), (row + 1, column + odd + 1));
            let below = (row - 1, column + odd);
            let up = [(a, below), (b, d), (c, (row + 1, column + odd - 1))];
            let down = [(b, (row, column + 2)), (d, (row + 2, column + 1)), (c, a)];
            for cell in [up, down] {
                if !cell.iter().all(|&(corner, _)| is_deep(&state, corner)) {
                    continue;
                }
                let ids = cell.map(|((r, k), _)| {
                    let slot = &mut state[lattice.index(r, k).expect("a deep node")];
                    if *slot == FREE {
                        *slot = nodes.len() as u32;
                        nodes.push(lattice.chart(r, k));
                    }
                    *slot
                });
                triangles.push(ids);
                for side in 0..3 {
                    if !is_deep(&state, cell[side].1) {
                        rim.push([ids[side], ids[(side + 1) % 3]]);
                    }
                }
            }
        }
    }
    if triangles.is_empty() {
        return None;
    }
    let mut others = Vec::new();
    for row in -lattice.rows..=lattice.rows {
        for column in -lattice.columns..=lattice.columns {
            let uv = lattice.chart(row, column);
            if state[lattice.index(row, column)?] >= TAKEN && uv[0].abs() < 1.0 && uv[1].abs() < 1.0 {
                others.push(uv);
            }
        }
    }
    let deep = Deep { nodes, triangles, rim, others };
    Some(deep)
}

/// The faces of `triangulation` on the left of `rim` and everything they reach without crossing
/// it, by index: the part the deep cells already cover. `slot` names a vertex as `rim` does.
/// `None` unless every rim edge has one face of that part on its left and none on its right.
pub(super) fn covered<V: spade::HasPosition<Scalar = f64>>(
    triangulation: &ConstrainedDelaunayTriangulation<V>,
    rim: &rustc_hash::FxHashSet<(usize, usize)>,
    slot: impl Fn(&V) -> usize,
) -> Option<rustc_hash::FxHashSet<usize>> {
    let mut inside = rustc_hash::FxHashSet::default();
    if rim.is_empty() {
        return Some(inside);
    }
    let mut open = Vec::new();
    let mut met = 0;
    for face in triangulation.inner_faces() {
        let sides = face.adjacent_edges().iter().filter(|edge| rim.contains(&(slot(edge.from().data()), slot(edge.to().data())))).count();
        met += sides;
        if sides > 0 && inside.insert(face.fix().index()) {
            open.push(face);
        }
    }
    if met != rim.len() {
        return None;
    }
    while let Some(face) = open.pop() {
        for edge in face.adjacent_edges() {
            let (from, to) = (slot(edge.from().data()), slot(edge.to().data()));
            if rim.contains(&(from, to)) {
                continue;
            }
            if rim.contains(&(to, from)) {
                return None;
            }
            let next = edge.rev().face().as_inner()?;
            if inside.insert(next.fix().index()) {
                open.push(next);
            }
        }
    }
    Some(inside)
}

