//! A fill piece's edges bucketed by height, so the copper-to-fill test in
//! [`super::Board::connectivity_of`] reads only the edges beside a shape.
//!
//! [`FillPiece::touches`] measures every edge of the piece against the shape
//! and then runs a point-in-polygon test over every edge again. A ground pour
//! cut around a dense board has tens of thousands of edges and lies under
//! thousands of pads and tracks, and the board view asks for connectivity
//! every frame: that was seconds per frame on a 740-part board.
//!
//! The answer is the same as [`FillPiece::touches`], bit for bit. Each edge is
//! filed under every bucket its height range meets. The edge test accepts only
//! an edge whose height range meets the shape's box widened by 1, and every
//! such edge is in a bucket that box meets, so the buckets read hold every edge
//! the full scan could accept, judged by the same expression. The
//! point-in-polygon parity counts only edges that span the point's height, and
//! every one of those is in the point's own bucket, where each edge appears
//! once; the crossing expression is [`super::polygon_contains`]'s.
use super::zones::FillPiece;
use super::{Point, Shape};

pub(super) struct PieceIndex<'a> {
    piece: &'a FillPiece,
    /// The outer ring, then each hole.
    rings: Vec<&'a [Point]>,
    /// The height of bucket 0's bottom and of every bucket, in micrometres.
    y0: i64,
    cell: i64,
    /// Per bucket: (ring, index of the edge's first point in that ring).
    buckets: Vec<Vec<(u32, u32)>>,
}

impl<'a> PieceIndex<'a> {
    pub(super) fn new(piece: &'a FillPiece) -> Self {
        // An analytic (profile) piece keeps its own test.
        if piece.profile.is_some() || piece.outer.is_empty() {
            return Self { piece, rings: vec![], y0: 0, cell: 1, buckets: vec![] };
        }
        let rings: Vec<&[Point]> =
            std::iter::once(piece.outer.as_slice()).chain(piece.holes.iter().map(Vec::as_slice)).collect();
        let (mut lo, mut hi) = (i64::MAX, i64::MIN);
        let mut edges = 0usize;
        for ring in &rings {
            edges += ring.len();
            for p in ring.iter() {
                lo = lo.min(i64::from(p.y));
                hi = hi.max(i64::from(p.y));
            }
        }
        let count = (edges / 8).clamp(1, 4096) as i64;
        let cell = ((hi - lo + 1) + count - 1) / count;
        let cell = cell.max(1);
        let mut index = Self { piece, rings, y0: lo, cell, buckets: vec![vec![]; count as usize] };
        for (r, ring) in index.rings.iter().enumerate() {
            for i in 0..ring.len() {
                let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
                let (from, to) = (index.bucket(a.y.min(b.y).into()), index.bucket(a.y.max(b.y).into()));
                for bucket in &mut index.buckets[from..=to] {
                    bucket.push((r as u32, i as u32));
                }
            }
        }
        index
    }

    fn bucket(&self, y: i64) -> usize {
        ((y - self.y0).div_euclid(self.cell)).clamp(0, self.buckets.len() as i64 - 1) as usize
    }

    fn edge(&self, r: u32, i: u32) -> (Point, Point) {
        let ring = self.rings[r as usize];
        let i = i as usize;
        (ring[i], ring[(i + 1) % ring.len()])
    }

    /// [`FillPiece::touches`].
    pub(super) fn touches(&self, shape: &Shape) -> bool {
        if self.buckets.is_empty() {
            return self.piece.touches(shape);
        }
        let (lo, hi) = shape.bounds();
        let near = |a: Point, b: Point| {
            a.x.min(b.x) <= hi.x + 1 && a.x.max(b.x) >= lo.x - 1 && a.y.min(b.y) <= hi.y + 1 && a.y.max(b.y) >= lo.y - 1
        };
        let (from, to) = (self.bucket(i64::from(lo.y) - 1), self.bucket(i64::from(hi.y) + 1));
        self.buckets[from..=to].iter().flatten().any(|&(r, i)| {
            let (a, b) = self.edge(r, i);
            near(a, b) && Shape::segment(a, b, 0).distance(shape) <= 0.5
        }) || self.contains(shape.center())
    }

    /// [`FillPiece::distance`] wherever it is below `reach`, else some
    /// distance at least `reach`: the design rule check compares it only with
    /// clearances no larger. Zero when the piece holds the shape's centre, as
    /// there; otherwise the nearest of the edges beside the shape. An edge
    /// whose box keeps more than `reach` + 1 from the shape's box is farther
    /// than `reach` from the shape, and is the only kind of edge left unread.
    pub(super) fn distance(&self, shape: &Shape, reach: i32) -> f64 {
        if self.buckets.is_empty() {
            return self.piece.distance(shape);
        }
        if self.contains(shape.center()) {
            return 0.;
        }
        let (lo, hi) = shape.bounds();
        let r = i64::from(reach.max(0)) + 1;
        let (lx, ly, hx, hy) = (i64::from(lo.x) - r, i64::from(lo.y) - r, i64::from(hi.x) + r, i64::from(hi.y) + r);
        let mut best = f64::INFINITY;
        for &(ring, i) in self.buckets[self.bucket(ly)..=self.bucket(hy)].iter().flatten() {
            let (a, b) = self.edge(ring, i);
            if i64::from(a.x.max(b.x)) < lx
                || i64::from(a.x.min(b.x)) > hx
                || i64::from(a.y.max(b.y)) < ly
                || i64::from(a.y.min(b.y)) > hy
            {
                continue;
            }
            best = best.min(Shape::segment(a, b, 0).distance(shape));
        }
        best
    }

    /// [`FillPiece::contains`]: inside the outer ring and in no hole.
    fn contains(&self, p: Point) -> bool {
        let (px, py) = (f64::from(p.x), f64::from(p.y));
        let mut inside = vec![false; self.rings.len()];
        for &(r, i) in &self.buckets[self.bucket(i64::from(p.y))] {
            let (a, b) = self.edge(r, i);
            let (ax, ay, bx, by) = (f64::from(a.x), f64::from(a.y), f64::from(b.x), f64::from(b.y));
            if (ay > py) != (by > py) && px < ax + (py - ay) * (bx - ax) / (by - ay) {
                inside[r as usize] = !inside[r as usize];
            }
        }
        inside[0] && !inside[1..].iter().any(|&h| h)
    }
}

/// A fill piece's edges filed in a grid of square cells, for the gap from
/// another fill piece: [`FillPiece::distance_to_piece`] measures every edge
/// of one piece against every edge of the other, which on two pours of a
/// crowded layer (tens of thousands of edges each) took seconds per pair.
///
/// [`Self::gap_from`] is [`FillPiece::distance_to_piece`] bit for bit wherever
/// that is below `reach`, else some gap at least `reach`. Two edges closer than
/// `reach` have boxes within `reach` of each other on both axes, so the cells
/// the first edge's box widened by `reach` + 1 meets hold the second, and their
/// distance is the same expression, measured the same way round.
pub(super) struct EdgeGrid<'a> {
    piece: &'a FillPiece,
    /// The outer ring, then each hole.
    rings: Vec<&'a [Point]>,
    /// The lower corner of cell (0, 0), the side of every cell in
    /// micrometres, and the number of cells across and down.
    x0: i64,
    y0: i64,
    cell: i64,
    across: usize,
    down: usize,
    /// Per cell, row by row: (ring, index of the edge's first point in that ring).
    cells: Vec<Vec<(u32, u32)>>,
}

impl<'a> EdgeGrid<'a> {
    pub(super) fn new(piece: &'a FillPiece) -> Self {
        let mut grid = Self { piece, rings: vec![], x0: 0, y0: 0, cell: 1, across: 0, down: 0, cells: vec![] };
        // An analytic (profile) piece keeps its own measure.
        if piece.profile.is_some() || piece.outer.is_empty() {
            return grid;
        }
        grid.rings = std::iter::once(piece.outer.as_slice()).chain(piece.holes.iter().map(Vec::as_slice)).collect();
        let (mut lo, mut hi) = ((i64::MAX, i64::MAX), (i64::MIN, i64::MIN));
        let mut edges = 0usize;
        for ring in &grid.rings {
            edges += ring.len();
            for p in ring.iter() {
                lo = (lo.0.min(i64::from(p.x)), lo.1.min(i64::from(p.y)));
                hi = (hi.0.max(i64::from(p.x)), hi.1.max(i64::from(p.y)));
            }
        }
        // About four edges a cell.
        let (width, height) = (hi.0 - lo.0 + 1, hi.1 - lo.1 + 1);
        let count = (edges / 4).clamp(1, 1 << 20) as f64;
        let cell = (((width as f64) * (height as f64) / count).sqrt().ceil() as i64).max(1);
        grid.x0 = lo.0;
        grid.y0 = lo.1;
        grid.cell = cell;
        grid.across = ((width + cell - 1) / cell) as usize;
        grid.down = ((height + cell - 1) / cell) as usize;
        grid.cells = vec![vec![]; grid.across * grid.down];
        for r in 0..grid.rings.len() {
            let ring = grid.rings[r];
            for i in 0..ring.len() {
                let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
                let (cx, cy) = grid.span(a.x.min(b.x).into(), a.y.min(b.y).into(), a.x.max(b.x).into(), a.y.max(b.y).into());
                for y in cy.0..=cy.1 {
                    for x in cx.0..=cx.1 {
                        grid.cells[y * grid.across + x].push((r as u32, i as u32));
                    }
                }
            }
        }
        grid
    }

    /// The cells across and down that the box from (`lx`, `ly`) to (`hx`, `hy`)
    /// meets, clamped to the grid.
    fn span(&self, lx: i64, ly: i64, hx: i64, hy: i64) -> ((usize, usize), (usize, usize)) {
        let at = |v: i64, origin: i64, n: usize| ((v - origin).div_euclid(self.cell)).clamp(0, n as i64 - 1) as usize;
        (
            (at(lx, self.x0, self.across), at(hx, self.x0, self.across)),
            (at(ly, self.y0, self.down), at(hy, self.y0, self.down)),
        )
    }

    /// [`FillPiece::distance_to_piece`] from `piece` to this grid's piece
    /// wherever it is below `reach`, else some gap at least `reach`.
    pub(super) fn gap_from(&self, piece: &FillPiece, reach: i32) -> f64 {
        let other = self.piece;
        if self.cells.is_empty() || piece.profile.is_some() {
            return piece.distance_to_piece(other);
        }
        if other.outer.first().is_some_and(|p| piece.contains(*p))
            || piece.outer.first().is_some_and(|p| other.contains(*p))
        {
            return 0.;
        }
        let r = i64::from(reach.max(0)) + 1;
        let mut best = f64::INFINITY;
        for (a, b) in piece.edges() {
            let edge = Shape::segment(a, b, 0);
            let (e0, e1) = edge.bounds();
            let (lx, ly, hx, hy) = (i64::from(e0.x) - r, i64::from(e0.y) - r, i64::from(e1.x) + r, i64::from(e1.y) + r);
            if hx < self.x0
                || hy < self.y0
                || lx >= self.x0 + self.cell * self.across as i64
                || ly >= self.y0 + self.cell * self.down as i64
            {
                continue;
            }
            let (cx, cy) = self.span(lx, ly, hx, hy);
            for y in cy.0..=cy.1 {
                for &(ring, i) in self.cells[y * self.across + cx.0..=y * self.across + cx.1].iter().flatten() {
                    let ring = self.rings[ring as usize];
                    let i = i as usize;
                    let (c, d) = (ring[i], ring[(i + 1) % ring.len()]);
                    if i64::from(c.x.max(d.x)) < lx
                        || i64::from(c.x.min(d.x)) > hx
                        || i64::from(c.y.max(d.y)) < ly
                        || i64::from(c.y.min(d.y)) > hy
                    {
                        continue;
                    }
                    best = best.min(edge.distance(&Shape::segment(c, d, 0)));
                }
            }
        }
        best
    }
}

/// The index's answer, or under a test that asks for it the full scan the
/// index replaces, for comparing the two on whole boards.
pub(super) fn touches(index: &PieceIndex<'_>, piece: &FillPiece, shape: &Shape) -> bool {
    let _ = piece;
    index.touches(shape)
}

/// [`PieceIndex::distance`], or under a test that asks for it the full scan.
pub(super) fn distance(index: &PieceIndex<'_>, piece: &FillPiece, shape: &Shape, reach: i32) -> f64 {
    let _ = piece;
    index.distance(shape, reach)
}

/// [`EdgeGrid::gap_from`], or under a test that asks for it the full scan.
pub(super) fn gap(grid: &EdgeGrid<'_>, piece: &FillPiece, reach: i32) -> f64 {
    grid.gap_from(piece, reach)
}


