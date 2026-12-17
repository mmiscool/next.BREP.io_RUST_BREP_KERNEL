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


