//! Candidate index for the seed's unchanged, reverse-order barycentric test.
//!
//! A strict host has three positive computed subareas. For coordinates bounded
//! by M, E = 64*EPSILON*M² bounds the absolute rounding error of triangle_area
//! (subtractions, two products, subtraction and halving), with ample slack.
//! We index only A > 256*E, so the exact area is positive. Each exact
//! barycentric coordinate is then >= -E/(A-E). At most two can be negative;
//! an accepted point is outside the vertex box by at most
//! 2*E/(A-E)*axis_range. The padding below is larger, including box rounding.
//! Ill-conditioned triangles, extreme coordinates and out-of-domain queries
//! use the original scan. The index never supplies a geometric verdict.
//!
//! The slab. The seed splits a host into three about each station and flips
//! nothing until the end, so most triangles are long slivers, and a sliver's
//! box holds mostly points the sliver does not: on a 166 x 93 grid the test
//! was asked 940 times a station. The box bound is the case n = an axis of a
//! bound that holds for ANY linear form f(x) = n·x: an accepted point is
//! Σ wᵢ vᵢ with Σ wᵢ = 1 and each wᵢ >= -E/(A-E), so f of it lies within the
//! vertices' range of f widened by 2*E/(A-E) of that range. Each entry keeps
//! one more such range, for n square to its longest edge (the sliver's
//! width), padded like the box plus the rounding of the two dot products
//! (n is unit to rounding, so each is within 4*EPSILON*M of exact; the
//! 64*EPSILON*M of the box padding covers both). n itself needs no accuracy:
//! the bound holds for whatever n was stored.
use super::{triangle_area, FaceVertex};

const MAX_MEMBERS: usize = 4_000_000;
const MAX_ENTRIES: usize = 1 << 18;
#[derive(Default)]
struct Entry {
    /// u range, v range, then the slab: n.x, n.y and the range of n·x.
    bounds: Option<[f64; 8]>,
    cover: Option<[usize; 4]>,
    in_overflow: bool,
}
pub(super) struct HostIndex {
    domain: [f64; 4],
    magnitude: f64,
    error: f64,
    side: usize,
    buckets: Vec<Vec<usize>>,
    entries: Vec<Entry>,
    overflow: Vec<usize>,
    members: usize,
}
impl HostIndex {
    pub(super) fn new(vertices: &[FaceVertex], triangles: &[[usize; 3]], domain: [f64; 4], stations: usize) -> Self {
        let magnitude = vertices.iter().flat_map(|v| v.uv).chain(domain).map(f64::abs).fold(0.0, f64::max);
        let finite = domain.iter().all(|x| x.is_finite()) && vertices.iter().all(|v| v.uv.iter().all(|x| x.is_finite()));
        let enabled = stations >= 64 && finite && domain[1] > domain[0] && domain[3] > domain[2]
            && (1e-12..=1e100).contains(&magnitude);
        let mut result = Self { domain, magnitude, error: 64.0 * f64::EPSILON * magnitude * magnitude,
            side: if enabled { ((stations as f64 / 4.0).sqrt() as usize).clamp(4, 32) } else { 0 },
            buckets: Vec::new(), entries: Vec::new(), overflow: Vec::new(), members: 0 };
        result.buckets.resize_with(result.side * result.side, Vec::new);
        if result.side != 0 {
            for (id, &triangle) in triangles.iter().enumerate() { result.update(id, triangle, vertices); }
        }
        result
    }
    fn cell(&self, x: f64, axis: usize) -> usize {
        let f = (x - self.domain[axis]) / (self.domain[axis + 1] - self.domain[axis]);
        ((f * self.side as f64).floor().max(0.0) as usize).min(self.side - 1)
    }
    fn bounds(&self, triangle: [usize; 3], vertices: &[FaceVertex]) -> Option<[f64; 8]> {
        let p = triangle.map(|i| vertices[i].uv);
        if p.iter().flatten().any(|x| !x.is_finite() || x.abs() > self.magnitude) { return None; }
        let area = triangle_area(p[0], p[1], p[2]);
        if !(area > 256.0 * self.error) { return None; }
        let mut b = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, f64::NEG_INFINITY, f64::INFINITY];
        for axis in 0..2 {
            let lo = p.iter().map(|x| x[axis]).fold(f64::INFINITY, f64::min);
            let hi = p.iter().map(|x| x[axis]).fold(f64::NEG_INFINITY, f64::max);
            let padding = (4.0 * self.error / area) * (hi - lo) + 64.0 * f64::EPSILON * self.magnitude;
            b[axis * 2] = lo - padding;
            b[axis * 2 + 1] = hi + padding;
        }
        // The slab square to the longest edge; left open (any point passes)
        // when the edge has no usable direction.
        let edge = (0..3).map(|i| [p[(i + 1) % 3][0] - p[i][0], p[(i + 1) % 3][1] - p[i][1]])
            .fold([0.0f64; 2], |longest, e| if e[0] * e[0] + e[1] * e[1] > longest[0] * longest[0] + longest[1] * longest[1] { e } else { longest });
        let length = (edge[0] * edge[0] + edge[1] * edge[1]).sqrt();
        if slab_on() && length.is_finite() && length > 0.0 {
            let n = [-edge[1] / length, edge[0] / length];
            if n.iter().all(|x| x.is_finite() && x.abs() <= 1.0 + 4.0 * f64::EPSILON) {
                let along = p.map(|x| n[0] * x[0] + n[1] * x[1]);
                let lo = along.iter().copied().fold(f64::INFINITY, f64::min);
                let hi = along.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                let padding = (4.0 * self.error / area) * (hi - lo) + 64.0 * f64::EPSILON * self.magnitude;
                if lo.is_finite() && hi.is_finite() && padding.is_finite() {
                    b[4] = n[0]; b[5] = n[1]; b[6] = lo - padding; b[7] = hi + padding;
                }
            }
        }
        Some(b)
    }
    /// Triangles only split during seeding. Retain old bucket memberships and
    /// filter with the current box; expand coverage if rounding padding grows.
    pub(super) fn update(&mut self, id: usize, triangle: [usize; 3], vertices: &[FaceVertex]) {
        if self.side == 0 { return; }
        if id >= MAX_ENTRIES {
            self.side = 0; self.buckets.clear(); self.entries.clear(); self.overflow.clear();
            return;
        }
        while self.entries.len() <= id { self.entries.push(Entry::default()); }
        let bounds = self.bounds(triangle, vertices);
        self.entries[id].bounds = bounds;
        let Some(b) = bounds else {
            if !self.entries[id].in_overflow {
                self.entries[id].in_overflow = true;
                self.overflow.push(id);
            }
            return;
        };
        let mut cover = [self.cell(b[0], 0), self.cell(b[1], 0), self.cell(b[2], 2), self.cell(b[3], 2)];
        let old = self.entries[id].cover;
        if let Some(o) = old {
            cover = [cover[0].min(o[0]), cover[1].max(o[1]), cover[2].min(o[2]), cover[3].max(o[3])];
        }
        for y in cover[2]..=cover[3] {
            for x in cover[0]..=cover[1] {
                if old.is_some_and(|o| x >= o[0] && x <= o[1] && y >= o[2] && y <= o[3]) { continue; }
                if self.members >= MAX_MEMBERS {
                    self.side = 0;
                    self.buckets.clear(); self.entries.clear(); self.overflow.clear();
                    return;
                }
                self.buckets[y * self.side + x].push(id);
                self.members += 1;
            }
        }
        self.entries[id].cover = Some(cover);
    }
    /// The highest-numbered candidate `accepts` takes: the triangle the
    /// original reverse scan stops at, even for overlapping or nearly
    /// degenerate triangles. A candidate at or below the best so far is not
    /// asked (it could not replace it), and the newest members are read
    /// first, so the list is neither collected nor sorted.
    /// `None` requests the complete original scan; `Some(None)` is no host.
    pub(super) fn host(&self, uv: [f64; 2], mut accepts: impl FnMut(usize) -> bool) -> Option<Option<usize>> {
        if self.side == 0 || uv.iter().any(|x| !x.is_finite() || x.abs() > self.magnitude)
            || uv[0] < self.domain[0] || uv[0] > self.domain[1] || uv[1] < self.domain[2] || uv[1] > self.domain[3] { return None; }
        let cell = self.cell(uv[1], 2) * self.side + self.cell(uv[0], 0);
        let mut best: Option<usize> = None;
        for &id in self.buckets[cell].iter().rev().chain(self.overflow.iter().rev()) {
            if best.is_some_and(|best| id <= best) { continue; }
            if self.entries[id].bounds.as_ref().is_none_or(|b| {
                uv[0] >= b[0] && uv[0] <= b[1] && uv[1] >= b[2] && uv[1] <= b[3] && {
                    let along = b[4] * uv[0] + b[5] * uv[1];
                    along >= b[6] && along <= b[7]
                }
            }) && accepts(id) { best = Some(id); }
        }
        Some(best)
    }
}

/// `BREP_TESS_HOST_SLAB` (default on; `=0` keeps the box alone): the slab
/// described at the head of this file. The host found is the same.
fn slab_on() -> bool {
    switch!("BREP_TESS_HOST_SLAB", true)
}

