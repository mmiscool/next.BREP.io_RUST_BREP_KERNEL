//! Shared axis-aligned bounding boxes and a static bounding-volume
//! hierarchy over per-face boxes.
//!
//! Rational surfaces and curves with positive weights lie inside the convex
//! hull of their control points, so a control-point box is a conservative
//! bound for every point on the exact geometry. Queries expand boxes by the
//! caller's tolerance, which keeps BVH pruning conservative for the same
//! tolerance the narrow phase uses.

use crate::surface::NurbsSurface;
use crate::Vec3;

/// The control box of each nonempty knot span of a surface. By the strong
/// convex hull property, with finite controls and finite positive weights the
/// patch over span `[u_i, u_i+1] x [v_j, v_j+1]` lies in the convex hull of
/// its `(p + 1) x (q + 1)` local controls, so in their box, and the surface is
/// the union of its span patches. A long ruled or swept carrier's whole
/// control box holds much that is far from it; its span boxes hug it. The
/// boxes are kept in runs of [`SPAN_RUN`] (u major) with each run's box,
/// whose gap to a point is at most each member's. Held by the surface
/// ([`NurbsSurface::span_boxes`]).
#[derive(Debug)]
pub struct SurfaceSpanBoxes {
    boxes: Vec<Aabb>,
    runs: Vec<Aabb>,
    /// At least the length of every box corner: the absolute largest
    /// coordinate of the boxes' union on each axis.
    reach: f64,
}

/// Span boxes per run in [`SurfaceSpanBoxes`].
pub(crate) const SPAN_RUN: usize = 16;

impl SurfaceSpanBoxes {
    /// The span boxes, u major, in the order [`Self::of`] builds them.
    pub(crate) fn boxes(&self) -> &[Aabb] {
        &self.boxes
    }

    /// Each run of [`SPAN_RUN`] span boxes' box, in order.
    pub(crate) fn runs(&self) -> &[Aabb] {
        &self.runs
    }

    /// Whether a segment can intersect any span's positive-weight hull.
    /// Check a run's box before its individual span boxes. The roundoff
    /// cushion covers the rounded Cartesian controls and slab arithmetic.
    pub(crate) fn may_meet_segment(&self, start: Vec3, end: Vec3, band: f64) -> bool {
        let delta = end.sub(start);
        let scale = self.reach + start.length() + end.length();
        let tolerance = band + 64.0 * f64::EPSILON * scale;
        self.runs.iter().zip(self.boxes.chunks(SPAN_RUN)).any(|(run, members)| {
            run.intersects_segment(start, delta, tolerance)
                && members.iter().any(|member| member.intersects_segment(start, delta, tolerance))
        })
    }

    /// `None` where the hull property does not hold (a control or weight not
    /// finite, a weight not positive) or the net is not a valid layout.
    pub fn of(surface: &NurbsSurface) -> Option<Self> {
        let net = &surface.control_points;
        if !net.iter().flatten().all(|c| c.w.is_finite() && c.w > 0.0 && c.x.is_finite() && c.y.is_finite() && c.z.is_finite()) {
            return None;
        }
        let (p, q) = (surface.degree_u, surface.degree_v);
        let rows = net.len();
        let columns = net.first().map_or(0, Vec::len);
        if net.iter().any(|row| row.len() != columns)
            || surface.knots_u.len() != rows + p + 1
            || surface.knots_v.len() != columns + q + 1
            || rows <= p
            || columns <= q
        {
            return None;
        }
        let open_u: Vec<usize> = (p..rows).filter(|&i| surface.knots_u[i] < surface.knots_u[i + 1]).collect();
        let open_v: Vec<usize> = (q..columns).filter(|&j| surface.knots_v[j] < surface.knots_v[j + 1]).collect();
        if open_u.is_empty() || open_v.is_empty() {
            return None;
        }
        let mut boxes = Vec::with_capacity(open_u.len() * open_v.len());
        let mut whole = Aabb::empty();
        for &i in &open_u {
            for &j in &open_v {
                let mut bounds = Aabb::empty();
                for row in &net[i - p..=i] {
                    for control in &row[j - q..=j] {
                        bounds.include_point(control.point().ok()?);
                    }
                }
                whole.include(bounds);
                boxes.push(bounds);
            }
        }
        let runs = boxes
            .chunks(SPAN_RUN)
            .map(|run| {
                let mut bounds = Aabb::empty();
                for member in run {
                    bounds.include(*member);
                }
                bounds
            })
            .collect();
        let reach = Vec3::new(
            whole.minimum.x.abs().max(whole.maximum.x.abs()),
            whole.minimum.y.abs().max(whole.maximum.y.abs()),
            whole.minimum.z.abs().max(whole.maximum.z.abs()),
        )
        .length();
        reach.is_finite().then_some(Self { boxes, runs, reach })
    }

    /// A lower bound of `point`'s distance to the surface when it exceeds
    /// `band`; `None` otherwise. The least box gap is cushioned for the
    /// rounding of the gap and of an evaluated surface point: relative 1e-9,
    /// plus 64 ulps of the point's length and twice [`Self::reach`] (each
    /// box's corner lengths are at most `reach`).
    pub fn beyond(&self, point: Vec3, band: f64) -> Option<f64> {
        let cushion = 64.0 * f64::EPSILON * (point.length() + 2.0 * self.reach);
        // A box nearer than this keeps the point.
        let keep = (band + cushion) / (1.0 - 1e-9);
        let gap = |bounds: Aabb| (Aabb { minimum: point, maximum: point }).separation(bounds);
        let mut least = f64::INFINITY;
        for (index, run) in self.runs.iter().enumerate() {
            if gap(*run) >= least {
                continue;
            }
            let end = ((index + 1) * SPAN_RUN).min(self.boxes.len());
            for member in &self.boxes[index * SPAN_RUN..end] {
                let distance = gap(*member);
                if !(distance > keep) {
                    return None;
                }
                least = least.min(distance);
            }
        }
        let reach = least * (1.0 - 1e-9) - cushion;
        (reach.is_finite() && reach > band).then_some(reach)
    }

    /// [`Self::beyond`] for a whole box: a bound on how far every point of
    /// `bounds` is from the surface, when that bound is past `band`; `None`
    /// when any span box is within `band` (plus rounding) of it. A curve's
    /// control hull with positive weights holds the curve, so a hull beyond
    /// the band places every point of the curve beyond it.
    pub fn beyond_box(&self, bounds: Aabb, band: f64) -> Option<f64> {
        // The farthest corner: each axis's larger magnitude.
        let corner = Vec3::new(bounds.minimum.x.abs().max(bounds.maximum.x.abs()), bounds.minimum.y.abs().max(bounds.maximum.y.abs()), bounds.minimum.z.abs().max(bounds.maximum.z.abs())).length();
        if !corner.is_finite() {
            return None;
        }
        let cushion = 64.0 * f64::EPSILON * (corner + 2.0 * self.reach);
        let keep = (band + cushion) / (1.0 - 1e-9);
        let mut least = f64::INFINITY;
        for (index, run) in self.runs.iter().enumerate() {
            if bounds.separation(*run) >= least {
                continue;
            }
            let end = ((index + 1) * SPAN_RUN).min(self.boxes.len());
            for member in &self.boxes[index * SPAN_RUN..end] {
                let distance = bounds.separation(*member);
                if !(distance > keep) {
                    return None;
                }
                least = least.min(distance);
            }
        }
        let reach = least * (1.0 - 1e-9) - cushion;
        (reach.is_finite() && reach > band).then_some(reach)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Aabb {
    pub minimum: Vec3,
    pub maximum: Vec3,
}

fn axis(point: Vec3, index: usize) -> f64 {
    match index {
        0 => point.x,
        1 => point.y,
        _ => point.z,
    }
}

impl Aabb {
    pub fn separation(self, other: Self) -> f64 {
        let axis_gap = |a0: f64, a1: f64, b0: f64, b1: f64| {
            if a1 < b0 {
                b0 - a1
            } else if b1 < a0 {
                a0 - b1
            } else {
                0.0
            }
        };
        Vec3::new(
            axis_gap(self.minimum.x, self.maximum.x, other.minimum.x, other.maximum.x),
            axis_gap(self.minimum.y, self.maximum.y, other.minimum.y, other.maximum.y),
            axis_gap(self.minimum.z, self.maximum.z, other.minimum.z, other.maximum.z),
        )
        .length()
    }

    pub fn pair_scale(self, other: Self) -> f64 {
        self.maximum
            .sub(self.minimum)
            .length()
            .max(other.maximum.sub(other.minimum).length())
            .max(1.0)
    }


    pub fn from_curve_controls(curve: &crate::NurbsCurve) -> Result<Self, String> {
        let mut bounds = Self::empty();
        for point in &curve.control_points {
            bounds.include_point(point.point()?);
        }
        Ok(bounds)
    }

    /// Overlap with tolerance added to the upper operands (legacy intersector order).
    pub fn intersects_upper(self, other: Self, tolerance: f64) -> bool {
        self.minimum.x <= other.maximum.x + tolerance
            && self.maximum.x + tolerance >= other.minimum.x
            && self.minimum.y <= other.maximum.y + tolerance
            && self.maximum.y + tolerance >= other.minimum.y
            && self.minimum.z <= other.maximum.z + tolerance
            && self.maximum.z + tolerance >= other.minimum.z
    }

    pub fn intersects_exact(self, other: Self) -> bool {
        self.minimum.x <= other.maximum.x
            && self.maximum.x >= other.minimum.x
            && self.minimum.y <= other.maximum.y
            && self.maximum.y >= other.minimum.y
            && self.minimum.z <= other.maximum.z
            && self.maximum.z >= other.minimum.z
    }

    pub fn from_nonempty_points(points: &[Vec3]) -> Option<Self> {
        let first = *points.first()?;
        let mut bounds = Self { minimum: first, maximum: first };
        for &point in &points[1..] {
            bounds.include_point(point);
        }
        Some(bounds)
    }

    pub fn empty() -> Self {
        Self {
            minimum: Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
            maximum: Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
        }
    }

    pub fn from_points(points: impl IntoIterator<Item = Vec3>) -> Self {
        let mut bounds = Self::empty();
        for point in points {
            bounds.include_point(point);
        }
        bounds
    }

    pub fn include_point(&mut self, point: Vec3) {
        self.minimum.x = self.minimum.x.min(point.x);
        self.minimum.y = self.minimum.y.min(point.y);
        self.minimum.z = self.minimum.z.min(point.z);
        self.maximum.x = self.maximum.x.max(point.x);
        self.maximum.y = self.maximum.y.max(point.y);
        self.maximum.z = self.maximum.z.max(point.z);
    }

    pub fn include(&mut self, other: Self) {
        self.include_point(other.minimum);
        self.include_point(other.maximum);
    }

    pub fn from_surface_controls(surface: &NurbsSurface) -> Result<Self, String> {
        let mut bounds = Self::empty();
        for control in surface.control_points.iter().flatten() {
            bounds.include_point(control.point()?);
        }
        Ok(bounds)
    }

    pub fn expanded(self, amount: f64) -> Self {
        let delta = Vec3::new(amount, amount, amount);
        Self {
            minimum: self.minimum.sub(delta),
            maximum: self.maximum.add(delta),
        }
    }

    pub fn contains(self, point: Vec3) -> bool {
        point.x >= self.minimum.x
            && point.x <= self.maximum.x
            && point.y >= self.minimum.y
            && point.y <= self.maximum.y
            && point.z >= self.minimum.z
            && point.z <= self.maximum.z
    }

    pub fn intersects(self, other: Self, tolerance: f64) -> bool {
        self.minimum.x - tolerance <= other.maximum.x
            && self.maximum.x + tolerance >= other.minimum.x
            && self.minimum.y - tolerance <= other.maximum.y
            && self.maximum.y + tolerance >= other.minimum.y
            && self.minimum.z - tolerance <= other.maximum.z
            && self.maximum.z + tolerance >= other.minimum.z
    }

    pub fn diagonal(self) -> f64 {
        self.maximum.sub(self.minimum).length()
    }

    fn center_along(self, index: usize) -> f64 {
        (axis(self.minimum, index) + axis(self.maximum, index)) / 2.0
    }

    fn intersects_segment(self, start: Vec3, delta: Vec3, tolerance: f64) -> bool {
        self.intersects_parametric(start, delta, tolerance, 1.0)
    }

    fn intersects_parametric(self, start: Vec3, delta: Vec3, tolerance: f64, limit: f64) -> bool {
        let mut enter = 0.0f64;
        let mut exit = limit;
        for index in 0..3 {
            let origin = axis(start, index);
            let direction = axis(delta, index);
            let minimum = axis(self.minimum, index) - tolerance;
            let maximum = axis(self.maximum, index) + tolerance;
            if direction.abs() < 1e-300 {
                if origin < minimum || origin > maximum {
                    return false;
                }
                continue;
            }
            let inverse = 1.0 / direction;
            let mut near = (minimum - origin) * inverse;
            let mut far = (maximum - origin) * inverse;
            if near > far {
                std::mem::swap(&mut near, &mut far);
            }
            enter = enter.max(near);
            exit = exit.min(far);
            if enter > exit {
                return false;
            }
        }
        true
    }
}

const LEAF_SIZE: usize = 4;

#[derive(Debug)]
struct Node {
    bounds: Aabb,
    /// Leaf: start index into `order`. Internal: index of the left child
    /// node (the right child immediately follows the left subtree).
    left: u32,
    /// Leaf: end index (exclusive) into `order`. Internal: index of the
    /// right child node.
    right: u32,
    leaf: bool,
}

/// Static BVH over per-item boxes; queries return indices into the slice
/// the tree was built from.
#[derive(Debug)]
pub struct Bvh {
    nodes: Vec<Node>,
    order: Vec<u32>,
    boxes: Vec<Aabb>,
    /// Per node, the largest item index under it; built by the first
    /// [`Bvh::overlapping_after`].
    largest: std::sync::OnceLock<Vec<u32>>,
}

impl Bvh {
    pub fn build(boxes: &[Aabb]) -> Self {
        let mut order: Vec<u32> = (0..boxes.len() as u32).collect();
        let mut nodes = Vec::new();
        if !boxes.is_empty() {
            let count = order.len();
            build_node(boxes, &mut order, 0, count, &mut nodes);
        }
        Self {
            nodes,
            order,
            boxes: boxes.to_vec(),
            largest: std::sync::OnceLock::new(),
        }
    }

    /// [`Self::overlapping`] of the indices above `after` only: the same
    /// indices in the same order, less those at or below `after`. A sweep
    /// over every pair once (`second > first`) asks this, so a subtree
    /// holding nothing above `after` is passed over without its boxes read.
    pub fn overlapping_after(&self, query: Aabb, tolerance: f64, after: usize, out: &mut Vec<usize>) {
        if self.nodes.is_empty() {
            return;
        }
        let largest = self.largest.get_or_init(|| {
            // a child is always built after its parent, so its entry is
            // ready when the parent's is taken
            let mut largest = vec![0u32; self.nodes.len()];
            for index in (0..self.nodes.len()).rev() {
                let node = &self.nodes[index];
                largest[index] = if node.leaf {
                    self.order[node.left as usize..node.right as usize].iter().copied().max().unwrap_or(0)
                } else {
                    largest[node.left as usize].max(largest[node.right as usize])
                };
            }
            largest
        });
        // the walk of `visit`, node for node
        let mut stack = [0u32; 64];
        let mut depth = 1usize;
        let mut spill: Vec<u32> = Vec::new();
        loop {
            let index = if let Some(index) = spill.pop() {
                index
            } else if depth > 0 {
                depth -= 1;
                stack[depth]
            } else {
                break;
            };
            if largest[index as usize] as usize <= after {
                continue;
            }
            let node = &self.nodes[index as usize];
            if !node.bounds.intersects(query, tolerance) {
                continue;
            }
            if node.leaf {
                for &item in &self.order[node.left as usize..node.right as usize] {
                    if item as usize > after && self.boxes[item as usize].intersects(query, tolerance) {
                        out.push(item as usize);
                    }
                }
            } else {
                for child in [node.left, node.right] {
                    if spill.is_empty() && depth < stack.len() {
                        stack[depth] = child;
                        depth += 1;
                    } else {
                        spill.push(child);
                    }
                }
            }
        }
    }

    /// Collect indices whose box overlaps `query` expanded by `tolerance`.
    pub fn overlapping(&self, query: Aabb, tolerance: f64, out: &mut Vec<usize>) {
        self.visit(|bounds| bounds.intersects(query, tolerance), out);
    }

    /// Collect indices whose box (expanded by `tolerance`) intersects the
    /// segment from `start` to `end`.
    pub fn intersecting_segment(
        &self,
        start: Vec3,
        end: Vec3,
        tolerance: f64,
        out: &mut Vec<usize>,
    ) {
        let delta = end.sub(start);
        self.visit(
            |bounds| bounds.intersects_segment(start, delta, tolerance),
            out,
        );
    }

    /// Collect indices whose box intersects the forward ray. Unlike a segment
    /// query this has no far limit (camera clipping planes need not bound CPU
    /// picking). `direction` need not be normalized; boxes behind the origin
    /// are excluded and grazing hits are retained.
    pub fn intersecting_ray(
        &self,
        origin: Vec3,
        direction: Vec3,
        tolerance: f64,
        out: &mut Vec<usize>,
    ) {
        self.visit(
            |bounds| bounds.intersects_parametric(origin, direction, tolerance, f64::INFINITY),
            out,
        );
    }

    /// Collect indices whose box (expanded by `tolerance`) contains `point`.
    pub fn containing_point(&self, point: Vec3, tolerance: f64, out: &mut Vec<usize>) {
        self.visit(|bounds| bounds.expanded(tolerance).contains(point), out);
    }

    fn visit(&self, hit: impl Fn(Aabb) -> bool, out: &mut Vec<usize>) {
        if self.nodes.is_empty() {
            return;
        }
        // The pending nodes, on the stack frame: a query allocated a heap Vec
        // per call, and the soundness scan queries once per triangle. The
        // tree splits at the median, so its depth is about log2(n / 4) and the
        // depth-first stack holds at most depth + 1 nodes; 64 covers any slice
        // memory can hold, and a deeper tree (never built) spills to `spill`.
        // Same visit order, same output.
        let mut stack = [0u32; 64];
        let mut depth = 1usize;
        let mut spill: Vec<u32> = Vec::new();
        loop {
            let index = if let Some(index) = spill.pop() {
                index
            } else if depth > 0 {
                depth -= 1;
                stack[depth]
            } else {
                break;
            };
            let node = &self.nodes[index as usize];
            if !hit(node.bounds) {
                continue;
            }
            if node.leaf {
                for &item in &self.order[node.left as usize..node.right as usize] {
                    if hit(self.boxes[item as usize]) {
                        out.push(item as usize);
                    }
                }
            } else {
                for child in [node.left, node.right] {
                    if spill.is_empty() && depth < stack.len() {
                        stack[depth] = child;
                        depth += 1;
                    } else {
                        spill.push(child);
                    }
                }
            }
        }
    }
}

fn build_node(
    boxes: &[Aabb],
    order: &mut [u32],
    start: usize,
    end: usize,
    nodes: &mut Vec<Node>,
) -> usize {
    let mut bounds = Aabb::empty();
    for &item in &order[start..end] {
        bounds.include(boxes[item as usize]);
    }
    let index = nodes.len();
    if end - start <= LEAF_SIZE {
        nodes.push(Node {
            bounds,
            left: start as u32,
            right: end as u32,
            leaf: true,
        });
        return index;
    }
    let extent = bounds.maximum.sub(bounds.minimum);
    let split_axis = if extent.x >= extent.y && extent.x >= extent.z {
        0
    } else if extent.y >= extent.z {
        1
    } else {
        2
    };
    let middle = start + (end - start) / 2;
    order[start..end].select_nth_unstable_by(middle - start, |&a, &b| {
        boxes[a as usize]
            .center_along(split_axis)
            .total_cmp(&boxes[b as usize].center_along(split_axis))
    });
    nodes.push(Node {
        bounds,
        left: 0,
        right: 0,
        leaf: false,
    });
    let left = build_node(boxes, order, start, middle, nodes);
    let right = build_node(boxes, order, middle, end, nodes);
    nodes[index].left = left as u32;
    nodes[index].right = right as u32;
    index
}


